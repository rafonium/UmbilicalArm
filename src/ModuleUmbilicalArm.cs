using System;
using System.Collections.Generic;
using UnityEngine;

namespace UmbilicalArm
{
    public enum ArmMode : byte
    {
        Stowed = 0,
        IdleReady = 1,
        MovingPreset = 2,
        Approaching = 3,
        Connecting = 4,
        Connected = 5,
        Retracting = 6,
        ManualGizmo = 7,
        ManualPilot = 8
    }

    /// <summary>
    /// Single-part 6-DOF Inverse Kinematics Propellant Transfer Arm (PTA-1).
    /// Zero-allocation hot paths, pure-math FK/IK, true sleep-on-idle (0.00 ms when stationary),
    /// Kraken-free Soft Umbilical refueling for both Surface and Orbit, plus gentle Orbital Hold.
    /// </summary>
    public class ModuleUmbilicalArm : PartModule
    {
        private const string PilotLockIdPrefix = "UmbilicalArm_Pilot_";
        private const double DegToRad = Math.PI / 180.0;
        private const double RadToDeg = 180.0 / Math.PI;

        // Config-driven transform names matching ASSET_CONTRACT.md.
        [KSPField] public string joint1Name = "J1_ShoulderYaw";
        [KSPField] public string joint2Name = "J2_ShoulderPitch";
        [KSPField] public string joint3Name = "J3_ElbowPitch";
        [KSPField] public string joint4Name = "J4_WristPitch";
        [KSPField] public string joint5Name = "J5_WristYaw";
        [KSPField] public string joint6Name = "J6_WristRoll";
        [KSPField] public string couplerTipName = "CouplerTip";
        [KSPField] public string couplerNozzleName = "CouplerNozzle";
        [KSPField] public string grappleCamName = "GrappleCam";
        [KSPField] public string latchPrefix = "Latch_";
        [KSPField] public int latchCount = 4;

        [KSPField] public string armDisplayName = "PTA-1 PROPELLANT ARM";
        [KSPField] public float stowedJ2Deg = 82f;
        [KSPField] public float stowedJ3Deg = -166f;
        [KSPField] public float deployedJ2Deg = 22f;
        [KSPField] public float deployedJ3Deg = 88f;
        [KSPField] public float deployedJ4Deg = -24f;
        [KSPField] public float j2MinDeg = -20f;
        [KSPField] public float j2MaxDeg = 105f;
        [KSPField] public float j3LimitDeg = 170f;
        [KSPField] public float j4LimitDeg = 90f;
        [KSPField] public float j5LimitDeg = 90f;
        [KSPField] public float jointSpeedScale = 1.0f;
        [KSPField] public float pilotLinearSpeed = 0.65f;

        [KSPField] public float nozzleExtendDistance = 0.05f;
        [KSPField] public float latchOpenAngle = 20f;
        [KSPField] public float latchClosedAngle = -4f;
        [KSPField] public float approachStandoff = 0.55f;
        [KSPField] public float connectTolerancePos = 0.06f;
        [KSPField] public float connectToleranceAng = 12f;
        [KSPField] public float breakawayMargin = 0.35f;

        [KSPField] public float baseFlowUnitsPerSec = 50f;
        [KSPField] public float baseFlowPercentPerSec = 0.04f;
        [KSPField] public float pumpEcPerSec = 1.5f;
        [KSPField] public float armMoveEcPerSec = 0.6f;
        [KSPField] public float orbitalHoldMaxAccel = 0.45f;

        // Persistent state (saved cleanly across save/load).
        [KSPField(isPersistant = true)] public float j0Deg = 0f;
        [KSPField(isPersistant = true)] public float j1Deg = 82f;
        [KSPField(isPersistant = true)] public float j2Deg = -166f;
        [KSPField(isPersistant = true)] public float j3Deg = 0f;
        [KSPField(isPersistant = true)] public float j4Deg = 0f;
        [KSPField(isPersistant = true)] public float j5Deg = 0f;

        [KSPField(isPersistant = true)] public int savedMode = (int)ArmMode.Stowed;
        [KSPField(isPersistant = true)] public bool preferElbowUp = true;
        [KSPField(isPersistant = true)] public bool orbitalHoldEnabled = true;
        [KSPField(isPersistant = true)] public float flowSpeedMult = 1f;
        [KSPField(isPersistant = true)] public string connectedPortIdStr = "";

        [KSPField(guiActive = true, guiActiveEditor = true, guiName = "Transfer Arm")]
        public string statusDisplay = "Stowed";

        // Cached Unity Transforms.
        private readonly Transform[] _joints = new Transform[ArmKinematics.JointCount];
        private Transform _armRoot;
        private Transform _couplerTip;
        private Transform _couplerNozzle;
        private Transform _grappleCam;
        private Transform[] _latches;
        private Vector3 _nozzleBaseLocalPos;
        private Quaternion[] _latchBaseLocalRot;
        private bool _transformsValid;

        // Kinematics & preallocated angle/velocity buffers (zero GC).
        private readonly ArmKinematics _kinematics = new ArmKinematics();
        private readonly double[] _currQ = new double[ArmKinematics.JointCount];
        private readonly double[] _targetQ = new double[ArmKinematics.JointCount];
        private readonly double[] _jointVel = new double[ArmKinematics.JointCount];
        private readonly double[] _presetStartQ = new double[ArmKinematics.JointCount];
        private readonly double[] _appliedDeg = new double[ArmKinematics.JointCount];
        private readonly double[] _stowedPoseDeg = new double[ArmKinematics.JointCount];
        private readonly double[] _deployedPoseDeg = new double[ArmKinematics.JointCount];

        // Runtime mode & weighted trajectory state.
        private ArmMode _mode = ArmMode.Stowed;
        private ArmMode _presetDestination = ArmMode.Stowed;
        private double _presetElapsed;
        private double _presetDuration = 1.5;
        private int _presetStaggerDir; // +1 deploy (shoulder leads), -1 stow (wrist leads), 0 synchronized
        private bool _autoConnectAfterApproach;
        private bool _stowAfterRetract;
        private ModuleUmbilicalPort _targetPort;
        private ModuleUmbilicalPort _connectedPort;
        private float _couplerMateProgress; // 0 = open/retracted, 1 = locked/extended
        private float _axialSlideDist;
        private float _axialStartDist;
        private float _axialEndDist;
        private float _axialGlideProgress;
        private float _axialGlideDuration = 2.0f;
        private bool _rebindPending;
        private int _rebindDelayFrames;

        // Tracking cache so stationary docked vessels skip IK completely.
        private Vector3 _lastTrackedLocalPos;
        private Quaternion _lastTrackedLocalRot;
        private bool _hasTrackedCache;

        // Gizmo & Pilot state.
        private Vector3 _ghostLocalPos;
        private Quaternion _ghostLocalRot = Quaternion.identity;
        private bool _gizmoLiveFollow = true;
        private ReachStatus _reachStatus = ReachStatus.Reachable;
        private ControlFrame _pilotFrame = ControlFrame.Camera;
        private float _pilotSpeedScale = 1f;
        private bool _pilotLockActive;
        private string _pilotLockId;

        // Orbital hold gentle guidance state.
        private bool _orbitalGuideActive;

        // Subsystems.
        private readonly ResourceTransferEngine _transfer = new ResourceTransferEngine();
        private readonly List<PartResource> _armVesselEcCache = new List<PartResource>(8);
        private bool _ecCacheValid;
        private bool _eventsSubscribed;
        private ParticleSystem _purgeFx;
        private int _editorPreviewIdx; // 0=Stowed, 1=Deployed, 2=Straight

        // Public properties for ArmControlWindow & ArmGizmoRenderer.
        public ArmMode Mode => _mode;
        public bool TransformsValid => _transformsValid;
        public Transform ArmRoot => _armRoot != null ? _armRoot : part.transform;
        public Transform CouplerTip => _couplerTip != null ? _couplerTip : part.transform;
        public Transform GrappleCamTransform => _grappleCam != null ? _grappleCam : CouplerTip;
        public ModuleUmbilicalPort TargetPort => _targetPort;
        public ModuleUmbilicalPort ConnectedPort => _connectedPort;
        public ResourceTransferEngine Transfer => _transfer;
        public ReachStatus CurrentReachStatus => _reachStatus;
        public bool GizmoLiveFollow { get => _gizmoLiveFollow; set => _gizmoLiveFollow = value; }
        public ControlFrame PilotFrame { get => _pilotFrame; set => _pilotFrame = value; }
        public float PilotSpeedScale { get => _pilotSpeedScale; set => _pilotSpeedScale = Mathf.Clamp(value, 0.2f, 2.5f); }
        public double MaxReachLocal => _kinematics.MaxShoulderReach;
        public float MaxWorldReachMeters => (float)(_kinematics.MaxShoulderReach * ArmRoot.lossyScale.y);
        public bool IsCoupled => _mode == ArmMode.Connected && _connectedPort != null;
        public bool IsLowPower { get; private set; }

        public bool IsLandedOrSplashed
        {
            get
            {
                if (vessel == null) return false;
                Vessel.Situations sit = vessel.situation;
                return sit == Vessel.Situations.LANDED || sit == Vessel.Situations.SPLASHED || sit == Vessel.Situations.PRELAUNCH;
            }
        }

        public bool CanUseOrbitalHold
        {
            get
            {
                if (vessel == null || _connectedPort == null || _connectedPort.vessel == null) return false;
                if (IsLandedOrSplashed) return false;
                Vessel.Situations tSit = _connectedPort.vessel.situation;
                if (tSit == Vessel.Situations.LANDED || tSit == Vessel.Situations.SPLASHED || tSit == Vessel.Situations.PRELAUNCH) return false;
                return true;
            }
        }

        public override void OnStart(StartState state)
        {
            base.OnStart(state);
            _pilotLockId = PilotLockIdPrefix + (part != null ? part.persistentId.ToString() : GetInstanceID().ToString());

            BindTransforms();
            InitializeKinematicsAndPose();

            if (HighLogic.LoadedSceneIsEditor)
            {
                _editorPreviewIdx = 0;
                SetJointsImmediateDeg(_stowedPoseDeg);
                statusDisplay = "Stowed (Preview)";
                return;
            }

            if (HighLogic.LoadedSceneIsFlight)
            {
                if (!_eventsSubscribed)
                {
                    GameEvents.onVesselWasModified.Add(OnVesselModified);
                    GameEvents.onGameSceneLoadRequested.Add(OnSceneChanging);
                    GameEvents.onVesselChange.Add(OnActiveVesselChanged);
                    _eventsSubscribed = true;
                }

                _mode = (ArmMode)Mathf.Clamp(savedMode, 0, (int)ArmMode.ManualPilot);
                // Never auto-resume active keyboard pilot lock or mid-retract on scene reload.
                if (_mode == ArmMode.ManualPilot || _mode == ArmMode.ManualGizmo ||
                    _mode == ArmMode.Approaching || _mode == ArmMode.Connecting ||
                    _mode == ArmMode.Retracting || _mode == ArmMode.MovingPreset)
                {
                    _mode = ArmMode.IdleReady;
                }

                if (!string.IsNullOrEmpty(connectedPortIdStr))
                {
                    _rebindPending = true;
                    _rebindDelayFrames = 3;
                }

                SyncGhostToCurrentTip();
                UpdateStatusText();
            }
        }

        private void OnDestroy()
        {
            ReleasePilotLock();
            if (_eventsSubscribed)
            {
                GameEvents.onVesselWasModified.Remove(OnVesselModified);
                GameEvents.onGameSceneLoadRequested.Remove(OnSceneChanging);
                GameEvents.onVesselChange.Remove(OnActiveVesselChanged);
                _eventsSubscribed = false;
            }

            if (_connectedPort != null)
            {
                _connectedPort.ReleaseClaim(this);
                _connectedPort = null;
            }
            if (_targetPort != null)
            {
                _targetPort.RequestAutoOpen(false);
                _targetPort = null;
            }
            _transfer.Clear();
            ArmControlWindow.NotifyArmDestroyed(this);
        }

        private void OnDisable()
        {
            ReleasePilotLock();
        }

        private void OnSceneChanging(GameScenes scene)
        {
            ReleasePilotLock();
        }

        private void OnActiveVesselChanged(Vessel newVessel)
        {
            if (newVessel != vessel)
            {
                ReleasePilotLock();
                if (_mode == ArmMode.ManualPilot)
                {
                    _mode = ArmMode.IdleReady;
                    UpdateStatusText();
                }
            }
        }

        private void OnVesselModified(Vessel v)
        {
            if (v == vessel)
            {
                _ecCacheValid = false;
                if (_connectedPort != null) _transfer.RebuildCache();
            }
            else if (_connectedPort != null && v == _connectedPort.vessel)
            {
                _transfer.RebuildCache();
            }
        }

        private void BindTransforms()
        {
            _joints[0] = part.FindModelTransform(joint1Name);
            _joints[1] = part.FindModelTransform(joint2Name);
            _joints[2] = part.FindModelTransform(joint3Name);
            _joints[3] = part.FindModelTransform(joint4Name);
            _joints[4] = part.FindModelTransform(joint5Name);
            _joints[5] = part.FindModelTransform(joint6Name);
            _couplerTip = part.FindModelTransform(couplerTipName);
            _couplerNozzle = part.FindModelTransform(couplerNozzleName);
            _grappleCam = part.FindModelTransform(grappleCamName);

            _transformsValid = _joints[0] != null && _joints[1] != null && _joints[2] != null
                && _joints[3] != null && _joints[4] != null && _joints[5] != null && _couplerTip != null;

            if (!_transformsValid)
            {
                Debug.LogWarning("[UmbilicalArm] Missing one or more required joint transforms on " + part.partName);
                _armRoot = part.transform;
                return;
            }

            _armRoot = _joints[0].parent != null ? _joints[0].parent : part.transform;

            if (_couplerNozzle != null)
            {
                _nozzleBaseLocalPos = _couplerNozzle.localPosition;
            }

            int count = Mathf.Clamp(latchCount, 0, 8);
            _latches = new Transform[count];
            _latchBaseLocalRot = new Quaternion[count];
            for (int i = 0; i < count; i++)
            {
                Transform lt = part.FindModelTransform(latchPrefix + i);
                _latches[i] = lt;
                if (lt != null)
                {
                    // Store canonical base yaw rotation (0/90/180/270 around Y).
                    _latchBaseLocalRot[i] = Quaternion.AngleAxis(i * 90f, Vector3.up);
                }
            }

            _kinematics.ConfigureFromTransforms(_joints, _couplerTip);
            _kinematics.ConfigureLimitsAndSpeeds(j2MinDeg, j2MaxDeg, j3LimitDeg, j4LimitDeg, j5LimitDeg, jointSpeedScale);

            _stowedPoseDeg[0] = 0.0;
            _stowedPoseDeg[1] = stowedJ2Deg;
            _stowedPoseDeg[2] = stowedJ3Deg;
            _stowedPoseDeg[3] = 0.0;
            _stowedPoseDeg[4] = 0.0;
            _stowedPoseDeg[5] = 0.0;

            _deployedPoseDeg[0] = 0.0;
            _deployedPoseDeg[1] = deployedJ2Deg;
            _deployedPoseDeg[2] = deployedJ3Deg;
            _deployedPoseDeg[3] = deployedJ4Deg;
            _deployedPoseDeg[4] = 0.0;
            _deployedPoseDeg[5] = 0.0;
        }

        private void InitializeKinematicsAndPose()
        {
            _currQ[0] = j0Deg * DegToRad;
            _currQ[1] = j1Deg * DegToRad;
            _currQ[2] = j2Deg * DegToRad;
            _currQ[3] = j3Deg * DegToRad;
            _currQ[4] = j4Deg * DegToRad;
            _currQ[5] = j5Deg * DegToRad;

            for (int i = 0; i < ArmKinematics.JointCount; i++)
            {
                _currQ[i] = _kinematics.ClampJointRad(i, _currQ[i]);
                _targetQ[i] = _currQ[i];
                _appliedDeg[i] = double.NaN;
            }

            ApplyJointTransforms(true);
            ApplyCouplerHardwareVisuals();
        }

        // ==================== PAW EVENTS & ACTION GROUPS ====================

        [KSPEvent(guiActive = true, guiActiveEditor = false, guiName = "Open Arm Control", guiActiveUnfocused = true, unfocusedRange = 12f)]
        public void EventOpenControlPanel()
        {
            ArmControlWindow.OpenFor(this);
        }

        [KSPEvent(guiActive = true, guiActiveEditor = false, guiName = "Auto-Refuel Nearest Port", guiActiveUnfocused = true, unfocusedRange = 12f)]
        public void EventAutoRefuelNearest()
        {
            if (IsCoupled)
            {
                ArmControlWindow.OpenFor(this, ArmUiTab.Fuel);
                return;
            }

            ModuleUmbilicalPort best = FindNearestFreePortInReach();
            if (best == null)
            {
                ScreenMessages.PostScreenMessage("No UPR-1 refueling receptacle within arm reach.", 3.5f, ScreenMessageStyle.UPPER_CENTER);
                ArmControlWindow.OpenFor(this, ArmUiTab.Auto);
                return;
            }

            CommandApproachAndConnect(best, true);
            ArmControlWindow.OpenFor(this, ArmUiTab.Auto);
        }

        [KSPEvent(guiActive = true, guiActiveEditor = false, guiName = "Deploy / Stow Arm")]
        public void EventToggleDeployStow()
        {
            if (_mode == ArmMode.Stowed) CommandDeploy();
            else if (IsCoupled) CommandDisconnect(true);
            else CommandStow();
        }

        [KSPEvent(guiActive = false, guiActiveEditor = true, guiName = "Preview Pose (Stowed / Deployed / Straight)")]
        public void EventEditorCyclePreview()
        {
            if (!HighLogic.LoadedSceneIsEditor) return;
            _editorPreviewIdx = (_editorPreviewIdx + 1) % 3;
            switch (_editorPreviewIdx)
            {
                case 0:
                    SetJointsImmediateDeg(_stowedPoseDeg);
                    statusDisplay = "Stowed (Preview)";
                    break;
                case 1:
                    SetJointsImmediateDeg(_deployedPoseDeg);
                    statusDisplay = "Deployed (Preview)";
                    break;
                default:
                    SetJointsImmediateDeg(ArmKinematics.StraightPoseDeg);
                    double fullHeight = _kinematics.ShoulderHeight + _kinematics.MaxShoulderReach;
                    statusDisplay = "Extended " + fullHeight.ToString("F1") + "m (Preview)";
                    break;
            }
            // Note: persistent j0..j5 stay at stowed angles so vessel always launches stowed!
        }

        [KSPAction("Open Arm Control")]
        public void ActionOpenControl(KSPActionParam p) => EventOpenControlPanel();

        [KSPAction("Deploy Arm")]
        public void ActionDeploy(KSPActionParam p) => CommandDeploy();

        [KSPAction("Stow Arm")]
        public void ActionStow(KSPActionParam p)
        {
            if (IsCoupled) CommandDisconnect(true);
            else CommandStow();
        }

        [KSPAction("Auto-Refuel Nearest Port")]
        public void ActionAutoRefuel(KSPActionParam p) => EventAutoRefuelNearest();

        [KSPAction("Disconnect Umbilical")]
        public void ActionDisconnect(KSPActionParam p) => CommandDisconnect(false);

        // ==================== PUBLIC COMMAND API ====================

        public void CommandDeploy()
        {
            if (!_transformsValid) return;
            if (IsCoupled) return;
            CancelTargetClaimIfApproaching();
            ReleasePilotLock();
            ArmKinematics.DegreesToRadians(_deployedPoseDeg, _targetQ);
            BeginPresetMove(ArmMode.IdleReady, staggerDir: +1);
        }

        public void CommandStow()
        {
            if (!_transformsValid) return;
            if (IsCoupled)
            {
                CommandDisconnect(true);
                return;
            }
            CancelTargetClaimIfApproaching();
            ReleasePilotLock();
            ArmKinematics.DegreesToRadians(_stowedPoseDeg, _targetQ);
            BeginPresetMove(ArmMode.Stowed, staggerDir: -1);
        }

        private void BeginPresetMove(ArmMode destination, int staggerDir)
        {
            for (int i = 0; i < ArmKinematics.JointCount; i++)
            {
                _presetStartQ[i] = _currQ[i];
            }
            _presetDestination = destination;
            _presetStaggerDir = staggerDir;
            _presetElapsed = 0.0;
            _presetDuration = _kinematics.ComputePresetDuration(_presetStartQ, _targetQ, 1.0);
            _mode = ArmMode.MovingPreset;
            UpdateStatusText();
        }

        private void BeginAxialGlide(float startDist, float endDist, float nominalSpeed)
        {
            _axialStartDist = startDist;
            _axialEndDist = endDist;
            _axialSlideDist = startDist;
            _axialGlideProgress = 0f;
            float dist = Mathf.Abs(endDist - startDist);
            // Quintic minimum-jerk peaks at 1.875x average speed, creating a smooth weighted glide.
            _axialGlideDuration = Mathf.Max(0.85f, (dist * 1.65f) / Mathf.Max(0.08f, nominalSpeed));
        }

        public void CommandApproachAndConnect(ModuleUmbilicalPort port, bool autoConnect)
        {
            if (!_transformsValid || port == null) return;
            if (IsCoupled && _connectedPort == port) return;
            if (IsCoupled) CommandDisconnect(false);

            ReleasePilotLock();
            if (_targetPort != null && _targetPort != port)
            {
                _targetPort.RequestAutoOpen(false);
            }

            _targetPort = port;
            _autoConnectAfterApproach = autoConnect;
            _targetPort.RequestAutoOpen(true);
            _mode = ArmMode.Approaching;
            UpdateStatusText();
        }

        public void CommandBeginFinalConnect()
        {
            if (!_transformsValid || _targetPort == null) return;
            if (_targetPort.IsConnected && _targetPort.ConnectedArm != this)
            {
                ScreenMessages.PostScreenMessage("Target receptacle is already in use.", 3f, ScreenMessageStyle.UPPER_CENTER);
                return;
            }
            _targetPort.RequestAutoOpen(true);
            float startDist = Mathf.Clamp(ComputeCurrentAxialDistanceToPort(_targetPort), 0.04f, approachStandoff + 0.35f);
            BeginAxialGlide(startDist, 0f, 0.24f);
            _mode = ArmMode.Connecting;
            UpdateStatusText();
        }

        public void CommandDisconnect(bool stowAfter)
        {
            if (_mode != ArmMode.Connected && _mode != ArmMode.Connecting && _mode != ArmMode.Approaching)
            {
                if (stowAfter) CommandStow();
                return;
            }

            _transfer.StopAll();
            _transfer.Clear();
            connectedPortIdStr = "";
            _orbitalGuideActive = false;

            if (_mode == ArmMode.Connected && _connectedPort != null)
            {
                EmitCryoPurgeBurst();
                _targetPort = _connectedPort;
                // Keep receptacle dust covers open until the arm finishes retracting clear!
                _connectedPort.ReleaseClaim(this, keepCoverOpen: true);
                _connectedPort = null;
                _stowAfterRetract = stowAfter;
                BeginAxialGlide(0f, approachStandoff, 0.34f);
                _mode = ArmMode.Retracting;
                UpdateStatusText();
            }
            else if (_targetPort != null && (_mode == ArmMode.Connecting ||
                     Vector3.Distance(CouplerTip.position, _targetPort.MateTransform.position) < approachStandoff * 0.72f))
            {
                // Arm is already close to the open receptacle; retract clear before closing dust covers.
                _targetPort.RequestAutoOpen(true);
                _stowAfterRetract = stowAfter;
                float startDist = ComputeCurrentAxialDistanceToPort(_targetPort);
                BeginAxialGlide(startDist, approachStandoff, 0.34f);
                _mode = ArmMode.Retracting;
                UpdateStatusText();
            }
            else
            {
                CancelTargetClaimIfApproaching();
                _mode = ArmMode.IdleReady;
                if (stowAfter) CommandStow();
                else UpdateStatusText();
            }
        }

        public void CommandEmergencyBreakaway(string reason)
        {
            EmitCryoPurgeBurst();
            _transfer.StopAll();
            _transfer.Clear();
            connectedPortIdStr = "";
            _orbitalGuideActive = false;

            if (_connectedPort != null)
            {
                _connectedPort.ReleaseClaim(this);
                _connectedPort = null;
            }
            if (_targetPort != null)
            {
                _targetPort.RequestAutoOpen(false);
                _targetPort = null;
            }
            _couplerMateProgress = 0f;
            ApplyCouplerHardwareVisuals();
            _mode = ArmMode.IdleReady;
            UpdateStatusText();

            if (!string.IsNullOrEmpty(reason))
            {
                ScreenMessages.PostScreenMessage("Umbilical Quick-Disconnect: " + reason, 3.5f, ScreenMessageStyle.UPPER_CENTER);
            }
        }

        public void NotifyPortDestroyed(ModuleUmbilicalPort port)
        {
            if (port == _connectedPort || port == _targetPort)
            {
                CommandEmergencyBreakaway("Target receptacle unavailable");
            }
        }

        public void SetGizmoMode(bool enable)
        {
            if (!_transformsValid) return;
            if (enable)
            {
                if (IsCoupled && !CanUseOrbitalHold) return;
                ReleasePilotLock();
                if (!IsCoupled)
                {
                    CancelTargetClaimIfApproaching();
                    _mode = ArmMode.ManualGizmo;
                }
                else
                {
                    _orbitalGuideActive = true;
                }
                SyncGhostToCurrentTip();
                UpdateStatusText();
            }
            else
            {
                _orbitalGuideActive = false;
                if (_mode == ArmMode.ManualGizmo)
                {
                    _mode = ArmMode.IdleReady;
                    UpdateStatusText();
                }
            }
        }

        public void SetPilotMode(bool enable)
        {
            if (!_transformsValid) return;
            if (enable)
            {
                if (IsCoupled && !CanUseOrbitalHold) return;
                if (!IsCoupled)
                {
                    CancelTargetClaimIfApproaching();
                    _mode = ArmMode.ManualPilot;
                }
                else
                {
                    _orbitalGuideActive = true;
                }
                SyncGhostToCurrentTip();
                AcquirePilotLock();
                UpdateStatusText();
            }
            else
            {
                _orbitalGuideActive = false;
                ReleasePilotLock();
                if (_mode == ArmMode.ManualPilot)
                {
                    _mode = ArmMode.IdleReady;
                    UpdateStatusText();
                }
            }
        }

        public bool IsPilotModeActive => _mode == ArmMode.ManualPilot || _pilotLockActive;

        public void SetGhostTargetWorld(Vector3 worldPos, Quaternion worldRot)
        {
            Transform root = ArmRoot;
            _ghostLocalPos = root.InverseTransformPoint(worldPos);
            _ghostLocalRot = Quaternion.Inverse(root.rotation) * worldRot;
            _ghostLocalRot.Normalize();

            // Evaluate reachability immediately for visual color feedback.
            _reachStatus = _kinematics.SolveIK(
                Vec3d.FromUnity(_ghostLocalPos),
                Quatd.FromUnity(_ghostLocalRot),
                _currQ,
                preferElbowUp,
                IsLandedOrSplashed,
                _targetQ,
                out _,
                out _);
        }

        public void CommandExecuteGhost()
        {
            if (!_transformsValid) return;
            _reachStatus = _kinematics.SolveIK(
                Vec3d.FromUnity(_ghostLocalPos),
                Quatd.FromUnity(_ghostLocalRot),
                _currQ,
                preferElbowUp,
                IsLandedOrSplashed,
                _targetQ,
                out _,
                out _);

            if (!IsCoupled)
            {
                BeginPresetMove(ArmMode.ManualGizmo, staggerDir: 0);
            }
        }

        public void SyncGhostToCurrentTip()
        {
            Transform root = ArmRoot;
            Transform tip = CouplerTip;
            _ghostLocalPos = root.InverseTransformPoint(tip.position);
            _ghostLocalRot = Quaternion.Inverse(root.rotation) * tip.rotation;
            _ghostLocalRot.Normalize();
            _reachStatus = ReachStatus.Reachable;
        }

        public Vector3 GetGhostWorldPos() => ArmRoot.TransformPoint(_ghostLocalPos);
        public Quaternion GetGhostWorldRot() => ArmRoot.rotation * _ghostLocalRot;

        /// <summary>
        /// Aligns the ghost connector orientation directly toward the nearest UPR-1 port in reach
        /// while preserving its current position, making manual axial slide-in effortless.
        /// </summary>
        public bool AlignGhostToNearestPort()
        {
            ModuleUmbilicalPort port = _targetPort ?? FindNearestFreePortInReach();
            if (port == null) return false;
            Quaternion targetRot = port.ComputeMatedTipRotationWorld(GetGhostWorldRot());
            SetGhostTargetWorld(GetGhostWorldPos(), targetRot);
            return true;
        }

        /// <summary>
        /// Checks whether the ghost coupler's forward laser sightline (+Y) is aimed closely at any nearby UPR-1 port.
        /// Zero allocations via UmbilicalPortRegistry.
        /// </summary>
        public bool IsGhostSightlineOnPort()
        {
            Vector3 orig = GetGhostWorldPos();
            Vector3 fwd = GetGhostWorldRot() * Vector3.up;
            int count = UmbilicalPortRegistry.Count;
            for (int i = 0; i < count; i++)
            {
                ModuleUmbilicalPort p = UmbilicalPortRegistry.GetAt(i);
                if (p == null || p.vessel == null || p.vessel == vessel) continue;
                Vector3 toPort = p.MateTransform.position - orig;
                float along = Vector3.Dot(toPort, fwd);
                if (along < 0.02f || along > 2.2f) continue;
                Vector3 perp = toPort - fwd * along;
                if (perp.sqrMagnitude <= 0.032f) // within ~18 cm radius of receptacle center
                {
                    return true;
                }
            }
            return false;
        }

        public ModuleUmbilicalPort FindNearestFreePortInReach()
        {
            UmbilicalPortRegistry.PruneNulls();
            Transform root = ArmRoot;
            Vector3 shoulderWorld = root.TransformPoint(new Vector3(0f, (float)_kinematics.ShoulderHeight, 0f));
            float maxDist = (float)(_kinematics.MaxShoulderReach * root.lossyScale.y) + 0.15f;

            ModuleUmbilicalPort best = null;
            float bestDistSq = maxDist * maxDist;

            int count = UmbilicalPortRegistry.Count;
            for (int i = 0; i < count; i++)
            {
                ModuleUmbilicalPort p = UmbilicalPortRegistry.GetAt(i);
                if (p == null || p.vessel == null || p.vessel == vessel) continue;
                if (p.IsConnected && p.ConnectedArm != this) continue;

                float dSq = (p.MateTransform.position - shoulderWorld).sqrMagnitude;
                if (dSq < bestDistSq)
                {
                    bestDistSq = dSq;
                    best = p;
                }
            }
            return best;
        }

        public float ComputeShoulderDistanceToPort(ModuleUmbilicalPort port)
        {
            if (port == null) return 999f;
            Transform root = ArmRoot;
            Vector3 shoulderWorld = root.TransformPoint(new Vector3(0f, (float)_kinematics.ShoulderHeight, 0f));
            return Vector3.Distance(shoulderWorld, port.MateTransform.position);
        }

        public bool IsPortInReach(ModuleUmbilicalPort port)
        {
            if (port == null) return false;
            float maxWorldReach = (float)(_kinematics.MaxShoulderReach * ArmRoot.lossyScale.y) - 0.05f;
            return ComputeShoulderDistanceToPort(port) <= maxWorldReach;
        }

        // ==================== FIXEDUPDATE / UPDATE (TRUE SLEEP-ON-IDLE) ====================

        private void Update()
        {
            if (!HighLogic.LoadedSceneIsFlight || !_transformsValid) return;

            if (_rebindPending)
            {
                if (--_rebindDelayFrames <= 0)
                {
                    _rebindPending = false;
                    TryRestoreSavedConnection();
                }
                return;
            }

            // Keyboard piloting runs ONLY while Pilot mode is active and this vessel is active.
            if (_pilotLockActive)
            {
                if (FlightGlobals.ActiveVessel != vessel || !ArmControlWindow.IsOpenFor(this))
                {
                    SetPilotMode(false);
                }
                else
                {
                    ProcessPilotKeyboardInput(Time.deltaTime);
                }
            }
        }

        private void FixedUpdate()
        {
            if (!HighLogic.LoadedSceneIsFlight || !_transformsValid) return;

            // TRUE SLEEP-ON-IDLE: single branch exit -> 0.00 ms CPU when stationary!
            if (_mode == ArmMode.Stowed || _mode == ArmMode.IdleReady)
            {
                return;
            }

            double dt = TimeWarp.fixedDeltaTime;
            if (dt <= 0.0) return;

            switch (_mode)
            {
                case ArmMode.MovingPreset:
                    StepMovingPreset(dt);
                    break;
                case ArmMode.Approaching:
                    StepApproaching(dt);
                    break;
                case ArmMode.Connecting:
                    StepConnecting(dt);
                    break;
                case ArmMode.Connected:
                    StepConnected(dt);
                    break;
                case ArmMode.Retracting:
                    StepRetracting(dt);
                    break;
                case ArmMode.ManualGizmo:
                    StepManualGizmo(dt);
                    break;
                case ArmMode.ManualPilot:
                    StepManualPilot(dt);
                    break;
            }
        }

        private void StepMovingPreset(double dt)
        {
            if (!ConsumeActuatorPower(dt)) return;

            _presetElapsed += dt;
            double uGlobal = _presetDuration > 1e-4 ? (_presetElapsed / _presetDuration) : 1.0;
            if (uGlobal > 1.0) uGlobal = 1.0;

            // Choreographed 5th-order minimum-jerk S-curve with subtle organic phase stagger
            // (zero velocity & zero acceleration at start and rest -> heavy, fluid NASA arm motion).
            const double activeWindow = 0.88;
            for (int i = 0; i < ArmKinematics.JointCount; i++)
            {
                double delay = 0.0;
                if (_presetStaggerDir > 0)
                {
                    // Deploy: shoulder lifts gently first, elbow opens smoothly, wrist settles last.
                    delay = (i <= 1) ? 0.0 : (i == 2 ? 0.05 : 0.12);
                }
                else if (_presetStaggerDir < 0)
                {
                    // Stow: wrist tucks cleanly first, elbow folds, heavy shoulder seats last.
                    delay = (i >= 3) ? 0.0 : (i == 2 ? 0.05 : 0.12);
                }

                double uLocal = (uGlobal - delay) / activeWindow;
                if (uLocal < 0.0) uLocal = 0.0;
                else if (uLocal > 1.0) uLocal = 1.0;

                double s = ArmKinematics.MinimumJerk(uLocal);
                double ds = ArmKinematics.MinimumJerkDeriv(uLocal) / Math.Max(0.1, _presetDuration * activeWindow);

                JointSpec js = _kinematics.GetJointSpec(i);
                double delta = js.Continuous
                    ? ArmKinematics.ShortestDeltaRad(_presetStartQ[i], _targetQ[i])
                    : (_targetQ[i] - _presetStartQ[i]);

                _currQ[i] = _kinematics.ClampJointRad(i, _presetStartQ[i] + delta * s);
                _jointVel[i] = delta * ds;
            }

            ApplyJointTransforms(false);

            if (uGlobal >= 1.0)
            {
                ZeroJointVelocities();
                _mode = _presetDestination;
                PersistJointAngles();
                SyncGhostToCurrentTip();
                UpdateStatusText();
            }
        }

        private void StepApproaching(double dt)
        {
            if (_targetPort == null || _targetPort.vessel == null)
            {
                CommandEmergencyBreakaway(null);
                return;
            }

            if (!ConsumeActuatorPower(dt)) return;

            Transform mate = _targetPort.MateTransform;
            Vector3 standoffWorld = mate.position + mate.up * approachStandoff;
            Quaternion targetRotWorld = _targetPort.ComputeMatedTipRotationWorld(CouplerTip.rotation);

            Transform root = ArmRoot;
            Vec3d localPos = Vec3d.FromUnity(root.InverseTransformPoint(standoffWorld));
            Quatd localRot = Quatd.FromUnity(Quaternion.Inverse(root.rotation) * targetRotWorld).Normalized();

            _reachStatus = _kinematics.SolveIK(localPos, localRot, _currQ, preferElbowUp, IsLandedOrSplashed, _targetQ, out double posErr, out double angErr);
            if (_reachStatus == ReachStatus.OutOfReach && posErr > 0.25)
            {
                ScreenMessages.PostScreenMessage("Target receptacle moved out of reach.", 3f, ScreenMessageStyle.UPPER_CENTER);
                CancelTargetClaimIfApproaching();
                ZeroJointVelocities();
                _mode = ArmMode.IdleReady;
                UpdateStatusText();
                return;
            }

            bool moved = _kinematics.StepJointsWeighted(_currQ, _jointVel, _targetQ, dt, 1.0, 1.0);
            ApplyJointTransforms(false);

            // Check standoff arrival & smooth velocity settle before axial mate.
            float worldPosErr = Vector3.Distance(CouplerTip.position, standoffWorld);
            float worldAngErr = Quaternion.Angle(CouplerTip.rotation, targetRotWorld);
            bool settled = !moved || (worldPosErr < connectTolerancePos && worldAngErr < connectToleranceAng && MaxAbsJointVel() < 0.08);

            if (settled)
            {
                if (_autoConnectAfterApproach)
                {
                    if (_targetPort.IsCoverOpen)
                    {
                        CommandBeginFinalConnect();
                    }
                }
                else
                {
                    ZeroJointVelocities();
                    _mode = ArmMode.IdleReady;
                    PersistJointAngles();
                    SyncGhostToCurrentTip();
                    UpdateStatusText();
                }
            }
        }

        private void StepConnecting(double dt)
        {
            if (_targetPort == null || _targetPort.vessel == null)
            {
                CommandEmergencyBreakaway(null);
                return;
            }

            if (!ConsumeActuatorPower(dt)) return;

            // Weighted minimum-jerk S-curve axial glide straight into the receptacle (soft cushioned contact).
            _axialGlideProgress = Mathf.MoveTowards(_axialGlideProgress, 1f, (float)dt / Mathf.Max(0.4f, _axialGlideDuration));
            double sCurve = ArmKinematics.MinimumJerk(_axialGlideProgress);
            _axialSlideDist = Mathf.Lerp(_axialStartDist, _axialEndDist, (float)sCurve);

            Transform mate = _targetPort.MateTransform;
            Vector3 desiredWorldPos = mate.position + mate.up * _axialSlideDist;
            Quaternion desiredWorldRot = _targetPort.ComputeMatedTipRotationWorld(CouplerTip.rotation);

            Transform root = ArmRoot;
            Vec3d localPos = Vec3d.FromUnity(root.InverseTransformPoint(desiredWorldPos));
            Quatd localRot = Quatd.FromUnity(Quaternion.Inverse(root.rotation) * desiredWorldRot).Normalized();

            _reachStatus = _kinematics.SolveIK(localPos, localRot, _currQ, preferElbowUp, IsLandedOrSplashed, _targetQ, out double posErr, out _);
            if (_reachStatus == ReachStatus.OutOfReach && posErr > 0.20)
            {
                CommandEmergencyBreakaway("Target out of reach during connect");
                return;
            }

            _kinematics.StepJointsWeighted(_currQ, _jointVel, _targetQ, dt, 1.25, 1.45);
            ApplyJointTransforms(false);

            if (_axialGlideProgress >= 0.999f)
            {
                float finalErr = Vector3.Distance(CouplerTip.position, mate.position);
                if (finalErr <= connectTolerancePos * 1.4f)
                {
                    ZeroJointVelocities();
                    CompleteConnection(_targetPort);
                }
            }
        }

        private void CompleteConnection(ModuleUmbilicalPort port)
        {
            if (!port.TryClaim(this))
            {
                CommandEmergencyBreakaway("Receptacle already occupied");
                return;
            }

            _connectedPort = port;
            _targetPort = port;
            connectedPortIdStr = port.part != null ? port.part.persistentId.ToString() : "";
            _mode = ArmMode.Connected;
            _hasTrackedCache = false;
            _couplerMateProgress = 0.01f;

            // Initialize orbital hold guidance off by default (steady station-keeping).
            _orbitalGuideActive = false;

            _transfer.Bind(vessel, port.vessel);
            PersistJointAngles();
            SyncGhostToCurrentTip();
            UpdateStatusText();

            ScreenMessages.PostScreenMessage("Umbilical coupled to " + port.GetDisplayLabel(), 2.8f, ScreenMessageStyle.UPPER_CENTER);
        }

        private void StepConnected(double dt)
        {
            if (_connectedPort == null || _connectedPort.vessel == null || _connectedPort.part == null)
            {
                CommandEmergencyBreakaway("Connection lost");
                return;
            }

            // 1. Animate 2-stage mechanical coupler lock (heavy jaws lock first, then cryo nozzle extends).
            if (_couplerMateProgress < 1f)
            {
                _couplerMateProgress = Mathf.MoveTowards(_couplerMateProgress, 1f, (float)dt * 1.05f);
                ApplyCouplerHardwareVisuals();
            }

            // 2. Check reach / breakaway envelope.
            Transform root = ArmRoot;
            Transform mate = _connectedPort.MateTransform;
            Vector3 localPosV = root.InverseTransformPoint(mate.position);
            double dx = localPosV.x;
            double dy = localPosV.y - _kinematics.ShoulderHeight;
            double dz = localPosV.z;
            double shoulderDist = Math.Sqrt(dx * dx + dy * dy + dz * dz);

            if (shoulderDist > _kinematics.MaxShoulderReach + breakawayMargin)
            {
                CommandEmergencyBreakaway("Reach limit exceeded");
                return;
            }

            // 3. Tracking or orbital guidance.
            if (_orbitalGuideActive && orbitalHoldEnabled && CanUseOrbitalHold)
            {
                // User is gently guiding a coupled orbital target with Gizmo or Pilot!
                if (_gizmoLiveFollow || _pilotLockActive)
                {
                    if (_kinematics.StepJointsWeighted(_currQ, _jointVel, _targetQ, dt, 0.55, 0.65))
                    {
                        ApplyJointTransforms(false);
                    }
                }
            }
            else
            {
                // Zero-cost skip when both vessels are stationary (e.g., surface refueling on Mun/Minmus!).
                Quaternion localRotQ = Quaternion.Inverse(root.rotation) * _connectedPort.ComputeMatedTipRotationWorld(CouplerTip.rotation);
                localRotQ.Normalize();

                bool targetShifted = !_hasTrackedCache
                    || (localPosV - _lastTrackedLocalPos).sqrMagnitude > 6.4e-7f // > 0.8 mm
                    || Quaternion.Angle(localRotQ, _lastTrackedLocalRot) > 0.08f;

                if (targetShifted)
                {
                    _lastTrackedLocalPos = localPosV;
                    _lastTrackedLocalRot = localRotQ;
                    _hasTrackedCache = true;

                    _reachStatus = _kinematics.SolveIK(
                        Vec3d.FromUnity(localPosV),
                        Quatd.FromUnity(localRotQ),
                        _currQ,
                        preferElbowUp,
                        IsLandedOrSplashed,
                        _targetQ,
                        out double posErr,
                        out _);

                    if (_reachStatus == ReachStatus.OutOfReach && posErr > breakawayMargin)
                    {
                        CommandEmergencyBreakaway("Joint limit exceeded");
                        return;
                    }

                    // Track smoothly in connected mode with damped inertia.
                    _kinematics.StepJointsWeighted(_currQ, _jointVel, _targetQ, dt, 1.8, 2.2);
                    ApplyJointTransforms(false);
                }
            }

            // 4. Optional gentle Orbital Hold (ONLY when both vessels are orbiting and unpacked!).
            if (orbitalHoldEnabled && CanUseOrbitalHold && !vessel.packed && !_connectedPort.vessel.packed)
            {
                ApplyOrbitalSoftHold((float)dt);
            }

            // 5. Cross-vessel propellant transfer (runs ONLY when at least one channel is pumping!).
            if (_transfer.HasActiveTransfer)
            {
                _transfer.Step(dt, baseFlowUnitsPerSec, baseFlowPercentPerSec, flowSpeedMult, pumpEcPerSec);
                IsLowPower = _transfer.IsLowPower;
            }
            else
            {
                IsLowPower = false;
            }
        }

        private void ApplyOrbitalSoftHold(float dt)
        {
            Vessel tgt = _connectedPort.vessel;
            if (tgt == null || vessel == null) return;

            // Gentle mass-proportional PD damping kills relative drift in orbit without stressing joints.
            Vector3 relVel = tgt.rb_velocity - vessel.rb_velocity;
            Vector3 desiredWorldPos = CouplerTip.position;
            Vector3 posErr = desiredWorldPos - _connectedPort.MateTransform.position;

            // Only apply force if drift or offset is non-trivial.
            if (relVel.sqrMagnitude < 1e-6f && posErr.sqrMagnitude < 1e-5f) return;

            const float kp = 0.85f;
            const float kd = 1.65f;
            Vector3 accel = posErr * kp - relVel * kd;

            float mag = accel.magnitude;
            if (mag > orbitalHoldMaxAccel)
            {
                accel *= (orbitalHoldMaxAccel / mag);
            }

            // Distribute acceleration proportionally to lighter/both vessels by inverse mass (Newton's 3rd law!).
            double mArm = Math.Max(0.1, vessel.totalMass);
            double mTgt = Math.Max(0.1, tgt.totalMass);
            double invTotal = 1.0 / (mArm + mTgt);

            Vector3 tgtAccel = accel * (float)(mArm * invTotal);
            Vector3 armAccel = -accel * (float)(mTgt * invTotal);

            ApplyUniformVesselAccel(tgt, tgtAccel);
            ApplyUniformVesselAccel(vessel, armAccel);
        }

        private static void ApplyUniformVesselAccel(Vessel v, Vector3 accel)
        {
            if (v == null || accel.sqrMagnitude < 1e-8f) return;
            List<Part> parts = v.parts;
            for (int i = 0; i < parts.Count; i++)
            {
                Part p = parts[i];
                if (p != null && p.rb != null && !p.rb.isKinematic)
                {
                    p.rb.AddForce(accel, ForceMode.Acceleration);
                }
            }
        }

        private void StepRetracting(double dt)
        {
            // Stage 1: Retract cryo nozzle cleanly first, then open the 4 capture jaws (~0.80s reverse sequence).
            if (_couplerMateProgress > 0f)
            {
                _couplerMateProgress = Mathf.MoveTowards(_couplerMateProgress, 0f, (float)dt * 1.25f);
                ApplyCouplerHardwareVisuals();
                return;
            }

            if (_targetPort == null || _targetPort.vessel == null)
            {
                _targetPort = null;
                ZeroJointVelocities();
                if (_stowAfterRetract) CommandStow();
                else
                {
                    _mode = ArmMode.IdleReady;
                    UpdateStatusText();
                }
                return;
            }

            // Stage 2: Weighted minimum-jerk S-curve axial pull-back clear of the open dust covers.
            _axialGlideProgress = Mathf.MoveTowards(_axialGlideProgress, 1f, (float)dt / Mathf.Max(0.4f, _axialGlideDuration));
            double sCurve = ArmKinematics.MinimumJerk(_axialGlideProgress);
            _axialSlideDist = Mathf.Lerp(_axialStartDist, _axialEndDist, (float)sCurve);

            Transform mate = _targetPort.MateTransform;
            Vector3 desiredWorldPos = mate.position + mate.up * _axialSlideDist;
            Quaternion desiredWorldRot = _targetPort.ComputeMatedTipRotationWorld(CouplerTip.rotation);

            Transform root = ArmRoot;
            Vec3d localPos = Vec3d.FromUnity(root.InverseTransformPoint(desiredWorldPos));
            Quatd localRot = Quatd.FromUnity(Quaternion.Inverse(root.rotation) * desiredWorldRot).Normalized();

            _kinematics.SolveIK(localPos, localRot, _currQ, preferElbowUp, IsLandedOrSplashed, _targetQ, out _, out _);
            bool moved = _kinematics.StepJointsWeighted(_currQ, _jointVel, _targetQ, dt, 1.25, 1.45);
            ApplyJointTransforms(false);

            // Verify the actual physical coupler tip has cleared the dust-cover sweep before closing covers!
            float actualClearance = Vector3.Dot(CouplerTip.position - mate.position, mate.up);
            bool physicallyClear = actualClearance >= approachStandoff * 0.72f || !moved;

            if (_axialGlideProgress >= 0.999f && physicallyClear)
            {
                _targetPort.RequestAutoOpen(false);
                _targetPort = null;
                ZeroJointVelocities();
                PersistJointAngles();
                SyncGhostToCurrentTip();

                if (_stowAfterRetract)
                {
                    _stowAfterRetract = false;
                    CommandStow();
                }
                else
                {
                    _mode = ArmMode.IdleReady;
                    UpdateStatusText();
                }
            }
        }

        private void StepManualGizmo(double dt)
        {
            if (!_gizmoLiveFollow) return;
            if (!ConsumeActuatorPower(dt)) return;

            bool moved = _kinematics.StepJointsWeighted(_currQ, _jointVel, _targetQ, dt, 1.0, 1.15);
            if (moved)
            {
                ApplyJointTransforms(false);
                PersistJointAngles();
            }
        }

        private void StepManualPilot(double dt)
        {
            if (!ConsumeActuatorPower(dt)) return;
            bool moved = _kinematics.StepJointsWeighted(_currQ, _jointVel, _targetQ, dt, 1.15, 1.35);
            if (moved)
            {
                ApplyJointTransforms(false);
                PersistJointAngles();
            }
        }

        private void ZeroJointVelocities()
        {
            for (int i = 0; i < ArmKinematics.JointCount; i++) _jointVel[i] = 0.0;
        }

        private double MaxAbsJointVel()
        {
            double m = 0.0;
            for (int i = 0; i < ArmKinematics.JointCount; i++)
            {
                double a = Math.Abs(_jointVel[i]);
                if (a > m) m = a;
            }
            return m;
        }

        private void ProcessPilotKeyboardInput(float dt)
        {
            if (dt <= 0f) return;

            Vector3 moveIn = Vector3.zero;
            if (Input.GetKey(KeyCode.L)) moveIn.x += 1f;
            if (Input.GetKey(KeyCode.J)) moveIn.x -= 1f;
            if (Input.GetKey(KeyCode.I)) moveIn.y += 1f;
            if (Input.GetKey(KeyCode.K)) moveIn.y -= 1f;
            if (Input.GetKey(KeyCode.H)) moveIn.z += 1f;
            if (Input.GetKey(KeyCode.N)) moveIn.z -= 1f;

            Vector3 rotIn = Vector3.zero;
            if (Input.GetKey(KeyCode.W)) rotIn.x += 1f;
            if (Input.GetKey(KeyCode.S)) rotIn.x -= 1f;
            if (Input.GetKey(KeyCode.E)) rotIn.y += 1f;
            if (Input.GetKey(KeyCode.Q)) rotIn.y -= 1f;
            if (Input.GetKey(KeyCode.D)) rotIn.z -= 1f;
            if (Input.GetKey(KeyCode.A)) rotIn.z += 1f;

            if (moveIn.sqrMagnitude < 1e-4f && rotIn.sqrMagnitude < 1e-4f) return;

            bool fine = Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift)
                || FlightInputHandler.fetch != null && FlightInputHandler.fetch.precisionMode;
            float mult = _pilotSpeedScale * (fine ? 0.25f : 1.0f);

            float linSpeed = pilotLinearSpeed * mult;
            float angSpeed = 38f * mult;

            Vector3 right, up, fwd;
            if (_pilotFrame == ControlFrame.Tool)
            {
                Quaternion tipRot = GetGhostWorldRot();
                right = tipRot * Vector3.right;
                // In Tool frame: H/N drives straight along coupler mating axis (+Y)!
                fwd = tipRot * Vector3.up;
                up = tipRot * Vector3.forward;
            }
            else if (_pilotFrame == ControlFrame.Base)
            {
                Transform root = ArmRoot;
                right = root.right;
                up = root.up;
                fwd = root.forward;
            }
            else
            {
                Camera cam = FlightCamera.fetch != null ? FlightCamera.fetch.mainCamera : Camera.main;
                if (cam != null)
                {
                    right = cam.transform.right;
                    up = cam.transform.up;
                    fwd = cam.transform.forward;
                }
                else
                {
                    right = Vector3.right;
                    up = Vector3.up;
                    fwd = Vector3.forward;
                }
            }

            Vector3 worldPos = GetGhostWorldPos();
            Quaternion worldRot = GetGhostWorldRot();

            if (moveIn.sqrMagnitude > 1e-4f)
            {
                if (moveIn.sqrMagnitude > 1f) moveIn.Normalize();
                Vector3 deltaWorld = (right * moveIn.x + up * moveIn.y + fwd * moveIn.z) * (linSpeed * dt);
                worldPos += deltaWorld;
            }

            if (rotIn.sqrMagnitude > 1e-4f)
            {
                Quaternion dq = Quaternion.AngleAxis(rotIn.x * angSpeed * dt, right)
                    * Quaternion.AngleAxis(rotIn.z * angSpeed * dt, up)
                    * Quaternion.AngleAxis(rotIn.y * angSpeed * dt, fwd);
                worldRot = dq * worldRot;
                worldRot.Normalize();
            }

            SetGhostTargetWorld(worldPos, worldRot);
        }

        // ==================== TRANSFORM & HARDWARE APPLICATION ====================

        private void ApplyJointTransforms(bool force)
        {
            if (!_transformsValid) return;

            for (int i = 0; i < ArmKinematics.JointCount; i++)
            {
                double deg = _currQ[i] * RadToDeg;
                if (!force && Math.Abs(deg - _appliedDeg[i]) < 1e-4) continue;
                _appliedDeg[i] = deg;

                JointSpec spec = _kinematics.GetJointSpec(i);
                _joints[i].localRotation = Quaternion.AngleAxis((float)deg, spec.LocalAxis.ToUnity());
            }
        }

        private void SetJointsImmediateDeg(double[] degs)
        {
            for (int i = 0; i < ArmKinematics.JointCount; i++)
            {
                _currQ[i] = degs[i] * DegToRad;
                _targetQ[i] = _currQ[i];
            }
            ApplyJointTransforms(true);
        }

        private void PersistJointAngles()
        {
            j0Deg = (float)(_currQ[0] * RadToDeg);
            j1Deg = (float)(_currQ[1] * RadToDeg);
            j2Deg = (float)(_currQ[2] * RadToDeg);
            j3Deg = (float)(_currQ[3] * RadToDeg);
            j4Deg = (float)(_currQ[4] * RadToDeg);
            j5Deg = (float)(_currQ[5] * RadToDeg);
            savedMode = (int)_mode;
        }

        private void ApplyCouplerHardwareVisuals()
        {
            // Weighted 2-stage mechanical sequence:
            //   Lock (0 -> 1): Capture jaws clamp firmly first (0.00..0.58), then cryo nozzle drives forward (0.38..1.00).
            //   Unlock (1 -> 0): Nozzle retracts cleanly first, then jaws release outward.
            float tJaw = Mathf.Clamp01(_couplerMateProgress / 0.58f);
            float uJaw = (float)ArmKinematics.MinimumJerk(tJaw);

            float tNozzle = Mathf.Clamp01((_couplerMateProgress - 0.38f) / 0.62f);
            float uNozzle = (float)ArmKinematics.MinimumJerk(tNozzle);

            if (_couplerNozzle != null)
            {
                _couplerNozzle.localPosition = _nozzleBaseLocalPos + new Vector3(0f, uNozzle * nozzleExtendDistance, 0f);
            }

            if (_latches != null)
            {
                float latchAngle = Mathf.Lerp(latchOpenAngle, latchClosedAngle, uJaw);
                Quaternion pitchQ = Quaternion.AngleAxis(latchAngle, Vector3.right);
                for (int i = 0; i < _latches.Length; i++)
                {
                    if (_latches[i] != null)
                    {
                        _latches[i].localRotation = _latchBaseLocalRot[i] * pitchQ;
                    }
                }
            }
        }

        private bool ConsumeActuatorPower(double dt)
        {
            if (armMoveEcPerSec <= 0.0 || vessel == null)
            {
                IsLowPower = false;
                return true;
            }

            if (!_ecCacheValid) RebuildEcCache();
            if (_armVesselEcCache.Count == 0)
            {
                IsLowPower = false;
                return true;
            }

            double needed = armMoveEcPerSec * dt;
            double avail = 0.0;
            for (int i = 0; i < _armVesselEcCache.Count; i++)
            {
                PartResource pr = _armVesselEcCache[i];
                if (pr != null && pr.flowState) avail += pr.amount;
            }

            if (avail < needed * 0.25)
            {
                IsLowPower = true;
                return false;
            }

            double remain = needed;
            for (int i = 0; i < _armVesselEcCache.Count && remain > 1e-7; i++)
            {
                PartResource pr = _armVesselEcCache[i];
                if (pr == null || !pr.flowState || pr.amount <= 0.0) continue;
                double take = Math.Min(pr.amount, remain);
                pr.amount -= take;
                remain -= take;
            }
            IsLowPower = false;
            return true;
        }

        private void RebuildEcCache()
        {
            _armVesselEcCache.Clear();
            _ecCacheValid = true;
            if (vessel == null || PartResourceLibrary.Instance == null) return;
            PartResourceDefinition ecDef = PartResourceLibrary.Instance.GetDefinition("ElectricCharge");
            if (ecDef == null) return;
            int ecId = ecDef.id;

            List<Part> parts = vessel.parts;
            for (int i = 0; i < parts.Count; i++)
            {
                Part p = parts[i];
                if (p == null) continue;
                PartResourceList rList = p.Resources;
                for (int r = 0; r < rList.Count; r++)
                {
                    PartResource pr = rList[r];
                    if (pr != null && pr.info != null && pr.info.id == ecId && pr.maxAmount > 0.0)
                    {
                        _armVesselEcCache.Add(pr);
                    }
                }
            }
        }

        private void TryRestoreSavedConnection()
        {
            if (string.IsNullOrEmpty(connectedPortIdStr)) return;
            if (!uint.TryParse(connectedPortIdStr, out uint partId))
            {
                connectedPortIdStr = "";
                return;
            }

            ModuleUmbilicalPort port = UmbilicalPortRegistry.FindByPartId(partId);
            if (port == null || !IsPortInReach(port))
            {
                connectedPortIdStr = "";
                _mode = ArmMode.IdleReady;
                UpdateStatusText();
                return;
            }

            CompleteConnection(port);
            _couplerMateProgress = 1f;
            ApplyCouplerHardwareVisuals();
        }

        private void CancelTargetClaimIfApproaching()
        {
            if (_targetPort != null && _targetPort != _connectedPort)
            {
                _targetPort.RequestAutoOpen(false);
                _targetPort = null;
            }
        }

        private float ComputeCurrentAxialDistanceToPort(ModuleUmbilicalPort port)
        {
            Transform mate = port.MateTransform;
            float d = Vector3.Dot(CouplerTip.position - mate.position, mate.up);
            return Mathf.Max(0.02f, d);
        }

        private void AcquirePilotLock()
        {
            if (_pilotLockActive) return;
            InputLockManager.SetControlLock(
                ControlTypes.RCS | ControlTypes.YAW | ControlTypes.PITCH | ControlTypes.ROLL,
                _pilotLockId);
            _pilotLockActive = true;
        }

        private void ReleasePilotLock()
        {
            if (!_pilotLockActive) return;
            InputLockManager.RemoveControlLock(_pilotLockId);
            _pilotLockActive = false;
        }

        /// <summary>
        /// Zero-idle-cost cryogenic purge vapor puff emitted once on umbilical quick-disconnect.
        /// </summary>
        private void EmitCryoPurgeBurst()
        {
            if (_couplerTip == null) return;
            if (_purgeFx == null)
            {
                GameObject fxGo = new GameObject("UmbilicalArm_CryoPurgeFX");
                fxGo.transform.SetParent(_couplerTip, false);
                fxGo.transform.localPosition = Vector3.zero;
                fxGo.transform.localRotation = Quaternion.LookRotation(Vector3.up, Vector3.forward);

                _purgeFx = fxGo.AddComponent<ParticleSystem>();
                ParticleSystem.MainModule main = _purgeFx.main;
                main.playOnAwake = false;
                main.loop = false;
                main.duration = 1.0f;
                main.startLifetime = new ParticleSystem.MinMaxCurve(0.45f, 0.85f);
                main.startSpeed = new ParticleSystem.MinMaxCurve(0.6f, 1.6f);
                main.startSize = new ParticleSystem.MinMaxCurve(0.08f, 0.22f);
                main.startColor = new Color(0.92f, 0.96f, 1.0f, 0.42f);
                main.simulationSpace = ParticleSystemSimulationSpace.World;
                main.maxParticles = 32;

                ParticleSystem.EmissionModule em = _purgeFx.emission;
                em.enabled = false;

                ParticleSystem.ShapeModule shape = _purgeFx.shape;
                shape.shapeType = ParticleSystemShapeType.Cone;
                shape.angle = 32f;
                shape.radius = 0.08f;

                ParticleSystem.ColorOverLifetimeModule col = _purgeFx.colorOverLifetime;
                col.enabled = true;
                Gradient grad = new Gradient();
                grad.SetKeys(
                    new[] { new GradientColorKey(Color.white, 0f), new GradientColorKey(Color.white, 1f) },
                    new[] { new GradientAlphaKey(0.45f, 0f), new GradientAlphaKey(0f, 1f) }
                );
                col.color = grad;

                ParticleSystemRenderer rend = fxGo.GetComponent<ParticleSystemRenderer>();
                if (rend != null)
                {
                    Shader sh = Shader.Find("Particles/Standard Unlit") ?? Shader.Find("Legacy Shaders/Particles/Alpha Blended");
                    if (sh != null)
                    {
                        Material m = new Material(sh) { hideFlags = HideFlags.HideAndDontSave };
                        m.color = new Color(0.92f, 0.96f, 1.0f, 0.45f);
                        rend.sharedMaterial = m;
                    }
                }
            }

            _purgeFx.Emit(16);
        }

        private void UpdateStatusText()
        {
            switch (_mode)
            {
                case ArmMode.Stowed: statusDisplay = "Stowed"; break;
                case ArmMode.IdleReady: statusDisplay = "Ready"; break;
                case ArmMode.MovingPreset: statusDisplay = "Moving"; break;
                case ArmMode.Approaching: statusDisplay = "Approaching"; break;
                case ArmMode.Connecting: statusDisplay = "Coupling"; break;
                case ArmMode.Connected: statusDisplay = "Coupled"; break;
                case ArmMode.Retracting: statusDisplay = "Retracting"; break;
                case ArmMode.ManualGizmo: statusDisplay = "Gizmo IK"; break;
                case ArmMode.ManualPilot: statusDisplay = "Pilot IK"; break;
                default: statusDisplay = "Ready"; break;
            }
        }
    }
}
