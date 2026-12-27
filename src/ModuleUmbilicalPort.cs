using System.Collections.Generic;
using UnityEngine;

namespace UmbilicalArm
{
    /// <summary>
    /// O(N_ports) zero-allocation registry of all loaded UPR-1 ports in Flight.
    /// Avoids scanning FlightGlobals.Vessels and thousands of parts every frame.
    /// </summary>
    public static class UmbilicalPortRegistry
    {
        private static readonly List<ModuleUmbilicalPort> _ports = new List<ModuleUmbilicalPort>(16);

        public static int Count => _ports.Count;

        public static ModuleUmbilicalPort GetAt(int index) => _ports[index];

        public static void Register(ModuleUmbilicalPort port)
        {
            if (port != null && !_ports.Contains(port))
            {
                _ports.Add(port);
            }
        }

        public static void Unregister(ModuleUmbilicalPort port)
        {
            if (port != null)
            {
                _ports.Remove(port);
            }
        }

        public static void PruneNulls()
        {
            for (int i = _ports.Count - 1; i >= 0; i--)
            {
                ModuleUmbilicalPort p = _ports[i];
                if (p == null || p.part == null || p.vessel == null)
                {
                    _ports.RemoveAt(i);
                }
            }
        }

        public static ModuleUmbilicalPort FindByPartId(uint persistentId)
        {
            if (persistentId == 0u) return null;
            for (int i = 0; i < _ports.Count; i++)
            {
                ModuleUmbilicalPort p = _ports[i];
                if (p != null && p.part != null && p.part.persistentId == persistentId)
                {
                    return p;
                }
            }
            return null;
        }
    }

    /// <summary>
    /// UPR-1 Umbilical Propellant Receptacle PartModule.
    /// True sleep-on-idle: 0.00 ms Update cost when clamshell dust covers are stationary.
    /// </summary>
    public class ModuleUmbilicalPort : PartModule
    {
        [KSPField] public string mateNodeName = "MateNode";
        [KSPField] public string coverPosZName = "CoverPosZ";
        [KSPField] public string coverNegZName = "CoverNegZ";
        [KSPField] public float coverOpenAngle = 105f;
        [KSPField] public float coverSpeedDegPerSec = 92f;

        [KSPField(isPersistant = true)]
        public bool coverCommandOpen = false;

        [KSPField(isPersistant = true)]
        public float coverProgress = 0f; // 0 = closed, 1 = open

        [KSPField(guiActive = true, guiActiveEditor = false, guiName = "Receptacle")]
        public string statusText = "Sealed";

        private Transform _mateTransform;
        private Transform _coverPosZ;
        private Transform _coverNegZ;
        private bool _isAnimating;
        private bool _autoOpenRequested;
        private ModuleUmbilicalArm _connectedArm;

        public Transform MateTransform => _mateTransform != null ? _mateTransform : part.transform;
        public ModuleUmbilicalArm ConnectedArm => _connectedArm;
        public bool IsConnected => _connectedArm != null;
        public bool IsCoverOpen => coverProgress >= 0.96f;

        public override void OnStart(StartState state)
        {
            base.OnStart(state);

            _mateTransform = part.FindModelTransform(mateNodeName);
            _coverPosZ = part.FindModelTransform(coverPosZName);
            _coverNegZ = part.FindModelTransform(coverNegZName);

            if (HighLogic.LoadedSceneIsEditor)
            {
                coverProgress = coverCommandOpen ? 1f : 0f;
                ApplyCoverVisuals();
                return;
            }

            if (HighLogic.LoadedSceneIsFlight)
            {
                UmbilicalPortRegistry.Register(this);
                coverProgress = Mathf.Clamp01(coverProgress);
                ApplyCoverVisuals();
                UpdateStatusText();
            }
        }

        private void OnDestroy()
        {
            UmbilicalPortRegistry.Unregister(this);
            if (_connectedArm != null)
            {
                _connectedArm.NotifyPortDestroyed(this);
                _connectedArm = null;
            }
        }

        [KSPEvent(guiActive = true, guiActiveEditor = true, guiName = "Toggle Dust Cover", guiActiveUnfocused = true, unfocusedRange = 8f)]
        public void EventToggleCover()
        {
            if (_connectedArm != null || _autoOpenRequested)
            {
                ScreenMessages.PostScreenMessage("Cannot close cover while propellant arm is operating at receptacle.", 3f, ScreenMessageStyle.UPPER_CENTER);
                return;
            }

            coverCommandOpen = !coverCommandOpen;
            if (HighLogic.LoadedSceneIsEditor)
            {
                coverProgress = coverCommandOpen ? 1f : 0f;
                ApplyCoverVisuals();
            }
            else
            {
                _isAnimating = true;
                UpdateStatusText();
            }
        }

        [KSPAction("Toggle Dust Cover")]
        public void ActionToggleCover(KSPActionParam param)
        {
            EventToggleCover();
        }

        public void RequestAutoOpen(bool open)
        {
            _autoOpenRequested = open;
            _isAnimating = true;
            UpdateStatusText();
        }

        public bool TryClaim(ModuleUmbilicalArm arm)
        {
            if (_connectedArm != null && _connectedArm != arm) return false;
            _connectedArm = arm;
            _autoOpenRequested = true;
            _isAnimating = true;
            UpdateStatusText();
            return true;
        }

        public void ReleaseClaim(ModuleUmbilicalArm arm, bool keepCoverOpen = false)
        {
            if (_connectedArm == arm)
            {
                _connectedArm = null;
                _autoOpenRequested = keepCoverOpen;
                _isAnimating = true;
                UpdateStatusText();
            }
        }

        private void Update()
        {
            // True sleep-on-idle: single branch exit when stationary.
            if (!_isAnimating || !HighLogic.LoadedSceneIsFlight) return;

            float target = (coverCommandOpen || _autoOpenRequested || _connectedArm != null) ? 1f : 0f;
            float rate = (coverOpenAngle > 1f ? (coverSpeedDegPerSec / coverOpenAngle) : 1.5f) * Time.deltaTime;
            coverProgress = Mathf.MoveTowards(coverProgress, target, rate);
            ApplyCoverVisuals();

            if (Mathf.Abs(coverProgress - target) < 0.0005f)
            {
                coverProgress = target;
                ApplyCoverVisuals();
                _isAnimating = false;
                UpdateStatusText();
            }
        }

        private void ApplyCoverVisuals()
        {
            // Quintic minimum-jerk S-curve (zero velocity & zero acceleration at both stops)
            // for weighty, smooth aerospace clamshell hinge actuation.
            float t = Mathf.Clamp01(coverProgress);
            float u = t * t * t * (10f + t * (-15f + 6f * t));
            float angle = u * coverOpenAngle;

            if (_coverPosZ != null)
            {
                _coverPosZ.localRotation = Quaternion.AngleAxis(+angle, Vector3.right);
            }
            if (_coverNegZ != null)
            {
                _coverNegZ.localRotation = Quaternion.AngleAxis(-angle, Vector3.right);
            }
        }

        private void UpdateStatusText()
        {
            if (_connectedArm != null) statusText = "Coupled";
            else if (_isAnimating) statusText = "Actuating";
            else if (coverProgress > 0.5f) statusText = "Open";
            else statusText = "Sealed";
        }

        /// <summary>
        /// Computes world-space target rotation for CouplerTip so its +Y mating axis faces directly
        /// into MateNode (-MateNode.up) with nearest 90-degree symmetric roll alignment.
        /// </summary>
        public Quaternion ComputeMatedTipRotationWorld(Quaternion currentTipRotWorld)
        {
            Transform mate = MateTransform;
            Vector3 desiredUp = -mate.up;
            Vector3 currentFwd = currentTipRotWorld * Vector3.forward;

            // Project current coupler +Z onto the port mating plane to pick the nearest of 4 capture notches.
            Vector3 bestFwd = mate.forward;
            float bestDot = -2f;
            Vector3 portFwd = mate.forward;
            Vector3 portRight = mate.right;

            // Check 0, 90, 180, 270 degree roll candidates with zero allocations.
            for (int i = 0; i < 4; i++)
            {
                Vector3 candidate;
                switch (i)
                {
                    case 0: candidate = portFwd; break;
                    case 1: candidate = portRight; break;
                    case 2: candidate = -portFwd; break;
                    default: candidate = -portRight; break;
                }
                float d = Vector3.Dot(currentFwd, candidate);
                if (d > bestDot)
                {
                    bestDot = d;
                    bestFwd = candidate;
                }
            }

            // Build orthonormal rotation where local +Y = desiredUp and local +Z = bestFwd.
            return Quaternion.LookRotation(bestFwd, desiredUp);
        }

        public string GetDisplayLabel()
        {
            if (vessel != null && !string.IsNullOrEmpty(vessel.vesselName))
            {
                return vessel.vesselName;
            }
            return part != null ? part.partInfo.title : "UPR-1 Port";
        }
    }
}
