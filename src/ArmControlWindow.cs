using System;
using UnityEngine;

namespace UmbilicalArm
{
    public enum ArmUiTab : byte
    {
        Auto = 0,
        Gizmo = 1,
        Pilot = 2,
        Fuel = 3
    }

    /// <summary>
    /// Singleton Flight UI & Gizmo/Cam coordinator for all PTA-1 arms.
    /// Zero idle cost: Update/OnGUI exit immediately when no arm control window is open.
    /// Zero per-frame string allocations via quantized integer caching.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class ArmControlWindow : MonoBehaviour
    {
        private const int WindowId = 847291;
        private const string UiLockId = "UmbilicalArm_WindowHover";

        private static ArmControlWindow _instance;

        private ModuleUmbilicalArm _activeArm;
        private ArmUiTab _tab = ArmUiTab.Auto;
        private Rect _windowRect = new Rect(140f, 120f, 344f, 410f);
        private bool _visible;
        private bool _uiLockActive;
        private bool _camRequested;

        private readonly ArmGizmoRenderer _gizmo = new ArmGizmoRenderer();
        private readonly ArmCouplerCam _couplerCam = new ArmCouplerCam();

        // Cached GUIStyles (built once, zero per-frame allocations).
        private bool _stylesReady;
        private GUIStyle _winStyle;
        private GUIStyle _headerStyle;
        private GUIStyle _tabStyle;
        private GUIStyle _tabActiveStyle;
        private GUIStyle _btnStyle;
        private GUIStyle _btnAccentStyle;
        private GUIStyle _btnDangerStyle;
        private GUIStyle _labelStyle;
        private GUIStyle _mutedLabelStyle;
        private GUIStyle _badgeStyle;
        private GUIStyle _barBgStyle;
        private Texture2D _texBg;
        private Texture2D _texPanel;
        private Texture2D _texAccent;
        private Texture2D _texDanger;
        private Texture2D _texBarFill;
        private Texture2D _texCrosshair;

        // Quantized alignment readout cache (0 string GC on steady frames).
        private int _lastDistCm = -999;
        private int _lastAngTenth = -999;
        private string _cachedAlignStr = "Target: --";
        private Vector2 _portScroll;
        private Vector2 _fuelScroll;

        // Preallocated per-port distance string cache (no GC inside port list loop).
        private readonly int[] _portDistCmCache = new int[32];
        private readonly string[] _portDistStrCache = new string[32];

        private void Awake()
        {
            _instance = this;
            GameEvents.onGameSceneLoadRequested.Add(OnSceneChanging);
            GameEvents.onVesselChange.Add(OnVesselChanged);
        }

        private void OnDestroy()
        {
            GameEvents.onGameSceneLoadRequested.Remove(OnSceneChanging);
            GameEvents.onVesselChange.Remove(OnVesselChanged);
            CloseWindow();
            _gizmo.Dispose();
            _couplerCam.Release();
            DestroyTextures();
            if (_instance == this) _instance = null;
        }

        private void OnSceneChanging(GameScenes scene)
        {
            CloseWindow();
        }

        private void OnVesselChanged(Vessel v)
        {
            if (_visible && _activeArm != null && _activeArm.vessel != v)
            {
                // Keep window usable if docked/nearby, but release pilot keyboard lock.
                _activeArm.SetPilotMode(false);
            }
        }

        public static void OpenFor(ModuleUmbilicalArm arm, ArmUiTab? preferredTab = null)
        {
            if (_instance == null || arm == null) return;
            _instance.OpenInternal(arm, preferredTab);
        }

        public static bool IsOpenFor(ModuleUmbilicalArm arm)
        {
            return _instance != null && _instance._visible && _instance._activeArm == arm;
        }

        public static void NotifyArmDestroyed(ModuleUmbilicalArm arm)
        {
            if (_instance != null && _instance._activeArm == arm)
            {
                _instance.CloseWindow();
            }
        }

        private void OpenInternal(ModuleUmbilicalArm arm, ArmUiTab? preferredTab)
        {
            if (_activeArm != null && _activeArm != arm)
            {
                _activeArm.SetPilotMode(false);
                _gizmo.SetActive(false);
            }

            _activeArm = arm;
            _visible = true;
            if (preferredTab.HasValue)
            {
                _tab = preferredTab.Value;
            }
            else if (arm.IsCoupled)
            {
                _tab = ArmUiTab.Fuel;
            }

            for (int i = 0; i < _portDistCmCache.Length; i++) _portDistCmCache[i] = -999;
            SyncToolsToTab();
        }

        private void CloseWindow()
        {
            if (_activeArm != null)
            {
                _activeArm.SetPilotMode(false);
                if (_activeArm.Mode == ArmMode.ManualGizmo) _activeArm.SetGizmoMode(false);
            }
            _visible = false;
            _activeArm = null;
            _gizmo.SetActive(false);
            _couplerCam.Release();
            _camRequested = false;
            SetUiClickLock(false);
        }

        private void SyncToolsToTab()
        {
            if (!_visible || _activeArm == null)
            {
                _gizmo.SetActive(false);
                _couplerCam.Release();
                return;
            }

            bool wantGizmo = (_tab == ArmUiTab.Gizmo) && (!_activeArm.IsCoupled || _activeArm.CanUseOrbitalHold);
            _gizmo.SetActive(wantGizmo);
            if (wantGizmo)
            {
                _activeArm.SetGizmoMode(true);
            }
            else if (_activeArm.Mode == ArmMode.ManualGizmo)
            {
                _activeArm.SetGizmoMode(false);
            }

            if (_tab != ArmUiTab.Pilot && _activeArm.IsPilotModeActive)
            {
                _activeArm.SetPilotMode(false);
            }

            _couplerCam.SetActive(_camRequested, _activeArm.GrappleCamTransform);
        }

        private void Update()
        {
            // Zero idle overhead when panel is closed.
            if (!_visible || _activeArm == null || _activeArm.part == null)
            {
                if (_visible) CloseWindow();
                return;
            }

            // Auto-switch to Fuel tab right when connection completes.
            if (_tab == ArmUiTab.Auto && _activeArm.IsCoupled && _activeArm.Transfer.ChannelCount > 0)
            {
                _tab = ArmUiTab.Fuel;
                SyncToolsToTab();
            }

            // Update 3D Flight Gizmo when on Gizmo tab.
            if (_gizmo.IsActive)
            {
                Vector3 ghostW = _activeArm.GetGhostWorldPos();
                Quaternion ghostR = _activeArm.GetGhostWorldRot();
                _gizmo.SyncPose(
                    ghostW,
                    ghostR,
                    _activeArm.CouplerTip.position,
                    _activeArm.CurrentReachStatus,
                    _activeArm.ArmRoot,
                    _activeArm.vessel,
                    _activeArm.IsGhostSightlineOnPort());

                bool overUi = IsMouseOverWindow();
                if (_gizmo.UpdateInput(overUi, out Vector3 newPos, out Quaternion newRot))
                {
                    _activeArm.SetGhostTargetWorld(newPos, newRot);
                }
            }

            // Render throttled 20 Hz coupler PiP camera only when requested.
            if (_couplerCam.IsActive)
            {
                _couplerCam.TickRender();
            }

            SetUiClickLock(IsMouseOverWindow());
        }

        private bool IsMouseOverWindow()
        {
            if (!_visible) return false;
            Vector2 guiMouse = new Vector2(Input.mousePosition.x, Screen.height - Input.mousePosition.y);
            return _windowRect.Contains(guiMouse);
        }

        private void SetUiClickLock(bool locked)
        {
            if (_uiLockActive == locked) return;
            _uiLockActive = locked;
            if (locked)
            {
                InputLockManager.SetControlLock(ControlTypes.CAMERACONTROLS | ControlTypes.UI_DRAGGING, UiLockId);
            }
            else
            {
                InputLockManager.RemoveControlLock(UiLockId);
            }
        }

        private void OnGUI()
        {
            if (!_visible || _activeArm == null) return;
            EnsureStyles();

            // Draw crisp 3D gizmo screen-space axis badges & live drag delta behind window.
            if (_gizmo.IsActive)
            {
                _gizmo.DrawScreenOverlay();
            }

            _windowRect.x = Mathf.Clamp(_windowRect.x, 4f, Mathf.Max(4f, Screen.width - _windowRect.width - 4f));
            _windowRect.y = Mathf.Clamp(_windowRect.y, 4f, Mathf.Max(4f, Screen.height - _windowRect.height - 4f));

            _windowRect = GUILayout.Window(WindowId, _windowRect, DrawWindow, GUIContent.none, _winStyle);
        }

        private void DrawWindow(int id)
        {
            // Top Header Bar
            GUILayout.BeginHorizontal();
            GUILayout.Label(_activeArm.armDisplayName, _headerStyle);
            GUILayout.FlexibleSpace();
            GUILayout.Label(_activeArm.statusDisplay, _badgeStyle, GUILayout.Width(82f));
            if (GUILayout.Button("X", _btnStyle, GUILayout.Width(24f), GUILayout.Height(20f)))
            {
                CloseWindow();
                GUILayout.EndHorizontal();
                return;
            }
            GUILayout.EndHorizontal();

            GUILayout.Space(4f);

            // Quick Actions Row
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Deploy", _btnStyle, GUILayout.Height(22f))) _activeArm.CommandDeploy();
            if (GUILayout.Button("Stow", _btnStyle, GUILayout.Height(22f))) _activeArm.CommandStow();

            string elbowLbl = _activeArm.preferElbowUp ? "Elbow: Up" : "Elbow: Down";
            if (GUILayout.Button(elbowLbl, _btnStyle, GUILayout.Height(22f)))
            {
                _activeArm.preferElbowUp = !_activeArm.preferElbowUp;
            }

            if (GUILayout.Button(_camRequested ? "Cam: ON" : "Cam: OFF", _camRequested ? _btnAccentStyle : _btnStyle, GUILayout.Height(22f)))
            {
                _camRequested = !_camRequested;
                _couplerCam.SetActive(_camRequested, _activeArm.GrappleCamTransform);
            }
            GUILayout.EndHorizontal();

            GUILayout.Space(4f);

            // Navigation Tabs
            GUILayout.BeginHorizontal();
            DrawTabButton("Auto", ArmUiTab.Auto);
            DrawTabButton("Gizmo", ArmUiTab.Gizmo);
            DrawTabButton("Pilot", ArmUiTab.Pilot);
            DrawTabButton(_activeArm.IsCoupled ? "Fuel *" : "Fuel", ArmUiTab.Fuel);
            GUILayout.EndHorizontal();

            GUILayout.Space(6f);

            // Optional Coupler Cam PiP Viewport
            if (_camRequested && _couplerCam.Texture != null)
            {
                DrawCouplerCamViewport();
                GUILayout.Space(6f);
            }

            // Low power notice
            if (_activeArm.IsLowPower)
            {
                GUILayout.Label("Low ElectricCharge — actuation/pumping paused", _btnDangerStyle);
                GUILayout.Space(4f);
            }

            switch (_tab)
            {
                case ArmUiTab.Auto: DrawAutoTab(); break;
                case ArmUiTab.Gizmo: DrawGizmoTab(); break;
                case ArmUiTab.Pilot: DrawPilotTab(); break;
                case ArmUiTab.Fuel: DrawFuelTab(); break;
            }

            GUI.DragWindow(new Rect(0f, 0f, _windowRect.width - 28f, 24f));
        }

        private void DrawTabButton(string label, ArmUiTab targetTab)
        {
            bool active = _tab == targetTab;
            if (GUILayout.Button(label, active ? _tabActiveStyle : _tabStyle, GUILayout.Height(23f)))
            {
                if (_tab != targetTab)
                {
                    _tab = targetTab;
                    SyncToolsToTab();
                }
            }
        }

        private void DrawCouplerCamViewport()
        {
            GUILayout.BeginHorizontal();
            GUILayout.FlexibleSpace();
            Rect camRect = GUILayoutUtility.GetRect(184f, 184f, GUILayout.Width(184f), GUILayout.Height(184f));
            GUI.DrawTexture(camRect, _couplerCam.Texture, ScaleMode.StretchToFill, false);

            // Crisp minimalist alignment crosshair.
            float cx = camRect.x + camRect.width * 0.5f;
            float cy = camRect.y + camRect.height * 0.5f;
            GUI.DrawTexture(new Rect(cx - 22f, cy - 0.5f, 14f, 1f), _texCrosshair);
            GUI.DrawTexture(new Rect(cx + 8f, cy - 0.5f, 14f, 1f), _texCrosshair);
            GUI.DrawTexture(new Rect(cx - 0.5f, cy - 22f, 1f, 14f), _texCrosshair);
            GUI.DrawTexture(new Rect(cx - 0.5f, cy + 8f, 1f, 14f), _texCrosshair);
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            // Alignment telemetry against target port (quantized cache, zero GC).
            ModuleUmbilicalPort refPort = _activeArm.ConnectedPort ?? _activeArm.TargetPort;
            if (refPort != null && refPort.vessel != null)
            {
                float dist = Vector3.Distance(_activeArm.CouplerTip.position, refPort.MateTransform.position);
                float ang = Vector3.Angle(_activeArm.CouplerTip.up, -refPort.MateTransform.up);
                int dCm = Mathf.RoundToInt(dist * 100f);
                int aTenth = Mathf.RoundToInt(ang * 10f);
                if (dCm != _lastDistCm || aTenth != _lastAngTenth)
                {
                    _lastDistCm = dCm;
                    _lastAngTenth = aTenth;
                    _cachedAlignStr = "Range: " + (dCm * 0.01f).ToString("F2") + " m   Align: " + (aTenth * 0.1f).ToString("F1") + " deg";
                }
                GUILayout.Label(_cachedAlignStr, _mutedLabelStyle);
            }
        }

        private void DrawAutoTab()
        {
            if (_activeArm.IsCoupled)
            {
                GUILayout.Label("Coupled to: " + _activeArm.ConnectedPort.GetDisplayLabel(), _labelStyle);
                GUILayout.Space(4f);
                GUILayout.BeginHorizontal();
                if (GUILayout.Button("Open Fuel Panel", _btnAccentStyle, GUILayout.Height(26f)))
                {
                    _tab = ArmUiTab.Fuel;
                    SyncToolsToTab();
                }
                if (GUILayout.Button("Disconnect", _btnDangerStyle, GUILayout.Height(26f)))
                {
                    _activeArm.CommandDisconnect(false);
                }
                GUILayout.EndHorizontal();
                if (GUILayout.Button("Disconnect & Stow", _btnStyle, GUILayout.Height(24f)))
                {
                    _activeArm.CommandDisconnect(true);
                }
                return;
            }

            if (GUILayout.Button("Auto-Connect Nearest UPR-1 Port", _btnAccentStyle, GUILayout.Height(28f)))
            {
                ModuleUmbilicalPort best = _activeArm.FindNearestFreePortInReach();
                if (best != null)
                {
                    _activeArm.CommandApproachAndConnect(best, true);
                }
                else
                {
                    ScreenMessages.PostScreenMessage("No UPR-1 receptacle within " + _activeArm.MaxWorldReachMeters.ToString("F1") + " m reach.", 3f, ScreenMessageStyle.UPPER_CENTER);
                }
            }

            GUILayout.Space(6f);
            GUILayout.Label("Nearby UPR-1 Receptacles", _mutedLabelStyle);

            UmbilicalPortRegistry.PruneNulls();
            int count = UmbilicalPortRegistry.Count;
            int shown = 0;
            float scanMaxDist = Mathf.Max(30f, _activeArm.MaxWorldReachMeters * 3.5f);

            _portScroll = GUILayout.BeginScrollView(_portScroll, GUILayout.Height(180f));
            for (int i = 0; i < count; i++)
            {
                ModuleUmbilicalPort p = UmbilicalPortRegistry.GetAt(i);
                if (p == null || p.vessel == null || p.vessel == _activeArm.vessel) continue;

                float dist = _activeArm.ComputeShoulderDistanceToPort(p);
                if (dist > scanMaxDist) continue;

                bool inReach = _activeArm.IsPortInReach(p);
                bool busy = p.IsConnected && p.ConnectedArm != _activeArm;

                string distStr = GetCachedPortDistString(shown, dist, inReach);
                shown++;

                GUILayout.BeginHorizontal();
                GUILayout.Label(p.GetDisplayLabel(), _labelStyle, GUILayout.Width(122f));
                GUILayout.Label(distStr, _mutedLabelStyle, GUILayout.Width(72f));

                GUI.enabled = inReach && !busy;
                if (GUILayout.Button("Align", _btnStyle, GUILayout.Width(48f), GUILayout.Height(21f)))
                {
                    _activeArm.CommandApproachAndConnect(p, false);
                }
                if (GUILayout.Button("Mate", _btnAccentStyle, GUILayout.Width(48f), GUILayout.Height(21f)))
                {
                    _activeArm.CommandApproachAndConnect(p, true);
                }
                GUI.enabled = true;
                GUILayout.EndHorizontal();
            }

            if (shown == 0)
            {
                GUILayout.Label("No UPR-1 receptacles detected within 30 m.", _mutedLabelStyle);
            }
            GUILayout.EndScrollView();

            if (_activeArm.TargetPort != null && _activeArm.Mode == ArmMode.IdleReady)
            {
                GUILayout.Space(4f);
                if (GUILayout.Button("Engage Final Mate", _btnAccentStyle, GUILayout.Height(24f)))
                {
                    _activeArm.CommandBeginFinalConnect();
                }
            }
        }

        private string GetCachedPortDistString(int slot, float distMeters, bool inReach)
        {
            int key = Mathf.RoundToInt(distMeters * 10f) * 2 + (inReach ? 1 : 0);
            if (slot < _portDistCmCache.Length)
            {
                if (_portDistCmCache[slot] != key)
                {
                    _portDistCmCache[slot] = key;
                    _portDistStrCache[slot] = (distMeters).ToString("F1") + (inReach ? " m [OK]" : " m [FAR]");
                }
                return _portDistStrCache[slot];
            }
            return distMeters.ToString("F1") + " m";
        }

        private void DrawGizmoTab()
        {
            GUILayout.Label("Drag 3D arrows, plane squares, or rings (2=Move, 3=Rotate, 4=Both).", _mutedLabelStyle);
            GUILayout.Space(4f);

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Move [2]", _gizmo.ToolMode == GizmoToolMode.Move ? _btnAccentStyle : _btnStyle))
                _gizmo.ToolMode = GizmoToolMode.Move;
            if (GUILayout.Button("Rotate [3]", _gizmo.ToolMode == GizmoToolMode.Rotate ? _btnAccentStyle : _btnStyle))
                _gizmo.ToolMode = GizmoToolMode.Rotate;
            if (GUILayout.Button("Both [4]", _gizmo.ToolMode == GizmoToolMode.Combined ? _btnAccentStyle : _btnStyle))
                _gizmo.ToolMode = GizmoToolMode.Combined;
            GUILayout.EndHorizontal();

            GUILayout.Space(4f);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Frame:", _mutedLabelStyle, GUILayout.Width(48f));
            if (GUILayout.Button("Coupler", _gizmo.Frame == ControlFrame.Tool ? _btnAccentStyle : _btnStyle))
                _gizmo.Frame = ControlFrame.Tool;
            if (GUILayout.Button("Base", _gizmo.Frame == ControlFrame.Base ? _btnAccentStyle : _btnStyle))
                _gizmo.Frame = ControlFrame.Base;
            if (GUILayout.Button("Horizon", _gizmo.Frame == ControlFrame.Horizon ? _btnAccentStyle : _btnStyle))
                _gizmo.Frame = ControlFrame.Horizon;
            GUILayout.EndHorizontal();

            GUILayout.Space(5f);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button(_activeArm.GizmoLiveFollow ? "Mode: Live Follow" : "Mode: Plan & Execute", _btnStyle, GUILayout.Height(24f)))
            {
                _activeArm.GizmoLiveFollow = !_activeArm.GizmoLiveFollow;
            }
            if (GUILayout.Button("Align Port", _btnStyle, GUILayout.Width(74f), GUILayout.Height(24f)))
            {
                if (!_activeArm.AlignGhostToNearestPort())
                {
                    ScreenMessages.PostScreenMessage("No UPR-1 receptacle in reach to align.", 2.5f, ScreenMessageStyle.UPPER_CENTER);
                }
            }
            if (GUILayout.Button("Snap", _btnStyle, GUILayout.Width(48f), GUILayout.Height(24f)))
            {
                _activeArm.SyncGhostToCurrentTip();
            }
            GUILayout.EndHorizontal();

            if (!_activeArm.GizmoLiveFollow)
            {
                GUILayout.Space(4f);
                if (GUILayout.Button("Execute Planned Move", _btnAccentStyle, GUILayout.Height(26f)))
                {
                    _activeArm.CommandExecuteGhost();
                }
            }

            GUILayout.Space(6f);
            string reachTxt;
            switch (_activeArm.CurrentReachStatus)
            {
                case ReachStatus.Reachable: reachTxt = "Reach: Clear & Reachable"; break;
                case ReachStatus.NearLimit: reachTxt = "Reach: Near Joint/Extension Limit"; break;
                default: reachTxt = "Reach: Out of Envelope (Clamped)"; break;
            }
            GUILayout.Label(reachTxt, _labelStyle);
        }

        private void DrawPilotTab()
        {
            bool active = _activeArm.IsPilotModeActive;
            if (GUILayout.Button(active ? "Keyboard Pilot: ACTIVE (Click to Release)" : "Enable Keyboard Pilot Mode",
                active ? _btnAccentStyle : _btnStyle, GUILayout.Height(28f)))
            {
                _activeArm.SetPilotMode(!active);
            }

            GUILayout.Space(6f);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Frame:", _mutedLabelStyle, GUILayout.Width(48f));
            if (GUILayout.Button("Camera", _activeArm.PilotFrame == ControlFrame.Camera ? _btnAccentStyle : _btnStyle))
                _activeArm.PilotFrame = ControlFrame.Camera;
            if (GUILayout.Button("Tool", _activeArm.PilotFrame == ControlFrame.Tool ? _btnAccentStyle : _btnStyle))
                _activeArm.PilotFrame = ControlFrame.Tool;
            if (GUILayout.Button("Base", _activeArm.PilotFrame == ControlFrame.Base ? _btnAccentStyle : _btnStyle))
                _activeArm.PilotFrame = ControlFrame.Base;
            GUILayout.EndHorizontal();

            GUILayout.Space(4f);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Speed:", _mutedLabelStyle, GUILayout.Width(48f));
            if (GUILayout.Button("Fine", _activeArm.PilotSpeedScale < 0.5f ? _btnAccentStyle : _btnStyle)) _activeArm.PilotSpeedScale = 0.35f;
            if (GUILayout.Button("Normal", _activeArm.PilotSpeedScale >= 0.5f && _activeArm.PilotSpeedScale <= 1.2f ? _btnAccentStyle : _btnStyle)) _activeArm.PilotSpeedScale = 1.0f;
            if (GUILayout.Button("Fast", _activeArm.PilotSpeedScale > 1.2f ? _btnAccentStyle : _btnStyle)) _activeArm.PilotSpeedScale = 1.8f;
            GUILayout.EndHorizontal();

            GUILayout.Space(8f);
            GUILayout.Label("IJKL / HN : Translate end-effector\nWASD / QE : Rotate coupler orientation\nShift / CapsLock : Precision 25% speed\nShip RCS & attitude are locked while active.", _mutedLabelStyle);
        }

        private void DrawFuelTab()
        {
            if (!_activeArm.IsCoupled)
            {
                GUILayout.Label("Couple to a UPR-1 receptacle first to transfer propellants.", _mutedLabelStyle);
                GUILayout.Space(6f);
                if (GUILayout.Button("Go to Auto-Connect", _btnAccentStyle, GUILayout.Height(25f)))
                {
                    _tab = ArmUiTab.Auto;
                    SyncToolsToTab();
                }
                return;
            }

            ResourceTransferEngine tr = _activeArm.Transfer;

            // Header & Orbital Hold toggle
            GUILayout.BeginHorizontal();
            GUILayout.Label("Target: " + _activeArm.ConnectedPort.GetDisplayLabel(), _labelStyle);
            GUILayout.FlexibleSpace();
            if (_activeArm.CanUseOrbitalHold)
            {
                string holdTxt = _activeArm.orbitalHoldEnabled ? "Orbital Hold: ON" : "Orbital Hold: OFF";
                if (GUILayout.Button(holdTxt, _activeArm.orbitalHoldEnabled ? _btnAccentStyle : _btnStyle, GUILayout.Width(112f), GUILayout.Height(20f)))
                {
                    _activeArm.orbitalHoldEnabled = !_activeArm.orbitalHoldEnabled;
                }
            }
            GUILayout.EndHorizontal();

            GUILayout.Space(4f);

            // 1-Click Macros
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Fill Target", _btnAccentStyle, GUILayout.Height(24f))) tr.SetAllFillTarget();
            if (GUILayout.Button("Drain", _btnStyle, GUILayout.Height(24f))) tr.SetAllDrainTarget();
            if (GUILayout.Button("Balance", _btnStyle, GUILayout.Height(24f))) tr.SetAllBalance();
            if (GUILayout.Button("Stop", _btnDangerStyle, GUILayout.Height(24f))) tr.StopAll();
            GUILayout.EndHorizontal();

            // Flow Speed selector
            GUILayout.Space(4f);
            GUILayout.BeginHorizontal();
            GUILayout.Label("Pump Rate:", _mutedLabelStyle, GUILayout.Width(68f));
            DrawSpeedBtn("0.5x", 0.5f);
            DrawSpeedBtn("1x", 1.0f);
            DrawSpeedBtn("2x", 2.0f);
            DrawSpeedBtn("4x", 4.0f);
            GUILayout.EndHorizontal();

            GUILayout.Space(5f);

            // Per-resource transfer channels
            int chCount = tr.ChannelCount;
            if (chCount == 0)
            {
                GUILayout.Label("No shared transferable resources found between vessels.", _mutedLabelStyle);
            }
            else
            {
                _fuelScroll = GUILayout.BeginScrollView(_fuelScroll, GUILayout.Height(155f));
                for (int i = 0; i < chCount; i++)
                {
                    ResourceTransferEngine.Channel ch = tr.GetChannel(i);

                    GUILayout.BeginHorizontal();
                    GUILayout.Label(ch.ShortName, _labelStyle, GUILayout.Width(86f));
                    GUILayout.Label(ch.CachedArmPctStr, _mutedLabelStyle, GUILayout.Width(36f));

                    bool pull = ch.Direction == TransferDirection.PullToArm;
                    bool stop = ch.Direction == TransferDirection.Stopped && !ch.BalanceMode;
                    bool push = ch.Direction == TransferDirection.PushToTarget;

                    if (GUILayout.Button("<<", pull ? _btnAccentStyle : _btnStyle, GUILayout.Width(34f), GUILayout.Height(20f)))
                        tr.SetChannelDirection(i, TransferDirection.PullToArm);
                    if (GUILayout.Button("||", stop ? _btnAccentStyle : _btnStyle, GUILayout.Width(28f), GUILayout.Height(20f)))
                        tr.SetChannelDirection(i, TransferDirection.Stopped);
                    if (GUILayout.Button(">>", push ? _btnAccentStyle : _btnStyle, GUILayout.Width(34f), GUILayout.Height(20f)))
                        tr.SetChannelDirection(i, TransferDirection.PushToTarget);

                    GUILayout.Label(ch.CachedTgtPctStr, _labelStyle, GUILayout.Width(38f));
                    GUILayout.EndHorizontal();

                    // Slim target fill progress bar
                    Rect barRect = GUILayoutUtility.GetRect(10f, 4f);
                    GUI.DrawTexture(barRect, _texPanel);
                    float ratio = ch.TargetMax > 1e-6 ? Mathf.Clamp01((float)(ch.TargetAmount / ch.TargetMax)) : 0f;
                    GUI.DrawTexture(new Rect(barRect.x, barRect.y, barRect.width * ratio, barRect.height), _texBarFill);
                    GUILayout.Space(4f);
                }
                GUILayout.EndScrollView();
            }

            GUILayout.Space(5f);
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Disconnect", _btnDangerStyle, GUILayout.Height(24f)))
                _activeArm.CommandDisconnect(false);
            if (GUILayout.Button("Disconnect & Stow", _btnStyle, GUILayout.Height(24f)))
                _activeArm.CommandDisconnect(true);
            GUILayout.EndHorizontal();
        }

        private void DrawSpeedBtn(string lbl, float mult)
        {
            bool sel = Mathf.Abs(_activeArm.flowSpeedMult - mult) < 0.05f;
            if (GUILayout.Button(lbl, sel ? _btnAccentStyle : _btnStyle, GUILayout.Height(20f)))
            {
                _activeArm.flowSpeedMult = mult;
            }
        }

        // ==================== CACHED MINIMALIST MATTE STYLES ====================

        private void EnsureStyles()
        {
            if (_stylesReady) return;
            _stylesReady = true;

            // Borderless Stepped Matte Tactical Aerospace palette (aligned with VectorHUD)
            _texBg = MakeSolidTex(new Color(0.055f, 0.071f, 0.094f, 0.97f));      // #0E1218
            _texPanel = MakeSolidTex(new Color(0.075f, 0.094f, 0.133f, 1.00f));   // #131822 (Surface1)
            _texAccent = MakeSolidTex(new Color(0.088f, 0.215f, 0.295f, 1.00f));  // Accent matte fill
            _texDanger = MakeSolidTex(new Color(0.320f, 0.095f, 0.105f, 1.00f));  // Danger matte fill
            _texBarFill = MakeSolidTex(new Color(0.220f, 0.741f, 0.973f, 0.95f)); // #38BDF8
            _texCrosshair = MakeSolidTex(new Color(0.88f, 0.94f, 1.0f, 0.85f));

            _winStyle = new GUIStyle(GUI.skin.window)
            {
                padding = new RectOffset(10, 10, 8, 10),
                border = new RectOffset(0, 0, 0, 0)
            };
            _winStyle.normal.background = _texBg;
            _winStyle.onNormal.background = _texBg;

            _headerStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 12,
                fontStyle = FontStyle.Bold,
                alignment = TextAnchor.MiddleLeft
            };
            _headerStyle.normal.textColor = new Color(0.957f, 0.969f, 0.980f, 1f);

            _labelStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 11,
                alignment = TextAnchor.MiddleLeft
            };
            _labelStyle.normal.textColor = new Color(0.88f, 0.90f, 0.92f, 1f);

            _mutedLabelStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 10,
                wordWrap = true,
                alignment = TextAnchor.MiddleLeft
            };
            _mutedLabelStyle.normal.textColor = new Color(0.55f, 0.61f, 0.69f, 1f);

            _badgeStyle = new GUIStyle(GUI.skin.box)
            {
                fontSize = 10,
                fontStyle = FontStyle.Bold,
                alignment = TextAnchor.MiddleCenter,
                padding = new RectOffset(4, 4, 2, 2),
                border = new RectOffset(0, 0, 0, 0)
            };
            _badgeStyle.normal.background = _texPanel;
            _badgeStyle.normal.textColor = new Color(0.84f, 0.90f, 0.96f, 1f);

            _btnStyle = new GUIStyle(GUI.skin.button)
            {
                fontSize = 11,
                alignment = TextAnchor.MiddleCenter,
                padding = new RectOffset(6, 6, 2, 2),
                border = new RectOffset(0, 0, 0, 0)
            };
            _btnStyle.normal.background = _texPanel;
            _btnStyle.hover.background = _texAccent;
            _btnStyle.active.background = _texAccent;
            _btnStyle.normal.textColor = new Color(0.84f, 0.88f, 0.94f, 1f);
            _btnStyle.hover.textColor = Color.white;

            _btnAccentStyle = new GUIStyle(_btnStyle);
            _btnAccentStyle.normal.background = _texAccent;
            _btnAccentStyle.normal.textColor = new Color(0.220f, 0.741f, 0.973f, 1f);

            _btnDangerStyle = new GUIStyle(_btnStyle);
            _btnDangerStyle.normal.background = _texDanger;
            _btnDangerStyle.normal.textColor = new Color(0.937f, 0.267f, 0.267f, 1f);

            _tabStyle = new GUIStyle(_btnStyle) { fontSize = 11 };
            _tabActiveStyle = new GUIStyle(_btnAccentStyle) { fontSize = 11, fontStyle = FontStyle.Bold };

            _barBgStyle = new GUIStyle(GUI.skin.box) { border = new RectOffset(0, 0, 0, 0) };
            _barBgStyle.normal.background = _texPanel;
        }

        private static Texture2D MakeSolidTex(Color c)
        {
            Texture2D tex = new Texture2D(1, 1, TextureFormat.ARGB32, false) { hideFlags = HideFlags.HideAndDontSave };
            tex.SetPixel(0, 0, c);
            tex.Apply();
            return tex;
        }

        private void DestroyTextures()
        {
            DestroyTex(ref _texBg);
            DestroyTex(ref _texPanel);
            DestroyTex(ref _texAccent);
            DestroyTex(ref _texDanger);
            DestroyTex(ref _texBarFill);
            DestroyTex(ref _texCrosshair);
        }

        private static void DestroyTex(ref Texture2D tex)
        {
            if (tex != null)
            {
                Destroy(tex);
                tex = null;
            }
        }
    }
}
