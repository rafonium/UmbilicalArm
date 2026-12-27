using System;
using UnityEngine;

namespace UmbilicalArm
{
    public enum GizmoToolMode : byte
    {
        Move = 0,
        Rotate = 1,
        Combined = 2
    }

    public enum ControlFrame : byte
    {
        Camera = 0,
        Tool = 1,    // Coupler-relative (DEFAULT for 3D Gizmo)
        Base = 2,    // Arm mounting base / vessel frame
        Horizon = 3  // Local gravity vertical / horizon plane
    }

    /// <summary>
    /// Solid 3D shaded GL Flight Gizmo + Ghost Coupler & Alignment Sightline.
    /// Defaults to Coupler-relative axes (Red=Lateral, Green=Up/CamSide, Cyan=Nozzle Forward)
    /// with solid 3D shaded cones/shafts, planar drag squares, front/back hemisphere rotation ribbons,
    /// active drag guide rails, and quantized zero-GC screen-space tip badges & delta readout.
    /// Zero dynamic GameObjects, zero physics colliders, 0.00 ms when inactive.
    /// </summary>
    public sealed class ArmGizmoRenderer
    {
        private const string DragLockId = "UmbilicalArm_GizmoDrag";
        private const int RingSegments = 48;
        private const int ConeSides = 12;
        private const int ShaftSides = 6;
        private const float PickAxisThresholdPx = 16f;
        private const float PickRingThresholdPx = 14f;

        // Handle IDs:
        //  -1 = none
        //   0..2 = Move Axis (0=Red Lateral, 1=Green Up, 2=Blue/Cyan Forward)
        //   3..5 = Rotate Ring around axis 0..2
        //   6..8 = Planar Move Square (6=plane perp to axis0, 7=perp to axis1, 8=perp to axis2)
        private static readonly float[] RingCos = new float[RingSegments + 1];
        private static readonly float[] RingSin = new float[RingSegments + 1];
        private static readonly float[] ConeCos = new float[ConeSides + 1];
        private static readonly float[] ConeSin = new float[ConeSides + 1];
        private static readonly float[] ShaftCos = new float[ShaftSides + 1];
        private static readonly float[] ShaftSin = new float[ShaftSides + 1];

        // Static cached axis badge strings per frame (zero runtime allocation).
        private static readonly string[] LabelsCoupler = { "L/R", "UP", "IN/OUT" };
        private static readonly string[] LabelsBase = { "X", "UP", "FWD" };
        private static readonly string[] LabelsHorizon = { "L/R", "ALT", "FWD" };
        private static readonly string[] LabelsRotCoupler = { "PITCH", "YAW", "ROLL" };
        private static readonly string[] LabelsRotGeneric = { "RX", "RY", "RZ" };

        static ArmGizmoRenderer()
        {
            for (int i = 0; i <= RingSegments; i++)
            {
                float a = (2f * Mathf.PI * i) / RingSegments;
                RingCos[i] = Mathf.Cos(a);
                RingSin[i] = Mathf.Sin(a);
            }
            for (int i = 0; i <= ConeSides; i++)
            {
                float a = (2f * Mathf.PI * i) / ConeSides;
                ConeCos[i] = Mathf.Cos(a);
                ConeSin[i] = Mathf.Sin(a);
            }
            for (int i = 0; i <= ShaftSides; i++)
            {
                float a = (2f * Mathf.PI * i) / ShaftSides;
                ShaftCos[i] = Mathf.Cos(a);
                ShaftSin[i] = Mathf.Sin(a);
            }
        }

        private sealed class CameraHook : MonoBehaviour
        {
            public ArmGizmoRenderer Owner;
            private void OnPostRender()
            {
                if (Owner != null) Owner.RenderGL();
            }
        }

        private static Material _glMat;

        private CameraHook _hook;
        private Camera _cam;
        private bool _active;

        private Vector3 _ghostWorldPos;
        private Quaternion _ghostWorldRot = Quaternion.identity;
        private Vector3 _actualTipWorldPos;
        private ReachStatus _reachStatus = ReachStatus.Reachable;
        private GizmoToolMode _toolMode = GizmoToolMode.Move;
        private ControlFrame _frame = ControlFrame.Tool; // Coupler-relative by default!
        private Transform _baseFrameTransform;
        private Vessel _vessel;
        private bool _sightlineOnTarget;

        private int _hoveredHandle = -1;
        private int _draggingHandle = -1;
        private bool _hasDragLock;

        // Drag state.
        private Vector3 _dragOriginPos;
        private Vector3 _dragAxisWorld;
        private Vector3 _dragPlaneStartHit;
        private float _dragStartT;
        private Vector3 _dragRingStartDir;
        private Vector3 _dragPrevRingDir;
        private float _dragAccumAngleDeg;
        private float _dragAccumDist;
        private Vector2 _dragPrevMouse;
        private bool _dragRingUseScreenFallback;

        // Preallocated per-frame basis & draw-order scratch (zero GC).
        private readonly Vector3[] _axes = new Vector3[3];
        private readonly float[] _axisLengths = new float[3];
        private readonly float[] _axisAlphas = new float[3];
        private readonly int[] _axisOrder = { 0, 1, 2 };

        // Cached GUI styles & quantized delta readout (zero GC).
        private GUIStyle _pillStyle;
        private Texture2D _pillBg;
        private int _lastDeltaKey = int.MinValue;
        private string _cachedDeltaStr = "";

        public bool IsActive => _active;
        public bool IsDragging => _draggingHandle >= 0;
        public Vector3 GhostWorldPos => _ghostWorldPos;
        public Quaternion GhostWorldRot => _ghostWorldRot;
        public GizmoToolMode ToolMode { get => _toolMode; set => _toolMode = value; }
        public ControlFrame Frame { get => _frame; set => _frame = value; }

        private static void EnsureMaterial()
        {
            if (_glMat != null) return;
            Shader sh = Shader.Find("Hidden/Internal-Colored");
            if (sh == null) return;
            _glMat = new Material(sh) { hideFlags = HideFlags.HideAndDontSave };
            _glMat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
            _glMat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
            _glMat.SetInt("_Cull", (int)UnityEngine.Rendering.CullMode.Off);
            _glMat.SetInt("_ZWrite", 0);
            _glMat.SetInt("_ZTest", (int)UnityEngine.Rendering.CompareFunction.Always);
        }

        public void SetActive(bool active)
        {
            if (_active == active) return;
            _active = active;

            if (active)
            {
                EnsureHook();
                if (_hook != null) _hook.enabled = true;
            }
            else
            {
                EndDrag();
                _hoveredHandle = -1;
                if (_hook != null) _hook.enabled = false;
            }
        }

        public void SyncPose(
            Vector3 worldPos,
            Quaternion worldRot,
            Vector3 actualTipWorldPos,
            ReachStatus status,
            Transform baseTransform,
            Vessel vessel,
            bool sightlineOnTarget)
        {
            _ghostWorldPos = worldPos;
            _ghostWorldRot = worldRot;
            _actualTipWorldPos = actualTipWorldPos;
            _reachStatus = status;
            _baseFrameTransform = baseTransform;
            _vessel = vessel;
            _sightlineOnTarget = sightlineOnTarget;
        }

        public void Dispose()
        {
            EndDrag();
            _active = false;
            if (_hook != null)
            {
                _hook.Owner = null;
                UnityEngine.Object.Destroy(_hook);
                _hook = null;
            }
            if (_pillBg != null)
            {
                UnityEngine.Object.Destroy(_pillBg);
                _pillBg = null;
            }
            _cam = null;
        }

        private void EnsureHook()
        {
            Camera main = FlightCamera.fetch != null ? FlightCamera.fetch.mainCamera : Camera.main;
            if (main == null) return;

            if (_cam != main || _hook == null)
            {
                if (_hook != null)
                {
                    _hook.Owner = null;
                    UnityEngine.Object.Destroy(_hook);
                }
                _cam = main;
                _hook = _cam.gameObject.AddComponent<CameraHook>();
                _hook.Owner = this;
                _hook.enabled = _active;
            }
        }

        /// <summary>
        /// Computes consistent intuitive axes across all frames:
        ///   axis[0] (Red)        = Lateral Right
        ///   axis[1] (Green)      = Up (Camera-pod side in Coupler, Mount Up in Base, Gravity Up in Horizon)
        ///   axis[2] (Cyan/Blue)  = Forward (Straight OUT of Nozzle in Coupler, Vessel Fwd in Base/Horizon)
        /// </summary>
        private void ComputeFrameAxes()
        {
            if (_frame == ControlFrame.Tool)
            {
                // CouplerTip convention: +X = Right, +Y = Nozzle Forward OUT, +Z = Camera-pod Up.
                _axes[0] = (_ghostWorldRot * Vector3.right).normalized;
                _axes[1] = (_ghostWorldRot * Vector3.forward).normalized;
                _axes[2] = (_ghostWorldRot * Vector3.up).normalized;
            }
            else if (_frame == ControlFrame.Base && _baseFrameTransform != null)
            {
                _axes[0] = _baseFrameTransform.right.normalized;
                _axes[1] = _baseFrameTransform.up.normalized;
                _axes[2] = _baseFrameTransform.forward.normalized;
            }
            else if (_frame == ControlFrame.Horizon)
            {
                Vector3 up = Vector3.up;
                if (_vessel != null && _vessel.mainBody != null)
                {
                    Vector3 radial = _ghostWorldPos - (Vector3)_vessel.mainBody.position;
                    if (radial.sqrMagnitude > 1f) up = radial.normalized;
                }
                else if (_baseFrameTransform != null)
                {
                    up = _baseFrameTransform.up.normalized;
                }

                Vector3 refFwd = _baseFrameTransform != null ? _baseFrameTransform.forward : Vector3.forward;
                Vector3 fwd = Vector3.ProjectOnPlane(refFwd, up);
                if (fwd.sqrMagnitude < 1e-4f)
                {
                    Vector3 alt = _baseFrameTransform != null ? _baseFrameTransform.right : Vector3.right;
                    fwd = Vector3.ProjectOnPlane(alt, up);
                }
                fwd.Normalize();
                Vector3 right = Vector3.Cross(up, fwd).normalized;
                _axes[0] = right;
                _axes[1] = up;
                _axes[2] = fwd;
            }
            else if (_cam != null)
            {
                _axes[0] = _cam.transform.right;
                _axes[1] = _cam.transform.up;
                _axes[2] = _cam.transform.forward;
            }
            else
            {
                _axes[0] = Vector3.right;
                _axes[1] = Vector3.up;
                _axes[2] = Vector3.forward;
            }

            float scale = GetGizmoScale();
            _axisLengths[0] = scale * 0.96f;
            _axisLengths[1] = scale * 0.96f;
            // Make the primary Nozzle Forward axis slightly longer in Coupler mode for instant recognition!
            _axisLengths[2] = (_frame == ControlFrame.Tool) ? (scale * 1.14f) : (scale * 0.96f);

            // Softly dim an axis only when nearly dead-on parallel to camera ray, and sort back-to-front.
            Vector3 toCam = _cam != null ? (_cam.transform.position - _ghostWorldPos).normalized : Vector3.back;
            float d0 = Vector3.Dot(_axes[0], toCam);
            float d1 = Vector3.Dot(_axes[1], toCam);
            float d2 = Vector3.Dot(_axes[2], toCam);

            _axisAlphas[0] = ComputeAxisFade(Mathf.Abs(d0));
            _axisAlphas[1] = ComputeAxisFade(Mathf.Abs(d1));
            _axisAlphas[2] = ComputeAxisFade(Mathf.Abs(d2));

            // Back-to-front painter sort (smaller dot with toCam = farther away -> draw first).
            _axisOrder[0] = 0; _axisOrder[1] = 1; _axisOrder[2] = 2;
            SortOrder3(_axisOrder, d0, d1, d2);
        }

        private static float ComputeAxisFade(float absDot)
        {
            if (absDot < 0.92f) return 1.0f;
            if (absDot > 0.992f) return 0.18f;
            return Mathf.Lerp(1.0f, 0.18f, (absDot - 0.92f) / 0.072f);
        }

        private static void SortOrder3(int[] idx, float v0, float v1, float v2)
        {
            float a = v0, b = v1, c = v2;
            if (a > b) { Swap(ref idx[0], ref idx[1]); Swap(ref a, ref b); }
            if (b > c) { Swap(ref idx[1], ref idx[2]); Swap(ref b, ref c); }
            if (a > b) { Swap(ref idx[0], ref idx[1]); }
        }

        private static void Swap(ref int a, ref int b) { int t = a; a = b; b = t; }
        private static void Swap(ref float a, ref float b) { float t = a; a = b; b = t; }

        private float GetGizmoScale()
        {
            if (_cam == null) return 0.72f;
            float dist = Vector3.Distance(_cam.transform.position, _ghostWorldPos);
            return Mathf.Clamp(dist * 0.145f, 0.42f, 2.05f);
        }

        public bool UpdateInput(bool pointerOverUi, out Vector3 newWorldPos, out Quaternion newWorldRot)
        {
            newWorldPos = _ghostWorldPos;
            newWorldRot = _ghostWorldRot;
            if (!_active) return false;

            EnsureHook();
            if (_cam == null) return false;

            // Familiar KSP VAB hotkeys: 2=Move, 3=Rotate, 4=Both, F=Cycle Frame.
            if (!pointerOverUi && !Input.GetMouseButton(0))
            {
                if (Input.GetKeyDown(KeyCode.Alpha2)) _toolMode = GizmoToolMode.Move;
                else if (Input.GetKeyDown(KeyCode.Alpha3)) _toolMode = GizmoToolMode.Rotate;
                else if (Input.GetKeyDown(KeyCode.Alpha4)) _toolMode = GizmoToolMode.Combined;
            }

            ComputeFrameAxes();
            float scale = GetGizmoScale();
            Vector3 mousePos = Input.mousePosition;

            if (_draggingHandle >= 0)
            {
                if (!Input.GetMouseButton(0))
                {
                    EndDrag();
                    return false;
                }

                Ray ray = _cam.ScreenPointToRay(mousePos);
                float fine = (Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift)) ? 0.25f : 1f;

                if (_draggingHandle < 3)
                {
                    // 1D Axis Translation Drag.
                    float t = ClosestParamOnAxis(_dragOriginPos, _dragAxisWorld, ray.origin, ray.direction);
                    float delta = (t - _dragStartT) * fine;
                    _dragAccumDist = delta;
                    _ghostWorldPos = _dragOriginPos + _dragAxisWorld * delta;
                    newWorldPos = _ghostWorldPos;
                    return true;
                }
                else if (_draggingHandle >= 6)
                {
                    // 2D Planar Translation Drag (drag freely across the selected plane!).
                    if (IntersectPlane(ray, _dragOriginPos, _dragAxisWorld, out Vector3 hit))
                    {
                        Vector3 diff = (hit - _dragPlaneStartHit) * fine;
                        _dragAccumDist = diff.magnitude;
                        _ghostWorldPos = _dragOriginPos + diff;
                        newWorldPos = _ghostWorldPos;
                        return true;
                    }
                    return false;
                }
                else
                {
                    // Rotation Ring Drag.
                    float deltaDeg = 0f;
                    if (_dragRingUseScreenFallback)
                    {
                        float dx = mousePos.x - _dragPrevMouse.x;
                        float dy = mousePos.y - _dragPrevMouse.y;
                        deltaDeg = (dx + dy) * 0.45f * fine;
                        _dragPrevMouse = new Vector2(mousePos.x, mousePos.y);
                    }
                    else if (IntersectPlane(ray, _dragOriginPos, _dragAxisWorld, out Vector3 hit))
                    {
                        Vector3 dir = hit - _dragOriginPos;
                        if (dir.sqrMagnitude > 1e-6f)
                        {
                            dir.Normalize();
                            deltaDeg = Vector3.SignedAngle(_dragPrevRingDir, dir, _dragAxisWorld) * fine;
                            _dragPrevRingDir = dir;
                        }
                    }

                    if (Mathf.Abs(deltaDeg) > 1e-4f)
                    {
                        _dragAccumAngleDeg += deltaDeg;
                        _ghostWorldRot = Quaternion.AngleAxis(deltaDeg, _dragAxisWorld) * _ghostWorldRot;
                        _ghostWorldRot.Normalize();
                        newWorldRot = _ghostWorldRot;
                        return true;
                    }
                    return false;
                }
            }

            if (pointerOverUi)
            {
                _hoveredHandle = -1;
                return false;
            }

            _hoveredHandle = PickHandle(mousePos, scale);

            if (_hoveredHandle >= 0 && Input.GetMouseButtonDown(0))
            {
                BeginDrag(_hoveredHandle, mousePos);
            }

            return false;
        }

        private int PickHandle(Vector3 mousePos, float scale)
        {
            Vector2 mp = new Vector2(mousePos.x, mousePos.y);
            int best = -1;
            float bestDist = PickAxisThresholdPx;

            bool showMove = _toolMode == GizmoToolMode.Move || _toolMode == GizmoToolMode.Combined;
            bool showRot = _toolMode == GizmoToolMode.Rotate || _toolMode == GizmoToolMode.Combined;
            Vector3 toCam = (_cam.transform.position - _ghostWorldPos).normalized;

            // 1. Check 1D Arrow Shafts + Cones first (highest priority).
            if (showMove)
            {
                float startR = scale * 0.22f;
                for (int i = 0; i < 3; i++)
                {
                    if (_axisAlphas[i] < 0.25f) continue;
                    Vector3 pStartW = _ghostWorldPos + _axes[i] * startR;
                    Vector3 pEndW = _ghostWorldPos + _axes[i] * _axisLengths[i];
                    Vector3 sp0 = _cam.WorldToScreenPoint(pStartW);
                    Vector3 sp1 = _cam.WorldToScreenPoint(pEndW);
                    if (sp0.z <= 0.05f || sp1.z <= 0.05f) continue;

                    float d = DistancePointToSegment2D(mp, new Vector2(sp0.x, sp0.y), new Vector2(sp1.x, sp1.y));
                    if (d < bestDist)
                    {
                        bestDist = d;
                        best = i;
                    }
                }
            }

            // 2. Check 2D Planar Drag Squares (in Move mode only so Combined stays clean).
            if (_toolMode == GizmoToolMode.Move && best < 0)
            {
                Ray ray = _cam.ScreenPointToRay(mousePos);
                float pMin = scale * 0.27f;
                float pMax = scale * 0.47f;
                float bestPlaneZ = float.MaxValue;

                for (int i = 0; i < 3; i++)
                {
                    Vector3 n = _axes[i];
                    if (Mathf.Abs(Vector3.Dot(n, toCam)) < 0.22f) continue; // Edge-on plane hidden!
                    Vector3 u = _axes[(i + 1) % 3];
                    Vector3 v = _axes[(i + 2) % 3];
                    if (IntersectPlane(ray, _ghostWorldPos, n, out Vector3 hit))
                    {
                        Vector3 rel = hit - _ghostWorldPos;
                        float cu = Vector3.Dot(rel, u);
                        float cv = Vector3.Dot(rel, v);
                        if (cu >= pMin && cu <= pMax && cv >= pMin && cv <= pMax)
                        {
                            float camDist = Vector3.Distance(_cam.transform.position, hit);
                            if (camDist < bestPlaneZ)
                            {
                                bestPlaneZ = camDist;
                                best = 6 + i;
                            }
                        }
                    }
                }
            }

            // 3. Check Front-Hemisphere Rotation Rings.
            if (showRot)
            {
                float ringRadius = (_toolMode == GizmoToolMode.Combined) ? (scale * 0.78f) : (scale * 0.86f);
                float rotBest = best < 0 ? PickRingThresholdPx : Mathf.Min(bestDist, PickRingThresholdPx * 0.75f);

                for (int i = 0; i < 3; i++)
                {
                    Vector3 u = _axes[(i + 1) % 3];
                    Vector3 v = _axes[(i + 2) % 3];

                    Vector2 prev = Vector2.zero;
                    bool hasPrev = false;
                    for (int s = 0; s <= RingSegments; s++)
                    {
                        Vector3 offset = (u * RingCos[s] + v * RingSin[s]) * ringRadius;
                        // Prefer picking front-hemisphere arc facing camera!
                        bool front = Vector3.Dot(offset, toCam) >= -0.08f * ringRadius;
                        Vector3 sp = _cam.WorldToScreenPoint(_ghostWorldPos + offset);
                        if (!front || sp.z <= 0.05f)
                        {
                            hasPrev = false;
                            continue;
                        }
                        Vector2 curr = new Vector2(sp.x, sp.y);
                        if (hasPrev)
                        {
                            float d = DistancePointToSegment2D(mp, prev, curr);
                            if (d < rotBest)
                            {
                                rotBest = d;
                                best = 3 + i;
                            }
                        }
                        prev = curr;
                        hasPrev = true;
                    }
                }
            }

            return best;
        }

        private void BeginDrag(int handle, Vector3 mousePos)
        {
            _draggingHandle = handle;
            _dragOriginPos = _ghostWorldPos;
            _dragAxisWorld = _axes[handle % 3].normalized;
            _dragPrevMouse = new Vector2(mousePos.x, mousePos.y);
            _dragAccumAngleDeg = 0f;
            _dragAccumDist = 0f;
            _lastDeltaKey = int.MinValue;

            Ray ray = _cam.ScreenPointToRay(mousePos);
            if (handle < 3)
            {
                _dragStartT = ClosestParamOnAxis(_dragOriginPos, _dragAxisWorld, ray.origin, ray.direction);
            }
            else if (handle >= 6)
            {
                if (!IntersectPlane(ray, _dragOriginPos, _dragAxisWorld, out _dragPlaneStartHit))
                {
                    _dragPlaneStartHit = _dragOriginPos;
                }
            }
            else
            {
                float viewDot = Mathf.Abs(Vector3.Dot(ray.direction, _dragAxisWorld));
                if (viewDot < 0.16f || !IntersectPlane(ray, _dragOriginPos, _dragAxisWorld, out Vector3 hit))
                {
                    _dragRingUseScreenFallback = true;
                }
                else
                {
                    _dragRingUseScreenFallback = false;
                    _dragRingStartDir = (hit - _dragOriginPos).normalized;
                    _dragPrevRingDir = _dragRingStartDir;
                }
            }

            if (!_hasDragLock)
            {
                InputLockManager.SetControlLock(ControlTypes.CAMERACONTROLS, DragLockId);
                _hasDragLock = true;
            }
        }

        private void EndDrag()
        {
            _draggingHandle = -1;
            if (_hasDragLock)
            {
                InputLockManager.RemoveControlLock(DragLockId);
                _hasDragLock = false;
            }
        }

        // ==================== SOLID 3D SHADED GL RENDERING ====================

        private void RenderGL()
        {
            if (!_active || _cam == null) return;
            EnsureMaterial();
            if (_glMat == null) return;

            ComputeFrameAxes();
            float scale = GetGizmoScale();
            Vector3 toCam = (_cam.transform.position - _ghostWorldPos).normalized;
            // Subtle key-light direction anchored slightly up-right from camera for crisp 3D cone shading.
            Vector3 lightDir = (toCam + _cam.transform.up * 0.45f + _cam.transform.right * 0.30f).normalized;

            bool showMove = _toolMode == GizmoToolMode.Move || _toolMode == GizmoToolMode.Combined;
            bool showRot = _toolMode == GizmoToolMode.Rotate || _toolMode == GizmoToolMode.Combined;

            GL.PushMatrix();
            _glMat.SetPass(0);
            GL.LoadProjectionMatrix(_cam.projectionMatrix);
            GL.modelview = _cam.worldToCameraMatrix;

            // ---------- PASS 1: LINES (Ghost coupler, laser sightline, negative stubs, guide rail, back arcs) ----------
            GL.Begin(GL.LINES);

            Color ghostColor;
            switch (_reachStatus)
            {
                case ReachStatus.Reachable: ghostColor = new Color(0.86f, 0.96f, 1.0f, 0.88f); break;
                case ReachStatus.NearLimit: ghostColor = new Color(1.0f, 0.78f, 0.28f, 0.92f); break;
                default: ghostColor = new Color(1.0f, 0.30f, 0.28f, 0.95f); break;
            }

            Vector3 tipRight = _ghostWorldRot * Vector3.right;
            Vector3 tipNozzleFwd = _ghostWorldRot * Vector3.up;    // CouplerTip +Y points straight OUT of nozzle!
            Vector3 tipCamUp = _ghostWorldRot * Vector3.forward;   // CouplerTip +Z points to camera pod!

            // 1a. Crisp Ghost Coupler Ring (0.19m radius) + 4 jaw brackets + camera-top notch.
            DrawCircleLines(_ghostWorldPos, tipRight, tipCamUp, 0.19f, ghostColor);
            GL.Color(ghostColor);
            for (int j = 0; j < 4; j++)
            {
                Vector3 dir = (j == 0) ? tipCamUp : (j == 1 ? tipRight : (j == 2 ? -tipCamUp : -tipRight));
                Vector3 p0 = _ghostWorldPos + dir * 0.165f;
                Vector3 p1 = p0 + tipNozzleFwd * 0.055f;
                GL.Vertex(p0); GL.Vertex(p1);
            }
            // Camera-pod top marker tick.
            GL.Vertex(_ghostWorldPos + tipCamUp * 0.19f);
            GL.Vertex(_ghostWorldPos + tipCamUp * 0.27f);

            // 1b. Coupler Alignment Laser Sightline projecting straight out of nozzle (+Y)!
            Color sightCol = _sightlineOnTarget
                ? new Color(0.35f, 1.0f, 0.55f, 0.92f)
                : new Color(ghostColor.r, ghostColor.g, ghostColor.b, 0.50f);
            GL.Color(sightCol);
            const int sightDashes = 10;
            float sightLen = 0.72f;
            for (int d = 0; d < sightDashes; d += 2)
            {
                float t0 = (float)d / sightDashes;
                float t1 = (float)(d + 1) / sightDashes;
                GL.Vertex(_ghostWorldPos + tipNozzleFwd * (0.06f + sightLen * t0));
                GL.Vertex(_ghostWorldPos + tipNozzleFwd * (0.06f + sightLen * t1));
            }

            // 1c. Dashed tether from actual coupler tip to ghost target when offset.
            if ((_ghostWorldPos - _actualTipWorldPos).sqrMagnitude > 0.0025f)
            {
                GL.Color(new Color(ghostColor.r, ghostColor.g, ghostColor.b, 0.45f));
                for (int d = 0; d < 8; d += 2)
                {
                    GL.Vertex(Vector3.Lerp(_actualTipWorldPos, _ghostWorldPos, d / 8f));
                    GL.Vertex(Vector3.Lerp(_actualTipWorldPos, _ghostWorldPos, (d + 1) / 8f));
                }
            }

            // 1d. Subtle negative-direction stub lines on Move axes so bidirectional line is obvious.
            if (showMove)
            {
                float startNeg = scale * 0.20f;
                float endNeg = scale * 0.42f;
                for (int i = 0; i < 3; i++)
                {
                    float alpha = _axisAlphas[i] * 0.36f;
                    if (alpha < 0.08f) continue;
                    Color c = GetAxisColor(i, false, alpha);
                    GL.Color(c);
                    GL.Vertex(_ghostWorldPos - _axes[i] * startNeg);
                    GL.Vertex(_ghostWorldPos - _axes[i] * endNeg);
                }
            }

            // 1e. Active Drag Infinite Guide Rail (for surgical alignment feedback).
            if (_draggingHandle >= 0 && _draggingHandle < 3)
            {
                Color railCol = GetAxisColor(_draggingHandle, true, 0.45f);
                GL.Color(railCol);
                GL.Vertex(_dragOriginPos - _dragAxisWorld * (scale * 4.5f));
                GL.Vertex(_dragOriginPos + _dragAxisWorld * (scale * 4.5f));
            }

            // 1f. Faint Back-Hemisphere Rotation Ring arcs (so front rings pop unmistakably in 3D!).
            if (showRot)
            {
                float ringRadius = (_toolMode == GizmoToolMode.Combined) ? (scale * 0.78f) : (scale * 0.86f);
                for (int i = 0; i < 3; i++)
                {
                    int h = 3 + i;
                    bool lit = (_draggingHandle == h) || (_draggingHandle < 0 && _hoveredHandle == h);
                    Color backCol = GetAxisColor(i, lit, lit ? 0.30f : 0.16f);
                    GL.Color(backCol);
                    Vector3 u = _axes[(i + 1) % 3];
                    Vector3 v = _axes[(i + 2) % 3];
                    for (int s = 0; s < RingSegments; s++)
                    {
                        Vector3 o0 = (u * RingCos[s] + v * RingSin[s]) * ringRadius;
                        Vector3 o1 = (u * RingCos[s + 1] + v * RingSin[s + 1]) * ringRadius;
                        if (Vector3.Dot(o0 + o1, toCam) < 0f)
                        {
                            GL.Vertex(_ghostWorldPos + o0);
                            GL.Vertex(_ghostWorldPos + o1);
                        }
                    }
                }
            }

            GL.End();

            // ---------- PASS 2: SOLID SHADED TRIANGLES (3D Arrows, Cones, Planar Squares, Front Ribbons, Pie Wedge) ----------
            GL.Begin(GL.TRIANGLES);

            // 2a. Translucent Planar Drag Squares (in Move mode).
            if (_toolMode == GizmoToolMode.Move)
            {
                float pMin = scale * 0.27f;
                float pMax = scale * 0.47f;
                for (int i = 0; i < 3; i++)
                {
                    Vector3 n = _axes[i];
                    if (Mathf.Abs(Vector3.Dot(n, toCam)) < 0.22f) continue;
                    int h = 6 + i;
                    bool lit = (_draggingHandle == h) || (_draggingHandle < 0 && _hoveredHandle == h);
                    Color pc = GetAxisColor(i, lit, lit ? 0.55f : 0.24f);
                    Vector3 u = _axes[(i + 1) % 3];
                    Vector3 v = _axes[(i + 2) % 3];
                    Vector3 a = _ghostWorldPos + u * pMin + v * pMin;
                    Vector3 b = _ghostWorldPos + u * pMax + v * pMin;
                    Vector3 c = _ghostWorldPos + u * pMax + v * pMax;
                    Vector3 d = _ghostWorldPos + u * pMin + v * pMax;
                    GL.Color(pc);
                    GL.Vertex(a); GL.Vertex(b); GL.Vertex(c);
                    GL.Vertex(a); GL.Vertex(c); GL.Vertex(d);
                }
            }

            // 2b. Solid Front-Hemisphere Rotation Ribbons + Active Angle Pie Wedge.
            if (showRot)
            {
                float ringRadius = (_toolMode == GizmoToolMode.Combined) ? (scale * 0.78f) : (scale * 0.86f);
                float halfWidth = scale * 0.026f;

                // Draw pie-wedge angle sector while dragging a rotation ring!
                if (_draggingHandle >= 3 && _draggingHandle <= 5 && !_dragRingUseScreenFallback && Mathf.Abs(_dragAccumAngleDeg) > 0.5f)
                {
                    int rIdx = _draggingHandle - 3;
                    Color wedgeCol = GetAxisColor(rIdx, true, 0.24f);
                    GL.Color(wedgeCol);
                    int steps = Mathf.Clamp(Mathf.CeilToInt(Mathf.Abs(_dragAccumAngleDeg) / 6f), 2, 48);
                    Vector3 prevPt = _ghostWorldPos + _dragRingStartDir * ringRadius;
                    for (int k = 1; k <= steps; k++)
                    {
                        float ang = _dragAccumAngleDeg * ((float)k / steps);
                        Vector3 dir = Quaternion.AngleAxis(ang, _dragAxisWorld) * _dragRingStartDir;
                        Vector3 nextPt = _ghostWorldPos + dir * ringRadius;
                        GL.Vertex(_ghostWorldPos);
                        GL.Vertex(prevPt);
                        GL.Vertex(nextPt);
                        prevPt = nextPt;
                    }
                }

                for (int ord = 0; ord < 3; ord++)
                {
                    int i = _axisOrder[ord];
                    int h = 3 + i;
                    bool lit = (_draggingHandle == h) || (_draggingHandle < 0 && _hoveredHandle == h);
                    float w = lit ? (halfWidth * 1.45f) : halfWidth;
                    Color col = GetAxisColor(i, lit, lit ? 0.98f : 0.90f);
                    Vector3 u = _axes[(i + 1) % 3];
                    Vector3 v = _axes[(i + 2) % 3];

                    for (int s = 0; s < RingSegments; s++)
                    {
                        Vector3 d0 = u * RingCos[s] + v * RingSin[s];
                        Vector3 d1 = u * RingCos[s + 1] + v * RingSin[s + 1];
                        Vector3 mid = (d0 + d1) * 0.5f;
                        if (Vector3.Dot(mid, toCam) < -0.05f) continue;

                        // Orient ribbon strip perpendicular to camera ray for constant crisp screen thickness!
                        Vector3 p0 = _ghostWorldPos + d0 * ringRadius;
                        Vector3 p1 = _ghostWorldPos + d1 * ringRadius;
                        Vector3 tang = (p1 - p0).normalized;
                        Vector3 side = Vector3.Cross(tang, toCam).normalized * w;

                        GL.Color(col);
                        GL.Vertex(p0 - side); GL.Vertex(p1 - side); GL.Vertex(p1 + side);
                        GL.Vertex(p0 - side); GL.Vertex(p1 + side); GL.Vertex(p0 + side);
                    }
                }
            }

            // 2c. Solid Shaded 3D Translation Arrows (Back-to-Front painter sorted!).
            if (showMove)
            {
                float startR = scale * 0.22f;
                float shaftRad = scale * 0.022f;
                float coneRad = scale * 0.068f;
                float coneLen = scale * 0.24f;

                for (int ord = 0; ord < 3; ord++)
                {
                    int i = _axisOrder[ord];
                    float alpha = _axisAlphas[i];
                    bool lit = (_draggingHandle == i) || (_draggingHandle < 0 && _hoveredHandle == i);
                    float len = _axisLengths[i];
                    float radMult = lit ? 1.25f : 1.0f;

                    Vector3 axis = _axes[i];
                    Vector3 u = _axes[(i + 1) % 3];
                    Vector3 v = _axes[(i + 2) % 3];

                    Vector3 shaftStart = _ghostWorldPos + axis * startR;
                    Vector3 coneBase = _ghostWorldPos + axis * (len - coneLen);
                    Vector3 coneTip = _ghostWorldPos + axis * len;

                    Color baseCol = GetAxisColor(i, lit, lit ? 1.0f : (0.94f * alpha));

                    DrawShadedCylinder(shaftStart, coneBase, u, v, shaftRad * radMult, baseCol, lightDir);
                    DrawShadedCone(coneBase, coneTip, axis, u, v, coneRad * radMult, baseCol, lightDir);
                }
            }

            GL.End();
            GL.PopMatrix();
        }

        private static void DrawShadedCylinder(Vector3 p0, Vector3 p1, Vector3 u, Vector3 v, float r, Color baseCol, Vector3 lightDir)
        {
            for (int s = 0; s < ShaftSides; s++)
            {
                Vector3 n0 = u * ShaftCos[s] + v * ShaftSin[s];
                Vector3 n1 = u * ShaftCos[s + 1] + v * ShaftSin[s + 1];
                Vector3 nMid = (n0 + n1).normalized;
                float shade = 0.62f + 0.38f * Mathf.Clamp01(Vector3.Dot(nMid, lightDir) * 0.5f + 0.5f);
                GL.Color(new Color(baseCol.r * shade, baseCol.g * shade, baseCol.b * shade, baseCol.a));

                Vector3 a0 = p0 + n0 * r;
                Vector3 a1 = p0 + n1 * r;
                Vector3 b0 = p1 + n0 * r;
                Vector3 b1 = p1 + n1 * r;
                GL.Vertex(a0); GL.Vertex(a1); GL.Vertex(b1);
                GL.Vertex(a0); GL.Vertex(b1); GL.Vertex(b0);
            }
        }

        private static void DrawShadedCone(Vector3 baseCenter, Vector3 tip, Vector3 axis, Vector3 u, Vector3 v, float r, Color baseCol, Vector3 lightDir)
        {
            // Shaded conical flank + flat base disc so pointing toward camera looks unmistakably solid!
            Color capCol = new Color(baseCol.r * 0.55f, baseCol.g * 0.55f, baseCol.b * 0.55f, baseCol.a);
            for (int s = 0; s < ConeSides; s++)
            {
                Vector3 n0 = u * ConeCos[s] + v * ConeSin[s];
                Vector3 n1 = u * ConeCos[s + 1] + v * ConeSin[s + 1];
                Vector3 nMid = (n0 + n1 + axis * 0.35f).normalized;
                float shade = 0.56f + 0.44f * Mathf.Clamp01(Vector3.Dot(nMid, lightDir) * 0.5f + 0.5f);

                Vector3 p0 = baseCenter + n0 * r;
                Vector3 p1 = baseCenter + n1 * r;

                GL.Color(new Color(baseCol.r * shade, baseCol.g * shade, baseCol.b * shade, baseCol.a));
                GL.Vertex(p0); GL.Vertex(p1); GL.Vertex(tip);

                GL.Color(capCol);
                GL.Vertex(baseCenter); GL.Vertex(p1); GL.Vertex(p0);
            }
        }

        private static void DrawCircleLines(Vector3 center, Vector3 u, Vector3 v, float radius, Color c)
        {
            GL.Color(c);
            Vector3 prev = center + u * radius;
            for (int s = 1; s <= RingSegments; s++)
            {
                Vector3 next = center + (u * RingCos[s] + v * RingSin[s]) * radius;
                GL.Vertex(prev);
                GL.Vertex(next);
                prev = next;
            }
        }

        private Color GetAxisColor(int axis, bool highlighted, float alpha)
        {
            if (highlighted) return new Color(1.0f, 0.98f, 0.82f, alpha);
            switch (axis)
            {
                case 0: return new Color(0.95f, 0.32f, 0.30f, alpha); // Red = Lateral Right
                case 1: return new Color(0.30f, 0.88f, 0.44f, alpha); // Green = Up / Cam-Top / Alt
                default:
                    // Vibrant Sky-Cyan for Nozzle Forward in Coupler mode; Crisp Blue in Base/Horizon!
                    return (_frame == ControlFrame.Tool)
                        ? new Color(0.24f, 0.78f, 1.00f, alpha)
                        : new Color(0.32f, 0.62f, 1.00f, alpha);
            }
        }

        // ==================== CRISP SCREEN-SPACE AXIS BADGES & LIVE DELTA ====================

        /// <summary>
        /// Draws tiny, clear axis tip badges and live drag delta readout in OnGUI. Zero steady-state GC.
        /// </summary>
        public void DrawScreenOverlay()
        {
            if (!_active || _cam == null) return;
            EnsureOverlayStyles();
            ComputeFrameAxes();
            float scale = GetGizmoScale();

            bool showMove = _toolMode == GizmoToolMode.Move || _toolMode == GizmoToolMode.Combined;
            string[] labels;
            if (!showMove)
            {
                labels = (_frame == ControlFrame.Tool) ? LabelsRotCoupler : LabelsRotGeneric;
            }
            else if (_frame == ControlFrame.Tool) labels = LabelsCoupler;
            else if (_frame == ControlFrame.Base) labels = LabelsBase;
            else labels = LabelsHorizon;

            // Draw axis tip labels (only for clear non-edge-on handles).
            float labelOffset = showMove ? 0.14f * scale : 0.94f * scale;
            Vector3 toCam = (_cam.transform.position - _ghostWorldPos).normalized;
            for (int i = 0; i < 3; i++)
            {
                if (showMove && _axisAlphas[i] < 0.35f) continue;
                Vector3 wp;
                if (showMove)
                {
                    wp = _ghostWorldPos + _axes[i] * (_axisLengths[i] + labelOffset);
                }
                else
                {
                    Vector3 ringFront = Vector3.ProjectOnPlane(toCam, _axes[i]);
                    if (ringFront.sqrMagnitude < 1e-4f) ringFront = _axes[(i + 1) % 3];
                    ringFront.Normalize();
                    Vector3 tang = Vector3.Cross(_axes[i], ringFront).normalized;
                    float spread = (i == 0) ? -0.38f : (i == 1 ? 0.38f : 0.0f);
                    wp = _ghostWorldPos + (ringFront + tang * spread).normalized * labelOffset;
                }
                Vector3 sp = _cam.WorldToScreenPoint(wp);
                if (sp.z <= 0.1f) continue;

                float gx = sp.x;
                float gy = Screen.height - sp.y;
                if (gx < 10f || gx > Screen.width - 10f || gy < 10f || gy > Screen.height - 10f) continue;

                bool lit = (_draggingHandle >= 0 && (_draggingHandle % 3) == i)
                    || (_draggingHandle < 0 && _hoveredHandle >= 0 && (_hoveredHandle % 3) == i);

                Color oldCol = GUI.contentColor;
                GUI.contentColor = GetAxisColor(i, lit, lit ? 1f : 0.92f);
                GUI.Label(new Rect(gx - 24f, gy - 9f, 48f, 18f), labels[i], _pillStyle);
                GUI.contentColor = oldCol;
            }

            // Draw live drag measurement pill near the gizmo origin while actively dragging.
            if (_draggingHandle >= 0)
            {
                Vector3 sp = _cam.WorldToScreenPoint(_ghostWorldPos);
                if (sp.z > 0.1f)
                {
                    UpdateCachedDeltaString();
                    float gx = sp.x;
                    float gy = Screen.height - sp.y - 34f;
                    Color oldCol = GUI.contentColor;
                    GUI.contentColor = Color.white;
                    GUI.Label(new Rect(gx - 42f, gy - 10f, 84f, 20f), _cachedDeltaStr, _pillStyle);
                    GUI.contentColor = oldCol;
                }
            }
        }

        private void UpdateCachedDeltaString()
        {
            if (_draggingHandle >= 3 && _draggingHandle <= 5)
            {
                int tenths = Mathf.RoundToInt(_dragAccumAngleDeg * 10f);
                int key = (tenths << 2) | 1;
                if (key != _lastDeltaKey)
                {
                    _lastDeltaKey = key;
                    float deg = tenths * 0.1f;
                    _cachedDeltaStr = (deg >= 0f ? "+" : "") + deg.ToString("F1") + " deg";
                }
            }
            else
            {
                int cm = Mathf.RoundToInt(_dragAccumDist * 100f);
                int key = (cm << 2) | 2;
                if (key != _lastDeltaKey)
                {
                    _lastDeltaKey = key;
                    float m = cm * 0.01f;
                    _cachedDeltaStr = (m >= 0f ? "+" : "") + m.ToString("F2") + " m";
                }
            }
        }

        private void EnsureOverlayStyles()
        {
            if (_pillStyle != null) return;
            _pillBg = new Texture2D(1, 1, TextureFormat.ARGB32, false) { hideFlags = HideFlags.HideAndDontSave };
            _pillBg.SetPixel(0, 0, new Color(0.06f, 0.08f, 0.11f, 0.72f));
            _pillBg.Apply();

            _pillStyle = new GUIStyle(GUI.skin.label)
            {
                fontSize = 10,
                fontStyle = FontStyle.Bold,
                alignment = TextAnchor.MiddleCenter,
                padding = new RectOffset(3, 3, 1, 1)
            };
            _pillStyle.normal.background = _pillBg;
            _pillStyle.normal.textColor = Color.white;
        }

        private static float ClosestParamOnAxis(Vector3 origin, Vector3 unitAxis, Vector3 rayOrig, Vector3 rayDir)
        {
            Vector3 w0 = origin - rayOrig;
            float b = Vector3.Dot(unitAxis, rayDir);
            float d = Vector3.Dot(unitAxis, w0);
            float e = Vector3.Dot(rayDir, w0);
            float denom = 1f - b * b;
            return denom > 1e-4f ? (b * e - d) / denom : 0f;
        }

        private static bool IntersectPlane(Ray ray, Vector3 planePoint, Vector3 planeNormal, out Vector3 hit)
        {
            float denom = Vector3.Dot(ray.direction, planeNormal);
            if (Mathf.Abs(denom) < 1e-4f)
            {
                hit = planePoint;
                return false;
            }
            float t = Vector3.Dot(planePoint - ray.origin, planeNormal) / denom;
            if (t < 0f)
            {
                hit = planePoint;
                return false;
            }
            hit = ray.origin + ray.direction * t;
            return true;
        }

        private static float DistancePointToSegment2D(Vector2 p, Vector2 a, Vector2 b)
        {
            Vector2 ab = b - a;
            float lenSq = ab.sqrMagnitude;
            if (lenSq < 1e-5f) return Vector2.Distance(p, a);
            float t = Mathf.Clamp01(Vector2.Dot(p - a, ab) / lenSq);
            return Vector2.Distance(p, a + ab * t);
        }
    }
}
