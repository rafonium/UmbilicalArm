using UnityEngine;

namespace UmbilicalArm
{
    /// <summary>
    /// On-demand, zero-idle-cost Picture-in-Picture Coupler Alignment Camera.
    /// Allocates RenderTexture and renders at 20 Hz ONLY while toggled ON.
    /// Immediately releases all GPU memory when turned OFF or disposed (0.00 ms / 0 B idle).
    /// </summary>
    public sealed class ArmCouplerCam
    {
        private const int TextureSize = 256;
        private const float RenderInterval = 0.05f; // 20 Hz throttled manual render

        private GameObject _camGo;
        private Camera _cam;
        private RenderTexture _rt;
        private Transform _mount;
        private bool _active;
        private float _nextRenderTime;

        public bool IsActive => _active;
        public RenderTexture Texture => _rt;

        public void SetActive(bool active, Transform grappleCamTransform)
        {
            if (_active == active && _mount == grappleCamTransform) return;

            if (!active || grappleCamTransform == null)
            {
                Release();
                return;
            }

            _mount = grappleCamTransform;
            EnsureResources();
            _active = true;
            _nextRenderTime = 0f;
        }

        private void EnsureResources()
        {
            if (_rt == null)
            {
                _rt = new RenderTexture(TextureSize, TextureSize, 16, RenderTextureFormat.ARGB32)
                {
                    name = "UmbilicalArm_CouplerCamRT",
                    filterMode = FilterMode.Bilinear,
                    useMipMap = false,
                    autoGenerateMips = false
                };
                _rt.Create();
            }

            if (_camGo == null)
            {
                _camGo = new GameObject("UmbilicalArm_CouplerCam");
                _camGo.transform.SetParent(_mount, false);
                // Contract: GrappleCam +Y is forward view axis, +Z is camera up.
                _camGo.transform.localPosition = Vector3.zero;
                _camGo.transform.localRotation = Quaternion.LookRotation(Vector3.up, Vector3.forward);

                _cam = _camGo.AddComponent<Camera>();
                _cam.enabled = false; // Manual throttled rendering only!
                _cam.targetTexture = _rt;
                _cam.fieldOfView = 52f;
                _cam.nearClipPlane = 0.06f;
                _cam.farClipPlane = 1500f;
                _cam.clearFlags = CameraClearFlags.SolidColor;
                _cam.backgroundColor = new Color(0.03f, 0.04f, 0.06f, 1f);
                // Local scene layers: Default(0), Local Scenery(15), DisconnectedParts(19), AeroFXIgnore(23)
                _cam.cullingMask = (1 << 0) | (1 << 15) | (1 << 19) | (1 << 23);
                _cam.depth = -10f;
            }
            else if (_camGo.transform.parent != _mount)
            {
                _camGo.transform.SetParent(_mount, false);
                _camGo.transform.localPosition = Vector3.zero;
                _camGo.transform.localRotation = Quaternion.LookRotation(Vector3.up, Vector3.forward);
            }
        }

        public void TickRender()
        {
            if (!_active || _cam == null || _rt == null) return;
            float now = Time.unscaledTime;
            if (now < _nextRenderTime) return;
            _nextRenderTime = now + RenderInterval;
            _cam.Render();
        }

        public void Release()
        {
            _active = false;
            _mount = null;
            if (_cam != null)
            {
                _cam.targetTexture = null;
                _cam = null;
            }
            if (_camGo != null)
            {
                Object.Destroy(_camGo);
                _camGo = null;
            }
            if (_rt != null)
            {
                _rt.Release();
                Object.Destroy(_rt);
                _rt = null;
            }
        }
    }
}
