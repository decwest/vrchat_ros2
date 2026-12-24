using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

namespace Decwest.VRChatROS2
{
    // Built-in cameras with serialized targets. No runtime script or depthTextureMode hook.
    internal static class CameraProbe
    {
        public static Transform Install(Urdf.CameraSpec spec, Mesh screen, string folder, bool spout)
        {
            var shader = Shader.Find("VRChatROS2/CameraGrid");
            if (!shader || ShaderUtil.ShaderHasError(shader))
                throw new System.InvalidOperationException("CameraGrid unavailable.");
            var rig = Urdf.Child(spec.Mount, "VRCROS_CameraRig");
            rig.gameObject.SetActive(false);
            var material = new Material(shader);
            material.SetFloat("_Handheld", spout ? 1 : 0);
            material.SetFloat("_SensorNear", spec.Near);
            material.SetFloat("_SensorFar", spec.Far);
            material.SetTexture("_ColorRT", AddCamera(rig, folder, false, spec));
            material.SetTexture("_DepthRT", AddCamera(rig, folder, true, spec));
            AssetDatabase.CreateAsset(material, folder + "/CameraGrid.mat");
            var display = Urdf.Child(rig, "VRCROS_CameraGrid");
            display.gameObject.AddComponent<MeshFilter>().sharedMesh = screen;
            var renderer = display.gameObject.AddComponent<MeshRenderer>();
            renderer.sharedMaterial = material;
            renderer.allowOcclusionWhenDynamic = false;
            renderer.shadowCastingMode = ShadowCastingMode.Off;
            renderer.receiveShadows = false;
            return rig;
        }

        private static RenderTexture AddCamera(Transform parent, string folder, bool depth, Urdf.CameraSpec spec)
        {
            string name = depth ? "Depth" : "Color";
            var rt = new RenderTexture(spec.Large ? 160 : 80, spec.Large ? 120 : 60, 24,
                depth ? RenderTextureFormat.Depth : RenderTextureFormat.ARGB32) {
                name = name, antiAliasing = 1, useMipMap = false, filterMode = FilterMode.Point,
                wrapMode = TextureWrapMode.Clamp
            };
            AssetDatabase.CreateAsset(rt, folder + "/" + name + ".renderTexture");
            var camera = Urdf.Child(parent, name).gameObject.AddComponent<Camera>();
            camera.targetTexture = rt;
            camera.stereoTargetEye = StereoTargetEyeMask.None;
            camera.depth = depth ? -29 : -30;
            camera.fieldOfView = spec.VerticalFov;
            camera.nearClipPlane = spec.Near;
            camera.farClipPlane = spec.Far;
            camera.allowHDR = camera.allowMSAA = false;
            camera.clearFlags = CameraClearFlags.SolidColor;
            camera.backgroundColor = Color.black;
            // Preserve the legacy world mask for both color and depth.
            const int worldLayers = (1 << 0) | (1 << 1) | (1 << 2) | (1 << 4) | (1 << 8) |
                (1 << 11) | (1 << 13) | (1 << 14) | (1 << 17) | unchecked((int)0xffc00000);
            camera.cullingMask = (spec.Targets & (RobotInstaller.Self | RobotInstaller.Others)) |
                ((spec.Targets & RobotInstaller.World) != 0 ? worldLayers : 0);
            return rt;
        }
    }
}
