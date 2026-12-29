// Copy into Assets/Editor of a test project. Run with a GPU in batch mode.
// -executeMethod PoseGridCheck.Run -poseScene Assets/PoseLab.unity
using System;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using Object = UnityEngine.Object;

public static class PoseGridCheck
{
    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Batch test only.");
        var args = Environment.GetCommandLineArgs();
        int path = Array.IndexOf(args, "-poseScene") + 1;
        if (path == 0 || path == args.Length) throw new ArgumentException("Missing -poseScene");
        int extentArg = Array.IndexOf(args, "-poseExtent") + 1;
        float extent = extentArg == 0 ? 5f : float.Parse(args[extentArg], System.Globalization.CultureInfo.InvariantCulture);
        EditorSceneManager.OpenScene(args[path]);
        var source = Object.FindObjectsOfType<MeshRenderer>(true).Single(r => r.name == "VRCROS_PoseGrid");
        if (ShaderUtil.ShaderHasError(source.sharedMaterial.shader)) throw new Exception("PoseGrid shader failed.");

        int cell = source.sharedMaterial.GetFloat("_Compact") > .5f ? 2 : 4;
        // Render only the marker copy on a dedicated layer.
        var marker = Object.Instantiate(source.gameObject);
        marker.layer = 27;
        marker.SetActive(true);
        marker.GetComponent<MeshRenderer>().enabled = true;
        var cam = Camera.main ? Camera.main : new GameObject("Probe camera").AddComponent<Camera>();
        cam.cullingMask = 1 << 27;
        cam.clearFlags = CameraClearFlags.SolidColor;
        cam.backgroundColor = Color.black;
        var target = new RenderTexture(640, 360, 24, RenderTextureFormat.ARGB32, RenderTextureReadWrite.Linear);
        var patch = new Texture2D(640, 360, TextureFormat.RGBA32, false, true);
        var previous = RenderTexture.active;
        try
        {
            cam.targetTexture = target;
            var poses = new[] {
                new Vector4(0, .08f, 0, 0), new Vector4(-1.25f, .08f, 2f, 90f),
                new Vector4(1.234f, -.02f, -2.345f, -37f), new Vector4(5f, 1f, 5f, 179.75f),
                new Vector4(0, .08f, 0, 0)
            };
            void ReadGrid(string label, int i)
            {
                cam.transform.SetPositionAndRotation(new Vector3(-1, 1.6f, -2 + i), Quaternion.Euler(0, 20f * i, 0));
                cam.Render();
                RenderTexture.active = target;
                patch.ReadPixels(new Rect(0, 0, 640, 360), 0, 0);
                patch.Apply();
                RenderTexture.active = previous;
                var pixels = patch.GetRawTextureData();
                // Log the 256 bits only. The Python test supplies the independent decoder.
                var bits = new byte[32];
                for (int k = 0; k < 256; k++)
                {
                    int x = 8 + cell * (k % 32) + cell / 2;
                    int y = target.height - 1 - (8 + cell * (k / 32) + cell / 2);
                    if (pixels[4 * (y * target.width + x) + 1] >= 128)
                        bits[k / 8] |= (byte)(128 >> (k % 8));
                }
                Debug.Log(label + " " + i + " " + BitConverter.ToString(bits).Replace("-", ""));
            }
            for (int i = 0; i < poses.Length; i++)
            {
                var p = poses[i];
                marker.transform.SetPositionAndRotation(new Vector3(p.x, p.y, p.z), Quaternion.Euler(0, p.w, 0));
                ReadGrid("VPR1_GPU", i);
            }
            // Repeat through the generated FX controller and actual base_link hierarchy.
            marker.SetActive(false);
            source.gameObject.layer = 27;
            var avatar = source.GetComponentInParent<VRCAvatarDescriptor>();
            var anim = avatar.GetComponent<Animator>();
            anim.runtimeAnimatorController = avatar.baseAnimationLayers.Single(
                l => l.type == VRCAvatarDescriptor.AnimLayerType.FX).animatorController;
            anim.cullingMode = AnimatorCullingMode.AlwaysAnimate;
            anim.Rebind();
            // The SDK parameter driver normally selects external motion in VRChat.
            if (anim.parameters.Any(p => p.name == "VRCROS_External"))
                anim.SetBool("VRCROS_External", true);
            foreach (int flags in new[] { 0, 1, 3, 2, 3, 0, 3 })
            {
                anim.SetBool("VRCROS_Lock", (flags & 1) != 0);
                anim.SetBool("IsLocal", (flags & 2) != 0);
                for (int j = 0; j < 8; j++) anim.Update(.02f);
                if (source.enabled != (flags == 3)) throw new Exception("Local/lock gate failed.");
            }
            // x, y in metres, CCW in degrees. Repeat the first pose with a different camera.
            var stops = new[] { Vector3.zero, Vector3.zero, new Vector3(1, 0, 0),
                new Vector3(1, 0, 90), new Vector3(1, .6f, 90), new Vector3(1, 0, 90) };
            for (int i = 0; i < stops.Length; i++)
            {
                anim.SetFloat("VRCROS_X", -stops[i].y / extent);
                anim.SetFloat("VRCROS_Z", stops[i].x / extent);
                anim.SetFloat("VRCROS_Yaw", -stops[i].z / 180);
                for (int j = 0; j < 8; j++) anim.Update(.02f);
                ReadGrid("VPR1_FX", i);
            }
        }
        finally
        {
            RenderTexture.active = previous;
            cam.targetTexture = null;
            target.Release();
            Object.DestroyImmediate(target);
            Object.DestroyImmediate(patch);
            EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        }
    }
}
