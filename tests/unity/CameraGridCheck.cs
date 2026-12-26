// Copy into Assets/Editor in a local test project. GPU batch mode only.
// -executeMethod CameraGridCheck.Run -cameraScene Assets/CameraLab.unity -cameraOutput <new directory>
using System;
using System.IO;
using System.Linq;
using UnityEditor.SceneManagement;
using UnityEngine;
using Object = UnityEngine.Object;

public static class CameraGridCheck
{
    private static string Argument(string key)
    {
        var args = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(args, key);
        if (i < 0 || i + 1 >= args.Length) throw new ArgumentException(key);
        return args[i+1];
    }

    private static Transform Board(Color color)
    {
        var cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
        cube.GetComponent<Renderer>().sharedMaterial = new Material(Shader.Find("Unlit/Color")) { color = color };
        return cube.transform;
    }

    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Batch test only.");
        string folder = Argument("-cameraOutput");
        if (Directory.Exists(folder)) throw new IOException("Choose a new output directory.");
        Directory.CreateDirectory(folder);
        EditorSceneManager.OpenScene(Argument("-cameraScene"));
        var source = Object.FindObjectsOfType<Transform>(true).Single(t => t.name == "VRCROS_CameraRig");
        var marker = Object.Instantiate(Object.FindObjectsOfType<MeshRenderer>(true)
            .Single(r => r.name == "VRCROS_PoseGrid").gameObject);
        marker.layer = 10;
        marker.GetComponent<MeshRenderer>().enabled = true;
        var rig = Object.Instantiate(source.gameObject).transform;
        source.root.gameObject.SetActive(false);
        rig.SetPositionAndRotation(Vector3.zero, Quaternion.identity);
        rig.gameObject.SetActive(true);
        rig.Find("VRCROS_CameraGrid").gameObject.layer = 10;
        var color = rig.Find("Color").GetComponent<Camera>();
        var depth = rig.Find("Depth").GetComponent<Camera>();
        color.cullingMask = depth.cullingMask = 1 << 0;
        var viewer = new GameObject("Viewer").AddComponent<Camera>();
        viewer.cullingMask = 1 << 10;
        viewer.clearFlags = CameraClearFlags.SolidColor;
        viewer.backgroundColor = Color.black;
        int w = color.targetTexture.width * 6, h = color.targetTexture.height * 4;
        int screenW = w + 160, screenH = h + 240;
        var target = new RenderTexture(screenW, screenH, 24, RenderTextureFormat.ARGB32);
        var copy = new Texture2D(screenW, screenH, TextureFormat.RGBA32, false);
        var previous = RenderTexture.active;
        float previousMode = Shader.GetGlobalFloat("_VRChatCameraMode");
        try
        {
            viewer.targetTexture = target;
            var wall = Board(Color.green);
            wall.localScale = new Vector3(20, 20, .02f);
            void Measure(string name)
            {
                color.Render();
                depth.Render();
                viewer.Render();
                RenderTexture.active = target;
                copy.ReadPixels(new Rect(0, 0, screenW, screenH), 0, 0);
                copy.Apply();
                RenderTexture.active = previous;
                var src = copy.GetRawTextureData();
                var tile = new byte[w * h * 4];
                for (int y = 0; y < h; y++)
                for (int x = 0; x < w; x++)
                {
                    int offset = ((screenH - 1 - 160 - y) * screenW + 8 + x) * 4;
                    int dest = (y * w + x) * 4;
                    tile[dest] = src[offset+2];
                    tile[dest+1] = src[offset+1];
                    tile[dest+2] = src[offset];
                    tile[dest+3] = 255;
                }
                File.WriteAllBytes(Path.Combine(folder, name + ".bgra"), tile);
                Debug.Log("CAMERA sample " + name + " " + color.aspect + " " + depth.targetTexture.format);
            }
            bool handheld = rig.Find("VRCROS_CameraGrid").GetComponent<MeshRenderer>()
                .sharedMaterial.GetFloat("_Handheld") > .5f;
            // Optional long-range regression: the viewer faces away from the robot
            // while both onboard cameras stay pointed at their calibration target.
            var args = Environment.GetCommandLineArgs();
            if (args.Contains("-viewExtent"))
            {
                float extent = float.Parse(Argument("-viewExtent"), System.Globalization.CultureInfo.InvariantCulture);
                if (!(extent > 0 && extent <= 200)) throw new ArgumentException("Invalid -viewExtent");
                viewer.transform.position = new Vector3(0, 1.6f, extent * Mathf.Sqrt(2));
                wall.position = Vector3.forward * 2.01f;
                marker.transform.SetPositionAndRotation(Vector3.zero, Quaternion.identity);
            }
            foreach (int mode in new[] { 0, 1, 2, 3 })
            {
                Shader.SetGlobalFloat("_VRChatCameraMode", mode);
                Measure("mode" + mode);
                bool expected = handheld ? mode == 1 || mode == 2 : mode == 0;
                bool Visible(int x0, int y0, int width, int height)
                {
                    for (int y = y0; y < y0 + height; y++)
                    for (int x = x0; x < x0 + width; x++)
                        if (copy.GetPixel(x, screenH - 1 - y).g > .5f) return true;
                    return false;
                }
                bool poseVisible = Visible(8, 8, 128, 32);
                bool cameraVisible = Visible(8 + w / 3, 160, w * 2 / 3, h);
                if (poseVisible != expected || cameraVisible != expected)
                    throw new Exception($"Mode {mode}: expected {expected}, pose={poseVisible}, camera={cameraVisible}");
            }
            viewer.transform.position = Vector3.zero;
            Debug.Log("CAMERA visibility passed, handheld=" + handheld);
            Shader.SetGlobalFloat("_VRChatCameraMode", handheld ? 2 : 0);
            foreach (var mm in new[] { 0, 500, 1000, 1235, 2000, 4000, 7500 })
            {
                wall.gameObject.SetActive(mm > 0);
                wall.position = Vector3.forward * (mm * .001f + .01f);
                Measure("wall" + mm);
            }
            wall.position = Vector3.forward * 2.01f;
            var sign = Board(Color.red);
            sign.position = new Vector3(-.30f, .2f, 1.01f);
            sign.localScale = new Vector3(.32f, .24f, .02f);
            Measure("sign");
            viewer.transform.SetPositionAndRotation(new Vector3(2, 1.7f, -2), Quaternion.Euler(20, 105, 0));
            Measure("viewer");
            rig.rotation = Quaternion.Euler(0, -10, 0);
            Measure("turn");
            rig.SetPositionAndRotation(new Vector3(0, 0, .6f), Quaternion.identity);
            Measure("forward");
        }
        finally
        {
            Shader.SetGlobalFloat("_VRChatCameraMode", previousMode);
            RenderTexture.active = previous;
            viewer.targetTexture = null;
            target.Release();
            Object.DestroyImmediate(target);
            Object.DestroyImmediate(copy);
            EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        }
    }
}
