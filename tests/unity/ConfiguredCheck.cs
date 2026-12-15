// Copy into Assets/Editor with CameraGridCheck.cs. Use an empty test scene.
using System;
using System.Linq;
using Decwest.VRChatROS2;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using VRC.SDK3.Avatars.Components;

public static class ConfiguredCheck
{
    static string Arg(string name)
    {
        var args = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(args, name);
        if (i < 0 || i + 1 >= args.Length) throw new ArgumentException(name);
        return args[i+1];
    }

    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Batch test only");
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(Arg("-avatarPrefab"));
        var original = ((GameObject)PrefabUtility.InstantiatePrefab(prefab)).GetComponent<VRCAvatarDescriptor>();
        var copy = RobotInstaller.Build(original, Arg("-robotFile"), configured: true);
        original.gameObject.SetActive(false);
        var rig = copy.GetComponentsInChildren<Transform>(true).Single(t => t.name == "VRCROS_CameraRig");
        var mount = rig.parent;
        if (mount.name != "camera_link" || mount.parent.name != "laser_link" ||
            Vector3.Distance(mount.localPosition, new Vector3(-.02f, .1f, .04f)) > 1e-5f ||
            Vector3.Distance(mount.localRotation * Vector3.forward,
                new Vector3(-Mathf.Sin(.3f), 0, Mathf.Cos(.3f))) > 1e-5f)
            throw new Exception("Incorrect camera mounting transform");
        var cameras = rig.GetComponentsInChildren<Camera>(true);
        if (cameras.Length != 2) throw new Exception("Missing camera");
        foreach (var c in cameras)
        {
            var f = 60 / Mathf.Tan(c.fieldOfView * Mathf.Deg2Rad / 2);
            if (c.targetTexture.width != 160 || c.targetTexture.height != 120 ||
                Mathf.Abs(c.nearClipPlane - .4f) > 1e-5f || Mathf.Abs(c.farClipPlane - 7.8f) > 1e-5f ||
                Mathf.Abs(f - 80 / Mathf.Tan(1.518f / 2)) > 1e-3f)
                throw new Exception("Incorrect camera calibration");
            Debug.Log($"Configured {c.name}: vertical={c.fieldOfView}, f={f}");
        }
        if (!EditorSceneManager.SaveScene(scene, Arg("-cameraScene"))) throw new Exception("Scene save failed");
        CameraGridCheck.Run();
    }
}
