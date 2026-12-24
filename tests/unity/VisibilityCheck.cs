// Copy into Assets/Editor in a disposable SDK project. See docs/plugins.md.
using System;
using System.Linq;
using Decwest.VRChatROS2;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using VRC.SDK3.Avatars.Components;

public static class VisibilityCheck
{
    static string Arg(string key)
    {
        var args = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(args, key);
        if (i < 0 || i + 1 >= args.Length) throw new ArgumentException(key);
        return args[i + 1];
    }

    static void Check(string key, VRCRaycast.CollisionMode mode, int layers, int cameraMask)
    {
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var prefab = AssetDatabase.LoadAssetAtPath<GameObject>(Arg("-avatarPrefab"));
        var original = ((GameObject)PrefabUtility.InstantiatePrefab(prefab)).GetComponent<VRCAvatarDescriptor>();
        var copy = PilotMenu.Build(original, Arg(key), true);
        original.gameObject.SetActive(false);
        copy.gameObject.SetActive(true);
        var path = AssetDatabase.GenerateUniqueAssetPath("Assets/VisibilityCheck.unity");
        AssetDatabase.SaveAssets();
        if (!EditorSceneManager.SaveScene(scene, path)) throw new Exception("Scene save failed");
        EditorSceneManager.OpenScene(path);
        var robot = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>().Single();
        var rays = robot.GetComponentsInChildren<VRCRaycast>(true)
            .Where(r => r.Parameter != null && r.Parameter.StartsWith("VRCROS_R")).ToArray();
        if (rays.Length != 19 || rays.Any(r => r.RaycastCollisionMode != mode ||
            r.Version != VRCRaycast.RaycastComponentVersion.Version_1_1 ||
            (mode == VRCRaycast.CollisionMode.HitCustomLayers && r.CustomCollisionLayers.value != layers)))
            throw new Exception("Unexpected LiDAR mask: " + key);
        var cams = robot.GetComponentsInChildren<Camera>(true)
            .Where(c => c.transform.parent.name == "VRCROS_CameraRig").ToArray();
        if (cams.Length != 2 || cams.Any(c => c.cullingMask != cameraMask))
            throw new Exception("Unexpected RGB-D mask: " + key);
        Debug.Log("Visibility passed " + key);
    }

    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Batch test only");
        const int world = unchecked((int)4290930967u);
        Check("-splitModel", VRCRaycast.CollisionMode.HitCustomLayers, 0x7fc00a01, 1 << 10);
        Check("-worldModel", VRCRaycast.CollisionMode.HitWorlds, 0, world);
        Check("-hriModel", VRCRaycast.CollisionMode.HitWorldsAndPlayers, 0, world | (3 << 9));
    }
}
