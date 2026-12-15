// Batch-mode visual check for the December 2026 Castella model.
using System;
using System.IO;
using System.Linq;
using MeshPreview = Decwest.VRChatROS2.MeshPreview;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class MeshPreviewCheck
{
    static string Arg(string key)
    {
        var args = Environment.GetCommandLineArgs();
        int i = Array.IndexOf(args, key);
        if (i < 0 || i + 1 >= args.Length) throw new ArgumentException(key);
        return args[i + 1];
    }

    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Batch test only");
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var robot = MeshPreview.Import(Arg("-robotFile"));
        var meshes = robot.GetComponentsInChildren<MeshRenderer>();
        var bounds = meshes[0].bounds;
        foreach (var m in meshes) bounds.Encapsulate(m.bounds);
        Material Mat(string name) => meshes.Single(m => m.name == name).sharedMaterial;
        if (meshes.Length != 13 || !Mat("face").mainTexture || Mat("skirt") != Mat("top_board") ||
            Mat("lidar_cover") != Mat("top_board") ||
            Mathf.Abs(Mat("body_panels").color.r - .87f) > .001f ||
            Mathf.Abs(robot.transform.Find("base_footprint/base_link").position.y - .243f) > 1e-5f)
            throw new Exception("Missing geometry, material, texture or incorrect base height");
        Debug.Log($"MODEL count={meshes.Length} triangles={meshes.Sum(m => m.GetComponent<MeshFilter>().sharedMesh.GetIndexCount(0)/3L)} bounds={bounds}");
        RenderSettings.ambientMode = UnityEngine.Rendering.AmbientMode.Flat;
        RenderSettings.ambientLight = new Color(.48f, .5f, .54f);
        var sun = new GameObject("Key").AddComponent<Light>();
        sun.type = LightType.Directional;
        sun.transform.rotation = Quaternion.Euler(40, 210, 0);
        sun.intensity = 1.15f;
        var camera = new GameObject("Front view").AddComponent<Camera>();
        camera.clearFlags = CameraClearFlags.SolidColor;
        camera.backgroundColor = new Color(.15f, .19f, .24f);
        camera.fieldOfView = 32;
        camera.nearClipPlane = .03f;
        camera.transform.position = bounds.center + new Vector3(1.15f, .64f, 1.95f);
        camera.transform.LookAt(bounds.center);
        AssetDatabase.SaveAssets();
        if (!EditorSceneManager.SaveScene(scene, Arg("-previewScene"))) throw new IOException("Scene save failed");
        var rt = new RenderTexture(1000, 1000, 24) { antiAliasing = 4 };
        camera.targetTexture = rt;
        camera.Render();
        RenderTexture.active = rt;
        var result = new Texture2D(1000, 1000, TextureFormat.RGB24, false);
        result.ReadPixels(new Rect(0, 0, 1000, 1000), 0, 0);
        result.Apply();
        File.WriteAllBytes(Arg("-previewOutput"), result.EncodeToPNG());
        RenderTexture.active = null;
        camera.targetTexture = null;
        rt.Release();
    }
}
