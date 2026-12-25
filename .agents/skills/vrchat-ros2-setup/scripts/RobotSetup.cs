// Copy this file to Assets/Editor only in a new Avatars project.
using System;
using System.IO;
using System.Linq;
using System.Xml.Linq;
using System.Threading.Tasks;
using Decwest.VRChatROS2;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using VRC.SDK3A.Editor;

public static class RobotSetup
{
    const string Source = "Packages/com.vrchat.avatars/Samples/Dynamics/Robot Avatar/Avatar Dynamics Robot Avatar PC.unity";

    public static async void Run()
    {
        try
        {
            if (!Application.isBatchMode)
                throw new InvalidOperationException("Use a separate batch-mode editor.");
            var args = Environment.GetCommandLineArgs();
            int index = Array.IndexOf(args, "-robotUrdf");
            if (index < 0 || index + 1 >= args.Length || !File.Exists(args[index + 1]))
                throw new ArgumentException("Pass -robotUrdf with a prepared PR2 or Burger URDF.");
            var model = Path.GetFullPath(args[index + 1]);
            var menu = (string)XDocument.Load(model).Root.Element("vrchat")?.Attribute("menu");
            if (menu != "PR2" && menu != "Burger")
                throw new ArgumentException("Generate a PR2 or Burger sample first.");
            var scene = $"Assets/VRChatROS2{menu}.unity";
            var label = $"ROS 2 {menu} Local";
            if (args.Contains("-resumeRobot"))
            {
                EditorSceneManager.OpenScene(scene);
            }
            else
            {
                if (File.Exists(scene))
                    throw new IOException("Scene exists. Use a fresh project or resume the same build.");
                EditorSceneManager.OpenScene(Source);
                var source = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>().Single();
                var clone = PilotMenu.Build(source, model, true);
                clone.name = label;
                source.gameObject.SetActive(false);
                clone.gameObject.SetActive(true);
                AssetDatabase.SaveAssets();
                if (!EditorSceneManager.SaveScene(clone.gameObject.scene, scene))
                    throw new IOException("Could not save the local robot scene.");
                EditorSceneManager.OpenScene(scene);
            }
            var avatar = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>().Single();
            if (avatar.name != label || !avatar.expressionsMenu.controls.Any(c => c.name == menu))
                throw new InvalidOperationException("Missing robot avatar or menu.");
            Debug.Log("RobotSetup scene verified");
            if (args.Contains("-buildLocalRobot"))
            {
                EditorWindow.GetWindow<VRCSdkControlPanel>();
                await Task.Delay(2000);
                if (!VRCSdkControlPanel.TryGetBuilder<IVRCSdkAvatarBuilderApi>(out var builder))
                    throw new InvalidOperationException("Avatar builder unavailable. Check SDK login.");
                await builder.BuildAndTest(avatar.gameObject);
                Debug.Log("RobotSetup local Build & Test completed");
            }
            EditorApplication.Exit(0);
        }
        catch (Exception error)
        {
            Debug.LogException(error);
            EditorApplication.Exit(1);
        }
    }
}
