// Copy this file to Assets/Editor only in a new Avatars project.
using System;
using System.IO;
using System.Linq;
using System.Threading.Tasks;
using Decwest.VRChatROS2;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using VRC.SDK3A.Editor;

public static class BurgerSetup
{
    const string Source = "Packages/com.vrchat.avatars/Samples/Dynamics/Robot Avatar/Avatar Dynamics Robot Avatar PC.unity";
    const string Scene = "Assets/VRChatROS2Burger.unity";
    const string Label = "ROS 2 Burger Local";

    public static async void Run()
    {
        try
        {
            if (!Application.isBatchMode)
                throw new InvalidOperationException("Use a separate batch-mode editor.");
            var args = Environment.GetCommandLineArgs();
            int index = Array.IndexOf(args, "-burgerUrdf");
            if (index < 0 || index + 1 >= args.Length || !File.Exists(args[index + 1]))
                throw new ArgumentException("Pass -burgerUrdf with a prepared Burger URDF.");
            if (args.Contains("-resumeBurger"))
            {
                EditorSceneManager.OpenScene(Scene);
            }
            else
            {
                if (File.Exists(Scene))
                    throw new IOException("Scene exists. Use a fresh project or resume the same build.");
                EditorSceneManager.OpenScene(Source);
                var source = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>().Single();
                var clone = PilotMenu.Build(source, Path.GetFullPath(args[index + 1]), true);
                clone.name = Label;
                source.gameObject.SetActive(false);
                clone.gameObject.SetActive(true);
                AssetDatabase.SaveAssets();
                if (!EditorSceneManager.SaveScene(clone.gameObject.scene, Scene))
                    throw new IOException("Could not save the local Burger scene.");
                EditorSceneManager.OpenScene(Scene);
            }
            var avatar = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>().Single();
            if (avatar.name != Label || !avatar.expressionsMenu.controls.Any(c => c.name == "Burger"))
                throw new InvalidOperationException("Missing Burger avatar or menu.");
            Debug.Log("BurgerSetup scene verified");
            if (args.Contains("-buildLocalBurger"))
            {
                EditorWindow.GetWindow<VRCSdkControlPanel>();
                await Task.Delay(2000);
                if (!VRCSdkControlPanel.TryGetBuilder<IVRCSdkAvatarBuilderApi>(out var builder))
                    throw new InvalidOperationException("Avatar builder unavailable. Check SDK login.");
                await builder.BuildAndTest(avatar.gameObject);
                Debug.Log("BurgerSetup local Build & Test completed");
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
