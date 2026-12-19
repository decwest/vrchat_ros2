using System;
using System.IO;
using UnityEditor;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using Menu = VRC.SDK3.Avatars.ScriptableObjects.VRCExpressionsMenu;

namespace Decwest.VRChatROS2
{
    public static class PilotMenu
    {
        [MenuItem("Tools/VRChat ROS 2/Create Castella Pilot avatar from URDF")]
        static void Install() => Select(false);

        [MenuItem("Tools/VRChat ROS 2/Create Castella Hybrid avatar from URDF")]
        [MenuItem("Tools/VRChat ROS 2/Create Hybrid avatar from mesh URDF")]
        static void InstallHybrid() => Select(true);

        static void Select(bool hybrid)
        {
            var original = Selection.activeGameObject?.GetComponent<VRCAvatarDescriptor>();
            if (!original || !original.gameObject.scene.IsValid())
                throw new InvalidOperationException("Select an avatar root in the scene.");
            string path = EditorUtility.OpenFilePanel("Prepared mesh URDF", "", "urdf");
            if (path.Length != 0) Selection.activeGameObject = Build(original, path, hybrid).gameObject;
        }

        public static VRCAvatarDescriptor Build(VRCAvatarDescriptor original, string file, bool hybrid = false)
        {
            var menu = original.customExpressions ? original.expressionsMenu : null;
            if (menu && menu.controls.Count >= 8)
                throw new InvalidOperationException("Reserve one free root menu slot for the robot.");
            return RobotInstaller.BuildCore(original, file, measurePose: false, camera: false,
                spout: false, large: false, configured: false, castella: false, syncOnly: true, pilot: true,
                hybrid: hybrid);
        }

        internal static void Add(VRCAvatarDescriptor clone, RobotFx fx, string folder, bool hybrid,
            string label, bool lateral)
        {
            Menu Create(string name, Menu source = null)
            {
                var menu = source ? UnityEngine.Object.Instantiate(source) : ScriptableObject.CreateInstance<Menu>();
                AssetDatabase.CreateAsset(menu, Path.Combine(folder, name + ".asset").Replace('\\', '/'));
                return menu;
            }
            void Sub(Menu parent, string label, Menu child)
            {
                parent.controls.Add(new Menu.Control {
                    name = label, type = Menu.Control.ControlType.SubMenu, subMenu = child
                });
            }
            void Button(Menu menu, string label, string key, bool define = true)
            {
                string parameter = (hybrid ? RobotFx.Key : "VRCROS_Pilot_") + key;
                if (define) fx.Parameter(parameter, false, true);
                menu.controls.Add(new Menu.Control {
                    name = label, type = Menu.Control.ControlType.Button, value = 1,
                    parameter = new Menu.Control.Parameter { name = parameter }
                });
            }
            var root = Create("PilotRoot", clone.expressionsMenu);
            var drive = Create("Drive");
            var setup = Create("Demo");
            Sub(root, label, drive);
            Button(drive, "前進 50cm", "Forward");
            Button(drive, "右旋回 45°", "TurnRight");
            if (lateral) Button(drive, "右へ 50cm", "Right");
            Button(drive, "STOP", "Stop");
            Button(drive, "後退 50cm", "Back");
            Sub(drive, "固定・実演", setup);
            if (lateral) Button(drive, "左へ 50cm", "Left");
            Button(drive, "左旋回 45°", "TurnLeft");
            Button(setup, "固定", "Anchor");
            Button(setup, "前進 2m", "Pass");
            Button(setup, "STOP", "Stop", false);
            Button(setup, "後退 2m", "Return");
            Button(setup, "追従に戻す", "Follow");
            if (hybrid)
            {
                fx.Parameter(RobotFx.Request, false, true);
                setup.controls.Add(new Menu.Control {
                    name = "OSC", type = Menu.Control.ControlType.Toggle, value = 1,
                    parameter = new Menu.Control.Parameter { name = RobotFx.Request }
                });
            }
            clone.expressionsMenu = root;
            foreach (var menu in new[] {root, drive, setup})
            {
                EditorUtility.SetDirty(menu);
                AssetDatabase.SaveAssetIfDirty(menu);
            }
            EditorUtility.SetDirty(clone);
        }
    }
}
