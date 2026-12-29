using System;
using UnityEditor;
using UnityEngine;
using VRC.Dynamics;
using VRC.SDK3.Avatars.Components;
using VRC.SDK3.Dynamics.Constraint.Components;

namespace Decwest.VRChatROS2
{
    public static class RobotInstaller
    {
        // World is a logical flag. Raycasts and cameras use different world layers.
        internal const int World = 1, Others = 1 << 9, Self = 1 << 10;

        private static int Targets(string value, bool enabled)
        {
            if (value == null) return World;
            if (!enabled) throw new FormatException("Visibility rule without a sensor.");
            int mask = 0;
            foreach (var name in value.Split(','))
            {
                int bit = name == "world" ? World : name == "others" ? Others : name == "self" ? Self : 0;
                if (bit == 0 || (mask & bit) != 0) throw new FormatException("Invalid sensor targets: " + value);
                mask |= bit;
            }
            return mask;
        }

        private static void SetTargets(VRCRaycast ray, int targets)
        {
            ray.Version = VRCRaycast.RaycastComponentVersion.Version_1_1;
            if (targets == World) ray.RaycastCollisionMode = VRCRaycast.CollisionMode.HitWorlds;
            else if (targets == (Others | Self)) ray.RaycastCollisionMode = VRCRaycast.CollisionMode.HitPlayers;
            else if (targets == (World | Others | Self))
                ray.RaycastCollisionMode = VRCRaycast.CollisionMode.HitWorldsAndPlayers;
            else
            {
                // Default, Environment and user layers 22..30. Player and PlayerLocal are independent.
                const int worldLayers = 1 | (1 << 11) | 0x7fc00000;
                ray.RaycastCollisionMode = VRCRaycast.CollisionMode.HitCustomLayers;
                ray.CustomCollisionLayers = (targets & (Self | Others)) |
                    ((targets & World) != 0 ? worldLayers : 0);
            }
        }

        [MenuItem("Tools/VRChat ROS 2/Create test avatar from URDF")]
        private static void Install() => Install(false);

        [MenuItem("Tools/VRChat ROS 2/Create pose test avatar from URDF")]
        private static void InstallPoseTest() => Install(true);

        [MenuItem("Tools/VRChat ROS 2/Create camera test avatar from URDF")]
        private static void InstallCameraTest() => Install(true, true);

        [MenuItem("Tools/VRChat ROS 2/Create Spout test avatar from URDF")]
        private static void InstallSpoutTest() => Install(true, true, true);

        [MenuItem("Tools/VRChat ROS 2/Create Spout 160 test avatar from URDF")]
        private static void InstallSpout160() => Install(true, true, true, true);

        [MenuItem("Tools/VRChat ROS 2/Create configured Spout avatar from URDF")]
        private static void InstallConfigured() => Install(true, true, true, configured: true);

        [MenuItem("Tools/VRChat ROS 2/Create legacy omni test avatar from URDF")]
        private static void InstallCastella() => Install(true, castella: true);

        [MenuItem("Tools/VRChat ROS 2/Create sync avatar from mesh URDF")]
        private static void InstallSync() => Install(false, syncOnly: true);

        private static void Install(bool measurePose, bool camera = false, bool spout = false,
            bool large = false, bool configured = false, bool castella = false, bool syncOnly = false)
        {
            var original = Selection.activeGameObject?.GetComponent<VRCAvatarDescriptor>();
            if (!original || !original.gameObject.scene.IsValid())
                throw new InvalidOperationException("Select an avatar root in the scene.");
            string path = EditorUtility.OpenFilePanel("Expanded robot URDF", "", "urdf");
            if (path.Length == 0) return;
            var clone = Build(original, path, measurePose, camera, spout, large, configured, castella, syncOnly);
            Selection.activeGameObject = clone.gameObject;
            Debug.Log(syncOnly
                ? "Sync copy created. Disable the original and verify locally before any private upload."
                : "Test copy created. Disable the original before Build & Test. Do not upload this copy.", clone);
        }

        public static VRCAvatarDescriptor Build(VRCAvatarDescriptor original, string file, bool measurePose = false,
            bool camera = false, bool spout = false, bool large = false, bool configured = false, bool castella = false, bool syncOnly = false)
        {
            return BuildCore(original, file, measurePose, camera, spout, large, configured, castella, syncOnly, false);
        }

        internal static VRCAvatarDescriptor BuildCore(VRCAvatarDescriptor original, string file, bool measurePose,
            bool camera, bool spout, bool large, bool configured, bool castella, bool syncOnly, bool pilot,
            bool hybrid = false)
        {
            if (syncOnly && (measurePose || camera || spout || large || configured || castella))
                throw new ArgumentException("Select syncOnly alone for the sensor-free profile.");
            configured |= castella;
            spout |= large || configured;
            camera |= spout;
            if (original.transform.Find("VRCROS_Anchor"))
                throw new InvalidOperationException("Use an avatar without an existing robot.");
            int rayCount = syncOnly ? 0 : 19;
            if (original.GetComponentsInChildren<VRCRaycast>(true).Length + rayCount > 80)
                throw new InvalidOperationException("Not enough room for 19 raycasts.");
            var clone = UnityEngine.Object.Instantiate(original, original.transform.parent);
            clone.name = original.name + (syncOnly ? " (ROS 2 Sync)" : castella ? " (ROS 2 Omni)" : configured ? " (ROS 2 Configured)" : large ? " (ROS 2 Spout 160)" : spout ? " (ROS 2 Spout)" : camera ? " (ROS 2 Camera)" :
                measurePose ? " (ROS 2 Pose)" : " (ROS 2 Test)");
            string folder = "Assets/VRChatROS2_" + Guid.NewGuid().ToString("N").Substring(0, 10);
            bool created = false;
            try
            {
                // Never let a test build target the original avatar's upload ID.
                var pipeline = clone.GetComponent<VRC.Core.PipelineManager>();
                if (pipeline != null) pipeline.blueprintId = string.Empty;
                var anchor = Urdf.Child(clone.transform, "VRCROS_Anchor");
                var constraint = anchor.gameObject.AddComponent<VRCParentConstraint>();
                constraint.Sources.Clear();
                constraint.Sources.Add(new VRCConstraintSource(clone.transform, 1f));
                constraint.AffectsPositionX = constraint.AffectsPositionY = constraint.AffectsPositionZ = true;
                constraint.AffectsRotationX = constraint.AffectsRotationY = constraint.AffectsRotationZ = true;
                constraint.FreezeToWorld = false;
                constraint.RebakeOffsetsWhenUnfrozen = false;
                constraint.GlobalWeight = 1;
                constraint.Locked = true;
                constraint.IsActive = true;
                var origin = Urdf.Child(anchor, "Origin");
                origin.localPosition = Vector3.forward;
                var x = Urdf.Child(origin, "X");
                var z = Urdf.Child(x, "Z");
                var yaw = Urdf.Child(z, "Yaw");

                if (AssetDatabase.IsValidFolder(folder) ||
                    string.IsNullOrEmpty(AssetDatabase.CreateFolder("Assets", folder.Substring(7))))
                    throw new InvalidOperationException("Cannot create a new asset folder.");
                created = true;
                Transform laser, body;
                string label = "Robot";
                bool lateral = true;
                float extent = 5f;
                bool split = false;
                Urdf.CameraSpec spec;
                int lidarTargets = World, rgbdTargets = World;
                if (castella || syncOnly)
                {
                    var robot = Urdf.Read(file);
                    var links = Urdf.BuildTree(robot, yaw, "base_footprint");
                    var profile = robot.Element("vrchat");
                    if (syncOnly && profile != null)
                    {
                        label = (string)profile.Attribute("menu");
                        var drive = (string)profile.Attribute("drive");
                        if (string.IsNullOrWhiteSpace(label) || (drive != "omni" && drive != "differential"))
                            throw new FormatException("Invalid vrchat menu or drive profile.");
                        lateral = drive == "omni";
                        string sync = (string)profile.Attribute("position_sync") ?? "single";
                        if (sync != "single" && sync != "split")
                            throw new FormatException("position_sync must be single or split.");
                        split = sync == "split";
                        extent = Urdf.Number((string)profile.Attribute("workspace_extent") ?? "5");
                        if (extent < .01f || extent > 200f)
                            throw new FormatException("workspace_extent must be 0.01..200 metres per axis.");
                        if (hybrid)
                        {
                            var transport = (string)profile.Attribute("pose");
                            if (transport != null && transport != "desktop" && transport != "spout")
                                throw new FormatException("Unknown pose transport.");
                            measurePose = transport != null;
                            spout = transport == "spout";
                            camera = profile.Attribute("camera") != null;
                            lidarTargets = Targets((string)profile.Attribute("lidar_targets"), profile.Attribute("laser") != null);
                            rgbdTargets = Targets((string)profile.Attribute("rgbd_targets"), camera);
                            if (camera && !spout) throw new FormatException("RGB-D requires Spout.");
                            if (profile.Attribute("laser") != null)
                            {
                                rayCount = 19;
                                if (original.GetComponentsInChildren<VRCRaycast>(true).Length + rayCount > 80)
                                    throw new InvalidOperationException("Not enough room for 19 raycasts.");
                            }
                        }
                    }
                    else if (syncOnly && !links.ContainsKey("vrchat_camera_optical_frame"))
                        throw new FormatException("Use tools/prepare_robot.py.");
                    spec = castella || camera ? Urdf.ReadCamera(robot, links, true, false) : null;
                    if (spec != null) spec.Targets = rgbdTargets;
                    laser = rayCount == 0 ? null : links[castella ? "laser_link" : (string)profile.Attribute("laser")];
                    body = links["base_footprint"];
                    MeshPreview.AddVisuals(file, folder, robot, links);
                    if (syncOnly && profile != null) MeshPreview.BatchRigid(body, folder);
                }
                else
                {
                    laser = Urdf.Import(file, yaw, camera, configured, large, out spec);
                    body = yaw.Find("base_link");
                }
                var fx = new RobotFx(clone, folder);
                fx.Axis(x, "X", hybrid, extent, split);
                fx.Axis(z, "Z", hybrid, extent, split);
                fx.Axis(yaw, "Yaw", hybrid, extent);
                fx.Anchor(anchor, hybrid);
                for (int i = 0; i < rayCount; i++)
                {
                    string prefix = "VRCROS_R" + i.ToString("D2");
                    Transform beam = Urdf.Child(laser, prefix);
                    var ray = beam.gameObject.AddComponent<VRCRaycast>();
                    ray.RaycastDirection = Quaternion.AngleAxis(90 - 10 * i, Vector3.up) * Vector3.forward;
                    ray.Distance = 5f;
                    ray.ApplyTransformScale = false;
                    SetTargets(ray, lidarTargets);
                    ray.ResultTransform = Urdf.Child(beam, "Result");
                    ray.BehaviorOnMiss = VRCRaycast.MissBehavior.SnapToEnd;
                    ray.Parameter = prefix;
                    fx.Parameter(prefix + "_Ratio", false);
                }
                if (measurePose || camera)
                    PoseProbe.Install(body, origin, fx, folder, spec, spout, extent, hybrid && !spout);
                if (pilot)
                {
                    clone.name = original.name + " (ROS 2 " + label + (hybrid ? " Hybrid)" : " Pilot)");
                    PilotMenu.Add(clone, fx, folder, hybrid, label, lateral);
                    if (hybrid) fx.HybridControls(lateral, extent);
                }
                fx.Save();
                Undo.RegisterCreatedObjectUndo(clone.gameObject, "Create ROS 2 Test Avatar");
                return clone;
            }
            catch
            {
                UnityEngine.Object.DestroyImmediate(clone.gameObject);
                if (created) AssetDatabase.DeleteAsset(folder);
                throw;
            }
        }
    }
}
