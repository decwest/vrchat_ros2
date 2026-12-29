#if VRCROS_CONTACT_POSITION
using VRC.Dynamics;
using VRC.SDK3.Dynamics.Constraint.Components;
using VRC.SDK3.Dynamics.Contact.Components;
#endif
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

namespace Decwest.VRChatROS2
{
    internal static class PoseProbe
    {
        public static void Install(Transform body, Transform origin, RobotFx fx, string folder, Urdf.CameraSpec spec,
            bool spout, float extent, bool compact)
        {
            var shader = Shader.Find("VRChatROS2/PoseGrid");
            if (shader == null || ShaderUtil.ShaderHasError(shader))
                throw new System.InvalidOperationException("PoseGrid shader unavailable.");

            var grid = Urdf.Child(body, "VRCROS_PoseGrid");
            // Both probes draw in screen space, but Unity culls their mesh in world space
            // before running either vertex shader. Cover the workspace diagonal at any yaw
            // plus the original 12 m allowance for the viewer and camera mount.
            float radius = Mathf.Sqrt(2f) * extent + 12f;
            var mesh = new Mesh {
                name = "PoseGrid",
                vertices = new[] { Vector3.zero, Vector3.right, Vector3.up, Vector3.right + Vector3.up },
                uv = new[] { Vector2.zero, Vector2.right, Vector2.up, Vector2.one },
                triangles = new[] { 0, 2, 1, 2, 3, 1 },
                bounds = new Bounds(Vector3.zero, new Vector3(2 * radius, 24f, 2 * radius))
            };
            var material = new Material(shader);
            material.SetFloat("_Compact", compact ? 1 : 0);
            material.SetFloat("_Handheld", spout ? 1 : 0);
            AssetDatabase.CreateAsset(mesh, folder + "/PoseGrid.asset");
            AssetDatabase.CreateAsset(material, folder + "/PoseGrid.mat");
            grid.gameObject.AddComponent<MeshFilter>().sharedMesh = mesh;
            var renderer = grid.gameObject.AddComponent<MeshRenderer>();
            renderer.enabled = false;
            renderer.sharedMaterial = material;
            renderer.allowOcclusionWhenDynamic = false;
            renderer.shadowCastingMode = ShadowCastingMode.Off;
            renderer.receiveShadows = false;
            var rig = spec != null ? CameraProbe.Install(spec, mesh, folder, spout) : null;
            fx.LocalProbe(grid, rig);
#if VRCROS_CONTACT_POSITION
            // Both points are in the robot's frame. The receivers stay at the frozen origin.
            ContactPoint(body, origin, fx, "VRCROS_Body", Vector3.zero);
            ContactPoint(body, origin, fx, "VRCROS_Nose", Vector3.forward);
#else
            Debug.Log("Pose test uses the shader only. Contact positions require Avatars SDK 3.10.6+.");
#endif
        }

#if VRCROS_CONTACT_POSITION
        private static void ContactPoint(Transform body, Transform origin, RobotFx fx, string name, Vector3 offset)
        {
            var point = Urdf.Child(body, name);
            point.localPosition = offset;

            // Map ±5 m (plus the 1 m baseline) into the receiver and the ±1 float range.
            const float fraction = 0.125f;
            var sample = Urdf.Child(origin, name + "_Sample");
            var follow = sample.gameObject.AddComponent<VRCPositionConstraint>();
            follow.Sources.Clear();
            follow.Sources.Add(new VRCConstraintSource(origin, 1 - fraction));
            follow.Sources.Add(new VRCConstraintSource(point, fraction));
            follow.AffectsPositionX = follow.AffectsPositionY = follow.AffectsPositionZ = true;
            follow.GlobalWeight = 1;
            follow.Locked = true;
            follow.IsActive = true;

            var sender = sample.gameObject.AddComponent<VRCContactSender>();
            sender.radius = 0.01f;
            sender.localOnly = true;
            sender.collisionTags = new System.Collections.Generic.List<string> { name };
            var rx = Urdf.Child(origin, name + "_Receiver").gameObject.AddComponent<VRCContactReceiver>();
            rx.radius = 1.5f;
            rx.localOnly = true;
            rx.allowSelf = true;
            rx.allowOthers = false;
            rx.collisionTags = new System.Collections.Generic.List<string> { name };
            rx.receiverType = ContactReceiver.ReceiverType.Proximity;
            rx.parameter = name;
            rx.advancedParameters = ContactReceiver.AdvancedParameter.SenderLocalPosition;
            fx.Parameter(name, false);
            foreach (var axis in new[] { "X", "Y", "Z" })
                fx.Parameter(name + "_SenderLocalPosition" + axis, false);
        }
#endif
    }
}
