using System;
using System.Linq;
using UnityEditor;
using UnityEditor.Animations;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using VRC.SDK3.Avatars.ScriptableObjects;
using VRC.SDK3.Dynamics.Constraint.Components;

namespace Decwest.VRChatROS2
{
    internal sealed partial class RobotFx
    {
        private readonly AnimatorController fx;
        private readonly VRCExpressionParameters parameters;
        private readonly string folder;
        private readonly Transform root;

        internal RobotFx(VRCAvatarDescriptor avatar, string folder)
        {
            this.folder = folder;
            root = avatar.transform;
            var layers = avatar.baseAnimationLayers;
            int index = Array.FindIndex(layers, entry => entry.type == VRCAvatarDescriptor.AnimLayerType.FX);
            if (index < 0) throw new InvalidOperationException("Initialize the avatar FX layer first.");
            var layer = layers[index];
            string path = folder + "/RobotFX.controller";
            if (avatar.customizeAnimationLayers && !layer.isDefault && layer.animatorController != null)
            {
                if (!(layer.animatorController is AnimatorController) ||
                    !AssetDatabase.CopyAsset(AssetDatabase.GetAssetPath(layer.animatorController), path))
                    throw new InvalidOperationException("Expected an editable FX controller asset.");
                fx = AssetDatabase.LoadAssetAtPath<AnimatorController>(path);
            }
            else fx = AnimatorController.CreateAnimatorControllerAtPath(path);

            if (fx.parameters.Any(p => p.name.StartsWith("VRCROS_")))
                throw new InvalidOperationException("VRCROS_ is already in use in FX.");
            layer.isDefault = false;
            layer.isEnabled = true;
            layer.animatorController = fx;
            layers[index] = layer;
            avatar.baseAnimationLayers = layers;
            avatar.customizeAnimationLayers = true;
            parameters = avatar.customExpressions && avatar.expressionParameters != null
                ? UnityEngine.Object.Instantiate(avatar.expressionParameters)
                : ScriptableObject.CreateInstance<VRCExpressionParameters>();
            if (parameters.parameters == null) parameters.parameters = Array.Empty<VRCExpressionParameters.Parameter>();
            AssetDatabase.CreateAsset(parameters, folder + "/Parameters.asset");
            avatar.customExpressions = true;
            avatar.expressionParameters = parameters;
            EditorUtility.SetDirty(avatar);
        }

        internal void Save()
        {
            EditorUtility.SetDirty(fx);
            AssetDatabase.SaveAssetIfDirty(fx);
            AssetDatabase.SaveAssetIfDirty(parameters);
        }

        internal void Parameter(string name, bool sync, bool toggle = false)
        {
            if (parameters.parameters.Any(p => p.name == name))
                throw new InvalidOperationException("Parameter collision: " + name);
            fx.AddParameter(name, toggle ? AnimatorControllerParameterType.Bool : AnimatorControllerParameterType.Float);
            var param = new VRCExpressionParameters.Parameter {
                name = name, networkSynced = sync, saved = false, defaultValue = 0,
                valueType = toggle ? VRCExpressionParameters.ValueType.Bool : VRCExpressionParameters.ValueType.Float
            };
            parameters.parameters = parameters.parameters.Concat(new[] { param }).ToArray();
            if (!parameters.IsWithinBudget()) throw new InvalidOperationException("Expression budget exceeded.");
            EditorUtility.SetDirty(parameters);
        }

        private AnimatorStateMachine Layer(string name)
        {
            fx.AddLayer(name);
            var layers = fx.layers;
            var layer = layers[layers.Length - 1];
            layer.defaultWeight = 1;
            fx.layers = layers;
            return layer.stateMachine;
        }

        private static void Curve(AnimationClip clip, string path, Type type, string property, float value)
        {
            AnimationUtility.SetEditorCurve(clip, EditorCurveBinding.FloatCurve(path, type, property),
                AnimationCurve.Constant(0, 1, value));
        }

        // Share the translation/rotation clips without cloning serialized asset pointers.
        private BlendTree AxisCopy(BlendTree source, string parameter)
        {
            var tree = new BlendTree {
                name = parameter, blendParameter = parameter, blendType = BlendTreeType.Simple1D,
                useAutomaticThresholds = false
            };
            AssetDatabase.AddObjectToAsset(tree, fx);
            foreach (var child in source.children) tree.AddChild(child.motion, child.threshold);
            EditorUtility.SetDirty(tree);
            return tree;
        }

        internal void Axis(Transform target, string axis, bool hybrid, float extent, bool split = false)
        {
            string name = "VRCROS_" + axis;
            string path = AnimationUtility.CalculateTransformPath(target, root);
            Parameter(name, true);
            var machine = Layer(name);
            var state = machine.AddState(name);
            state.writeDefaultValues = false;
            var tree = new BlendTree {
                name = name, blendType = BlendTreeType.Simple1D, blendParameter = name,
                useAutomaticThresholds = false
            };
            AssetDatabase.AddObjectToAsset(tree, fx);
            int steps = axis == "Yaw" ? 4 : 1;
            for (int i = -steps; i <= steps; ++i)
            {
                float t = (float)i / steps;
                var clip = new AnimationClip { name = name + "_" + (i + steps) };
                if (axis == "Yaw")
                {
                    var q = Quaternion.AngleAxis(t * 180, Vector3.up);
                    for (int j = 0; j < 4; j++)
                        Curve(clip, path, typeof(Transform), "m_LocalRotation." + "xyzw"[j], q[j]);
                }
                else
                {
                    var p = (axis == "X" ? Vector3.right : Vector3.forward) * (extent * t);
                    for (int j = 0; j < 3; j++)
                        Curve(clip, path, typeof(Transform), "m_LocalPosition." + "xyz"[j], p[j]);
                }
                AssetDatabase.CreateAsset(clip, folder + "/" + clip.name + ".anim");
                tree.AddChild(clip, t);
            }
            state.motion = tree;
            if (split)
            {
                // Interpolate both signed floats linearly, including across carries.
                // The standalone state below continues to use the original clips.
                string fine = name + "Fine";
                Parameter(fine, true);
                var output = AxisCopy(tree, name);
                var children = output.children;
                for (int i = 0; i < children.Length; i++)
                {
                    var detail = new BlendTree {
                        name = fine + "_" + i, blendType = BlendTreeType.Simple1D,
                        blendParameter = fine, useAutomaticThresholds = false
                    };
                    AssetDatabase.AddObjectToAsset(detail, fx);
                    foreach (int sign in new[] { -1, 1 })
                    {
                        var clip = UnityEngine.Object.Instantiate((AnimationClip)children[i].motion);
                        clip.name = detail.name + "_" + sign;
                        float value = extent * (children[i].threshold + sign / 254f);
                        Curve(clip, path, typeof(Transform), "m_LocalPosition." + axis.ToLowerInvariant(), value);
                        AssetDatabase.CreateAsset(clip, folder + "/" + clip.name + ".anim");
                        detail.AddChild(clip, sign);
                    }
                    children[i].motion = detail;
                    EditorUtility.SetDirty(detail);
                }
                output.children = children;
                EditorUtility.SetDirty(output);
                state.motion = output;
            }
            if (hybrid)
            {
                Parameter(Builtin + axis, true);
                var local = machine.AddState("Standalone");
                local.writeDefaultValues = false;
                var copy = AxisCopy(tree, Builtin + axis);
                local.motion = copy;
                machine.defaultState = local;
                Go(local, state, External);
                Go(state, local, External, false);
                SmoothStandalone(machine, local, state, copy);
            }
            EditorUtility.SetDirty(tree);
        }

        internal void LocalProbe(Transform grid, Transform cameraRig)
        {
            if (!fx.parameters.Any(p => p.name == "IsLocal"))
                fx.AddParameter("IsLocal", AnimatorControllerParameterType.Bool);
            var machine = Layer("VRCROS_PoseGrid");
            var path = AnimationUtility.CalculateTransformPath(grid, root);
            var off = machine.AddState("GridOff");
            var on = machine.AddState("GridOn");
            machine.defaultState = off;
            foreach (var state in new[] { off, on })
            {
                var clip = new AnimationClip { name = state.name };
                Curve(clip, path, typeof(MeshRenderer), "m_Enabled", state == on ? 1 : 0);
                if (cameraRig)
                    Curve(clip, AnimationUtility.CalculateTransformPath(cameraRig, root),
                        typeof(GameObject), "m_IsActive", state == on ? 1 : 0);
                AssetDatabase.CreateAsset(clip, folder + "/" + clip.name + ".anim");
                state.motion = clip;
                state.writeDefaultValues = false;
            }
            var show = off.AddTransition(on);
            show.hasExitTime = false;
            show.duration = 0;
            foreach (var parameter in new[] { "IsLocal", "VRCROS_Lock" })
            {
                show.AddCondition(AnimatorConditionMode.If, 0, parameter);
                var hide = on.AddTransition(off);
                hide.hasExitTime = false;
                hide.duration = 0;
                hide.AddCondition(AnimatorConditionMode.IfNot, 0, parameter);
            }
            EditorUtility.SetDirty(fx);
        }

        internal void Anchor(Transform anchor, bool hybrid = false)
        {
            const string name = "VRCROS_Lock";
            Parameter(name, true, true);
            var machine = Layer(name);
            string path = AnimationUtility.CalculateTransformPath(anchor, root);
            var states = new[] { machine.AddState("Follow"), machine.AddState("Freeze") };
            if (hybrid) Parameter(Builtin + "Lock", true, true);
            machine.defaultState = states[0];
            for (int i = 0; i < 2; ++i)
            {
                var clip = new AnimationClip { name = states[i].name };
                Curve(clip, path, typeof(VRCParentConstraint), "FreezeToWorld", i);
                AssetDatabase.CreateAsset(clip, folder + "/" + clip.name + ".anim");
                states[i].motion = clip;
                states[i].writeDefaultValues = false;
                var transition = Go(states[i], states[1 - i], name, i == 0);
                if (hybrid)
                {
                    transition.AddCondition(AnimatorConditionMode.If, 0, External);
                    Go(states[i], states[1 - i], Builtin + "Lock", i == 0)
                        .AddCondition(AnimatorConditionMode.IfNot, 0, External);
                }
            }
            EditorUtility.SetDirty(fx);
        }
    }
}
