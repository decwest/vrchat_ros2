using System;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Animations;
using UnityEngine.Playables;
using VRC.SDK3.Avatars.Components;

// Batch-only regression for a generated hybrid avatar with split OSC position.
public static class SplitPositionCheck
{
    public static void Run()
    {
        if (!Application.isBatchMode) throw new InvalidOperationException("Batch test only.");
        var args = Environment.GetCommandLineArgs();
        string Arg(string key) => args[Array.IndexOf(args, key) + 1];
        float extent = float.Parse(Arg("-extent"), System.Globalization.CultureInfo.InvariantCulture);
        EditorSceneManager.OpenScene(Arg("-splitScene"));
        var avatar = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>()
            .Single(a => a.transform.Find("VRCROS_Anchor/Origin/X/Z") != null);
        var fx = avatar.baseAnimationLayers.Single(l => l.type == VRCAvatarDescriptor.AnimLayerType.FX);
        var x = avatar.transform.Find("VRCROS_Anchor/Origin/X");
        var z = x.Find("Z");
        var animator = avatar.GetComponent<Animator>();
        animator.cullingMode = AnimatorCullingMode.AlwaysAnimate;
        var graph = PlayableGraph.Create("Observer");
        try
        {
            graph.SetTimeUpdateMode(DirectorUpdateMode.Manual);
            var controller = AnimatorControllerPlayable.Create(graph, fx.animatorController);
            AnimationPlayableOutput.Create(graph, "FX", animator).SetSourcePlayable(controller);
            graph.Play();
            controller.SetBool("IsLocal", false);
            controller.SetBool("VRCROS_External", true);
            for (int i = 0; i < 6; i++) graph.Evaluate(1f / 60);
            float worst = 0;
            void Sample(float coarse, float fine)
            {
                controller.SetFloat("VRCROS_X", coarse);
                controller.SetFloat("VRCROS_XFine", fine);
                controller.SetFloat("VRCROS_Z", -coarse);
                controller.SetFloat("VRCROS_ZFine", -fine);
                graph.Evaluate(1f / 60);
                float expected = extent * (coarse + fine / 254);
                worst = Mathf.Max(worst, Mathf.Abs(x.localPosition.x - expected),
                    Mathf.Abs(z.localPosition.z + expected));
                if (!(worst < .0002f))
                    throw new Exception($"Expected {expected}, got X={x.localPosition.x}, Z={z.localPosition.z}");
            }
            for (int i = -127; i < 127; ++i)
            {
                Sample(i / 127f, 0);
                // Matched interpolation across a carry must keep the sum constant.
                for (int j = 0; j <= 4; j++)
                    Sample((i + j / 4f) / 127, 1 - j / 2f);
            }
            Sample(1, 0);
            Debug.Log($"Split position passed: max blend error {worst} m");
        }
        finally { graph.Destroy(); }
    }
}
