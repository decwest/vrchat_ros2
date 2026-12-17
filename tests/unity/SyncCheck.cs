// Run in batch mode against a saved copy, never against an open editing session.
using System;
using System.Linq;
using UnityEditor.SceneManagement;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using VRC.SDK3.Avatars.ScriptableObjects;
using VRC.SDK3.Dynamics.Constraint.Components;
using VRC.SDK3.Dynamics.Contact.Components;

public static class SyncCheck
{
    public static void Run()
    {
        var args = Environment.GetCommandLineArgs();
        int key = Array.IndexOf(args, "-syncScene");
        if (!Application.isBatchMode || key < 0) throw new ArgumentException("-syncScene");
        EditorSceneManager.OpenScene(args[key + 1]);
        var avatar = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>().Single();
        var pipeline = avatar.GetComponent<VRC.Core.PipelineManager>();
        if (pipeline && !string.IsNullOrEmpty(pipeline.blueprintId)) throw new Exception("Expected new copy");
        var anchor = avatar.transform.Find("VRCROS_Anchor");
        var yaw = anchor.Find("Origin/X/Z/Yaw");
        var renderers = anchor.GetComponentsInChildren<MeshRenderer>(true);
        var triangles = renderers.Sum(r => r.GetComponent<MeshFilter>().sharedMesh.GetIndexCount(0)/3L);
        if (renderers.Length != 13 || triangles > 30000 ||
            !renderers.Single(r => r.name == "face").sharedMaterial.mainTexture ||
            anchor.GetComponentInChildren<Camera>(true) ||
            anchor.GetComponentInChildren<VRCRaycast>(true) ||
            anchor.GetComponentInChildren<VRCContactReceiver>(true) ||
            anchor.GetComponentInChildren<VRCContactSender>(true))
            throw new Exception("Check sensor-free Castella visuals");
        var parameters = avatar.expressionParameters.parameters.Where(p => p.name.StartsWith("VRCROS_")).ToArray();
        if (parameters.Length != 4 || !avatar.expressionParameters.IsWithinBudget())
            throw new Exception("Unexpected parameters");
        foreach (string name in new[] {"X", "Z", "Yaw", "Lock"})
        {
            var p = parameters.Single(a => a.name == "VRCROS_" + name);
            var type = name == "Lock" ? VRCExpressionParameters.ValueType.Bool : VRCExpressionParameters.ValueType.Float;
            if (p.saved || !p.networkSynced || p.defaultValue != 0 || p.valueType != type)
                throw new Exception(p.name);
        }
        var anim = avatar.GetComponent<Animator>();
        anim.runtimeAnimatorController = avatar.baseAnimationLayers.First(
            l => l.type == VRCAvatarDescriptor.AnimLayerType.FX).animatorController;
        anim.cullingMode = AnimatorCullingMode.AlwaysAnimate;
        anim.Rebind();
        anim.Update(0);
        foreach (float t in new[] {0f, 1f, .5f, -1f, 0f})
        {
            anim.SetFloat("VRCROS_X", .1f*t);
            anim.SetFloat("VRCROS_Z", .2f*t);
            anim.SetFloat("VRCROS_Yaw", -.5f*t);
            anim.SetBool("VRCROS_Lock", t != 0);
            for (int i=0; i<5; ++i) anim.Update(1f/60);
            if (Mathf.Abs(yaw.parent.parent.localPosition.x - .5f*t) > .001f ||
                Mathf.Abs(yaw.parent.localPosition.z - t) > .001f ||
                Mathf.Abs(Mathf.DeltaAngle(yaw.localEulerAngles.y, -90*t)) > .01f ||
                anchor.GetComponent<VRCParentConstraint>().FreezeToWorld != (t != 0))
                throw new Exception("FX mismatch at " + t);
        }
        Debug.Log($"LAB SyncCheck OK, {triangles} triangles, 4 parameters, FX and Lock");
    }
}
