// Run only in a disposable Unity batch project. Simulate SDK Set/Add/Copy at state entry.
// The VRChat client remains necessary to check real driver execution and OSC output.
using System;
using System.Linq;
using UnityEditor.Animations;
using UnityEditor.SceneManagement;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using VRC.SDK3.Dynamics.Constraint.Components;
using Driver = VRC.SDKBase.VRC_AvatarParameterDriver;

public static class HybridCheck
{
    public static void Run()
    {
        int arg = Array.IndexOf(Environment.GetCommandLineArgs(), "-hybridScene");
        if (!Application.isBatchMode || arg < 0) throw new ArgumentException("-hybridScene");
        EditorSceneManager.OpenScene(Environment.GetCommandLineArgs()[arg + 1]);
        var robot = UnityEngine.Object.FindObjectsOfType<VRCAvatarDescriptor>().Single();
        var controller = (AnimatorController)robot.baseAnimationLayers
            .Single(l => l.type == VRCAvatarDescriptor.AnimLayerType.FX).animatorController;
        var anim = robot.GetComponent<Animator>();
        anim.runtimeAnimatorController = controller;
        anim.cullingMode = AnimatorCullingMode.AlwaysAnimate;
        anim.Rebind();
        int layer = anim.GetLayerIndex("VRCROS_Hybrid");
        var states = controller.layers[layer].stateMachine.states.Select(c => c.state)
            .ToDictionary(s => Animator.StringToHash(s.name));
        var types = controller.parameters.ToDictionary(p => p.name, p => p.type);
        var samples = new[] { "X", "Z", "Yaw" }.Select(axis => anim.GetLayerIndex("VRCROS_" + axis))
            .ToDictionary(i => i, i => controller.layers[i].stateMachine.states.Select(c => c.state)
                .ToDictionary(s => Animator.StringToHash(s.name)));
        var previous = samples.Keys.ToDictionary(i => i, i => 0);
        var anchor = robot.transform.Find("VRCROS_Anchor");
        var yaw = anchor.Find("Origin/X/Z/Yaw");
        string last = "";
        int fps = 60;
        void Frames(int n)
        {
            while (n-- > 0)
            {
                anim.Update(1f / fps);
                foreach (var pair in samples)
                {
                    int i = pair.Key;
                    int hash = (anim.IsInTransition(i) ? anim.GetNextAnimatorStateInfo(i)
                        : anim.GetCurrentAnimatorStateInfo(i)).shortNameHash;
                    if (previous[i] == hash) continue;
                    previous[i] = hash;
                    foreach (var d in pair.Value[hash].behaviours.OfType<VRCAvatarParameterDriver>())
                    foreach (var p in d.parameters)
                    {
                        if (!d.localOnly || p.type != Driver.ChangeType.Copy)
                            throw new Exception("Unexpected sample driver");
                        anim.SetFloat(p.name, anim.GetFloat(p.source));
                    }
                }
                var s = states[anim.GetCurrentAnimatorStateInfo(layer).shortNameHash];
                if (s.name == last) continue;
                last = s.name;
                foreach (var driver in s.behaviours.OfType<VRCAvatarParameterDriver>())
                {
                    if (!driver.localOnly) throw new Exception("Remote integration");
                    foreach (var p in driver.parameters)
                    {
                        bool add = p.type == Driver.ChangeType.Add;
                        switch (types[p.name])
                        {
                            case AnimatorControllerParameterType.Bool: anim.SetBool(p.name, p.value > 0); break;
                            case AnimatorControllerParameterType.Int:
                                anim.SetInteger(p.name, (int)p.value + (add ? anim.GetInteger(p.name) : 0)); break;
                            default: anim.SetFloat(p.name, p.value + (add ? anim.GetFloat(p.name) : 0)); break;
                        }
                    }
                }
            }
        }
        void Press(string key, int frames = 70)
        {
            anim.SetBool("VRCROS_Key_" + key, true);
            Frames(60);
            anim.SetBool("VRCROS_Key_" + key, false);
            Frames(frames);
        }
        void Check(float x, float z, float angle, bool locked)
        {
            float dx = yaw.parent.parent.localPosition.x, dz = yaw.parent.localPosition.z;
            bool freeze = anchor.GetComponent<VRCParentConstraint>().FreezeToWorld;
            Debug.Log($"HYBRID {last} {dx} {dz} {yaw.localEulerAngles.y} {freeze}");
            if (Mathf.Abs(dx-x) > .001f || Mathf.Abs(dz-z) > .001f ||
                Mathf.Abs(Mathf.DeltaAngle(yaw.localEulerAngles.y, angle)) > .01f || freeze != locked)
                throw new Exception($"Expected {x} {z} {angle} {locked}");
        }
        Frames(5);
        if (last != "Observer") throw new Exception("Observer");
        anim.SetBool("IsLocal", true);
        Frames(8);
        Press("Forward");
        Check(0, 0, 0, false);
        foreach (int rate in new[] {30, 60, 90, 120})
        {
            fps = rate;
            Press("Anchor");
            anim.SetBool("VRCROS_Key_Forward", true);
            Frames(rate / 2);
            anim.SetBool("VRCROS_Key_Forward", false);
            var speeds = new float[rate / 2];
            for (int i = 0; i < speeds.Length; i++)
            {
                float before = yaw.parent.localPosition.z;
                Frames(1);
                speeds[i] = (yaw.parent.localPosition.z - before) * rate;
            }
            float mean = speeds.Average();
            float cv = Mathf.Sqrt(speeds.Average(v => (v-mean)*(v-mean))) / mean;
            Debug.Log($"HYBRID speed fps={rate} mean={mean:F4} min={speeds.Min():F4} max={speeds.Max():F4} cv={cv:F4}");
            if (!(mean > 0 && cv < .01f)) throw new Exception($"Uneven speed at {rate} fps");
            Press("Follow");
        }
        fps = 60;
        Press("Anchor");
        anim.SetBool("VRCROS_Key_Forward", true);
        int changes = 0;
        for (int i = 0; i < 60; i++)
        {
            float before = yaw.parent.localPosition.z;
            Frames(1);
            if (yaw.parent.localPosition.z > before + .00001f) changes++;
        }
        Debug.Log("HYBRID moving frames in first second: " + changes);
        if (changes < 35) throw new Exception("Discrete rendering");
        if (yaw.parent.localPosition.z <= 0 || yaw.parent.localPosition.z >= .5f)
            throw new Exception("Expected intermediate translation");
        anim.SetBool("VRCROS_Key_Forward", false);
        Frames(190);
        Check(0, .5f, 0, true);
        anim.SetBool("VRCROS_Key_TurnLeft", true);
        Frames(25);
        float angle = Mathf.DeltaAngle(0, yaw.localEulerAngles.y);
        if (angle >= 0 || angle <= -45) throw new Exception("Expected intermediate rotation");
        anim.SetBool("VRCROS_Key_TurnLeft", false);
        Frames(105);
        bool lateral = types.ContainsKey("VRCROS_Key_Right");
        Press(lateral ? "Right" : "Forward", 160);
        float x = lateral ? .353553f : -.353553f;
        Check(x, .853553f, -45, true);
        for (int i = 0; i < 3; i++) Press("TurnLeft");
        Check(x, .853553f, 180, true);
        anim.SetBool("VRCROS_Key_TurnLeft", true);
        for (int i = 0; i < 110; i++)
        {
            if (i == 60) anim.SetBool("VRCROS_Key_TurnLeft", false);
            float before = yaw.localEulerAngles.y;
            Frames(1);
            float delta = Mathf.DeltaAngle(before, yaw.localEulerAngles.y);
            if (delta > .001f || delta < -1f) throw new Exception($"Yaw seam: {delta}");
        }
        Check(x, .853553f, 135, true);
        Press("Follow");
        Press("Anchor");
        Press("Pass", 0);
        Press("Stop");
        float stopped = yaw.parent.localPosition.z;
        if (stopped <= 0 || stopped >= 1) throw new Exception("Stop");
        Frames(120);
        Check(0, stopped, 0, true);
        Press("Follow");
        Press("Anchor");
        Press("Pass", 650);
        Check(0, 2, 0, true);
        Press("Return", 650);
        Check(0, 0, 0, true);
        anim.SetBool("VRCROS_Lock", true);
        anim.SetFloat("VRCROS_Z", .4f);
        anim.SetBool("VRCROS_OSC", true);
        Frames(60);
        Check(0, 0, 0, false);
        anim.SetBool("VRCROS_Lock", false);
        Frames(15);
        anim.SetBool("VRCROS_Lock", true);
        Frames(10);
        Check(0, 2, 0, true);
        anim.SetBool("VRCROS_Key_Forward", true);
        Frames(6);
        if (!anim.GetBool("VRCROS_Pilot_Forward")) throw new Exception("Missing OSC button");
        anim.SetBool("VRCROS_Key_Forward", false);
        Frames(6);
        if (anim.GetBool("VRCROS_Pilot_Forward")) throw new Exception("Stuck OSC button");
        anim.SetBool("VRCROS_OSC", false);
        Frames(15);
        Check(0, 0, 0, false);
        Debug.Log("HYBRID passed");
    }
}
