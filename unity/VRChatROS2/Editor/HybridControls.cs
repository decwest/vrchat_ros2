using System.Linq;
using UnityEditor;
using UnityEditor.Animations;
using UnityEngine;
using VRC.SDK3.Avatars.Components;
using Driver = VRC.SDKBase.VRC_AvatarParameterDriver;
using Mode = UnityEditor.Animations.AnimatorConditionMode;

namespace Decwest.VRChatROS2
{
    internal sealed partial class RobotFx
    {
        internal const string Key = "VRCROS_Key_", Request = "VRCROS_OSC";
        const string External = "VRCROS_External", Builtin = "VRCROS_Builtin_", Pilot = "VRCROS_Pilot_";
        const string X = Builtin + "X", Z = Builtin + "Z", Yaw = Builtin + "Yaw", Lock = Builtin + "Lock";
        const string Ticks = "VRCROS_Ticks", Direction = "VRCROS_Direction";

        static AnimatorStateTransition Go(AnimatorState from, AnimatorState to, string flag = null, bool on = true)
        {
            var t = from.AddTransition(to);
            t.hasExitTime = false;
            t.duration = 0;
            if (flag != null) t.AddCondition(on ? Mode.If : Mode.IfNot, 0, flag);
            return t;
        }

        static Driver.Parameter Set(string name, float value = 0, bool add = false) =>
            new Driver.Parameter { name = name, value = value,
                type = add ? Driver.ChangeType.Add : Driver.ChangeType.Set };

        // Cross-fade two frozen copies of each axis on the wearer. The incoming state
        // samples the newest target while the outgoing state retains the last sample.
        // Keep the normal synced blend tree for observers and the external OSC tree as-is.
        void SmoothStandalone(AnimatorStateMachine machine, AnimatorState raw, AnimatorState osc,
            BlendTree source)
        {
            AnimatorState Sample(string suffix)
            {
                string sample = source.blendParameter + suffix;
                fx.AddParameter(sample, AnimatorControllerParameterType.Float);
                var tree = UnityEngine.Object.Instantiate(source);
                tree.name = tree.blendParameter = sample;
                AssetDatabase.AddObjectToAsset(tree, fx);
                var state = machine.AddState(sample);
                state.writeDefaultValues = false;
                state.motion = tree;
                var driver = state.AddStateMachineBehaviour<VRCAvatarParameterDriver>();
                driver.localOnly = true;
                driver.parameters = new System.Collections.Generic.List<Driver.Parameter> {
                    new Driver.Parameter { type = Driver.ChangeType.Copy,
                        source = source.blendParameter, name = sample }
                };
                EditorUtility.SetDirty(driver);
                Go(state, osc, External);
                Go(state, raw, Lock, false);
                return state;
            }
            var a = Sample("_A");
            var b = Sample("_B");
            Go(raw, a, Lock).AddCondition(Mode.If, 0, "IsLocal");
            foreach (var t in new[] { Go(a, b, Lock), Go(b, a, Lock) })
            {
                t.hasFixedDuration = true;
                t.duration = .10f;
                t.interruptionSource = TransitionInterruptionSource.Source;
                t.orderedInterruption = true;
            }
        }

        internal void HybridControls()
        {
            // Only the wearer integrates motion. Observers consume the resulting synced pose.
            Parameter(External, true, true);
            if (!fx.parameters.Any(p => p.name == "IsLocal"))
                fx.AddParameter("IsLocal", AnimatorControllerParameterType.Bool);
            fx.AddParameter(Ticks, AnimatorControllerParameterType.Int);
            fx.AddParameter(Direction, AnimatorControllerParameterType.Int);
            var machine = Layer("VRCROS_Hybrid");
            var keys = parameters.parameters.Where(p => p.name.StartsWith(Key))
                .Select(p => p.name.Substring(Key.Length)).ToArray();
            foreach (string k in keys) Parameter(Pilot + k, false, true);
            var clock = new AnimationClip { name = "Tick" };
            // A real curve gives exit-time transitions a stable timeline even on empty FX states.
            var marker = Urdf.Child(root, "VRCROS_Clock");
            AnimationUtility.SetEditorCurve(clock, EditorCurveBinding.FloatCurve(
                marker.name, typeof(Transform), "m_LocalPosition.x"), AnimationCurve.Linear(0, 0, 1, .001f));
            AssetDatabase.CreateAsset(clock, folder + "/Tick.anim");

            AnimatorState State(string label, params Driver.Parameter[] actions)
            {
                var s = machine.AddState(label);
                s.writeDefaultValues = false;
                s.motion = clock;
                if (actions.Length > 0)
                {
                    var driver = s.AddStateMachineBehaviour<VRCAvatarParameterDriver>();
                    driver.localOnly = true;
                    driver.parameters = actions.ToList();
                    EditorUtility.SetDirty(driver);
                }
                return s;
            }
            void Released(AnimatorState from, AnimatorState to)
            {
                var t = Go(from, to);
                foreach (string k in keys) t.AddCondition(Mode.IfNot, 0, Key + k);
            }
            var observer = State("Observer");
            machine.defaultState = observer;
            var clear = keys.Select(k => Set(Pilot + k)).ToArray();
            var reset = State("Reset", clear.Concat(new[] {
                Set(External), Set(X), Set(Z), Set(Yaw), Set(Lock), Set(Ticks)
            }).ToArray());
            Go(observer, reset, "IsLocal");
            var idle = State("Ready");
            Released(reset, idle);

            // Require the external source to release its anchor before handing it control.
            var arm = State("Release OSC", Set(Pilot + "Follow", 1), Set(Lock), Set(X), Set(Z), Set(Yaw));
            var handoff = State("Wait for unlock", Set(Pilot + "Follow"));
            var remote = State("OSC", clear.Concat(new[] { Set(External, 1) }).ToArray());
            Go(arm, reset, Request, false);
            var wait = Go(arm, handoff, Request);
            wait.hasExitTime = true;
            wait.exitTime = .25f;
            Go(handoff, reset, Request, false);
            Go(handoff, remote, "VRCROS_Lock", false);
            Go(remote, reset, Request, false);
            foreach (string k in keys)
            {
                var pulse = State("OSC " + k, Set(Pilot + k, 1));
                Go(remote, pulse, Key + k);
                Go(pulse, reset, Request, false);
                Go(pulse, remote, Key + k, false);
            }

            var done = State("Release buttons", Set(Ticks));
            var anchor = State("Anchor", Set(Lock, 1));
            Released(anchor, idle);
            void Interrupts(AnimatorState s)
            {
                Go(s, arm, Request);
                Go(s, reset, Key + "Follow");
                Go(s, done, Key + "Stop");
            }
            Interrupts(idle);
            Go(done, arm, Request);
            Go(done, reset, Key + "Follow");
            Released(done, idle);
            Go(idle, anchor, Key + "Anchor");

            var dispatch = State("Step");
            Interrupts(dispatch);
            Go(dispatch, done, Lock, false);
            Go(dispatch, done).AddCondition(Mode.Less, 1, Ticks);
            void Move(string key, int direction, int ticks = 50)
            {
                var start = State(key, Set(Direction, direction), Set(Ticks, ticks));
                Go(idle, start, Key + key).AddCondition(Mode.If, 0, Lock);
                Go(start, dispatch, "IsLocal");
            }
            Move("Forward", 0);
            Move("Right", 2);
            Move("Back", 4);
            Move("Left", 6);
            Move("Pass", 0, 200);
            Move("Return", 4, 200);
            Move("TurnLeft", 1, 25);
            Move("TurnRight", 3, 25);

            void Next(AnimatorState step)
            {
                Interrupts(step);
                var tick = Go(step, dispatch);
                tick.hasExitTime = true;
                tick.exitTime = .02f;
            }

            // Yaw is clockwise in half-turns. Wrap before a signed Add would be clamped.
            foreach (int sign in new[] { -1, 1 })
            {
                int code = sign < 0 ? 1 : 3;
                var wrap = State("Wrap " + sign, Set(Yaw, -.99f * sign), Set(Ticks, -1, true));
                var turn = State("Rotate " + sign, Set(Yaw, .01f * sign, true), Set(Ticks, -1, true));
                var edge = Go(dispatch, wrap);
                edge.AddCondition(Mode.Equals, code, Direction);
                edge.AddCondition(sign < 0 ? Mode.Less : Mode.Greater, .995f * sign, Yaw);
                Go(dispatch, turn).AddCondition(Mode.Equals, code, Direction);
                Next(wrap);
                Next(turn);
            }

            // 1 cm per tick in a +/-5 m workspace. Reject a whole tick at either boundary.
            for (int d = 0; d < 8; d++)
            {
                float dx = .002f * Mathf.Sin(d * Mathf.PI / 4);
                float dz = .002f * Mathf.Cos(d * Mathf.PI / 4);
                if (Mathf.Abs(dx) < 1e-6f) dx = 0;
                if (Mathf.Abs(dz) < 1e-6f) dz = 0;
                var step = State("Step " + d, Set(X, dx, true), Set(Z, dz, true), Set(Ticks, -1, true));
                Next(step);
                for (int h = -4; h <= 4; h++)
                {
                    int offset = (d - h + 8) % 8;
                    if (offset % 2 != 0) continue;
                    var t = Go(dispatch, step);
                    t.AddCondition(Mode.Equals, offset, Direction);
                    t.AddCondition(Mode.Greater, h * .25f - .125f, Yaw);
                    t.AddCondition(Mode.Less, h * .25f + .125f, Yaw);
                    if (dx != 0) t.AddCondition(dx > 0 ? Mode.Less : Mode.Greater,
                        Mathf.Sign(dx) * 1.00001f - dx, X);
                    if (dz != 0) t.AddCondition(dz > 0 ? Mode.Less : Mode.Greater,
                        Mathf.Sign(dz) * 1.00001f - dz, Z);
                }
            }
            Go(dispatch, done, "IsLocal");
        }
    }
}
