using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Xml;
using System.Xml.Linq;
using UnityEngine;

namespace Decwest.VRChatROS2
{
    // URDF FLU -> Unity right/up/forward. Angular axes flip with handedness.
    internal static class Urdf
    {
        internal static float Number(string value)
        {
            var result = float.Parse(value, CultureInfo.InvariantCulture);
            if (float.IsNaN(result) || float.IsInfinity(result))
                throw new FormatException("Non-finite URDF value");
            return result;
        }

        internal static float[] Triple(string value)
        {
            var numbers = (value ?? "0 0 0").Split((char[])null,
                StringSplitOptions.RemoveEmptyEntries).Select(Number).ToArray();
            if (numbers.Length != 3) throw new FormatException("Expected a URDF triple");
            return numbers;
        }

        internal static Transform Child(Transform parent, string name)
        {
            var child = new GameObject(name).transform;
            child.SetParent(parent, false);
            return child;
        }

        internal static void Origin(Transform t, XElement origin)
        {
            if (origin == null) return;
            var p = Triple((string)origin.Attribute("xyz"));
            t.localPosition = new Vector3(-p[1], p[2], p[0]);
            var r = Triple((string)origin.Attribute("rpy"));
            t.localRotation = Quaternion.AngleAxis(-r[2] * Mathf.Rad2Deg, Vector3.up)
                            * Quaternion.AngleAxis( r[1] * Mathf.Rad2Deg, Vector3.right)
                            * Quaternion.AngleAxis(-r[0] * Mathf.Rad2Deg, Vector3.forward);
        }

        private static void Visual(Transform link, XElement visual)
        {
            var shape = visual.Element("geometry")?.Elements().Single();
            PrimitiveType type;
            Vector3 size;
            switch (shape?.Name.LocalName)
            {
                case "box":
                    type = PrimitiveType.Cube;
                    var box = Triple((string)shape.Attribute("size"));
                    size = new Vector3(box[1], box[2], box[0]);
                    break;
                case "cylinder":
                    type = PrimitiveType.Cylinder;
                    var d = 2 * Number((string)shape.Attribute("radius"));
                    size = new Vector3(d, Number((string)shape.Attribute("length")) / 2, d);
                    break;
                case "sphere":
                    type = PrimitiveType.Sphere;
                    size = Vector3.one * (2 * Number((string)shape.Attribute("radius")));
                    break;
                default:
                    throw new NotSupportedException("Only box, sphere and cylinder visuals are supported: " + link.name);
            }
            var obj = GameObject.CreatePrimitive(type);
            UnityEngine.Object.DestroyImmediate(obj.GetComponent<Collider>());
            obj.transform.SetParent(link, false);
            obj.transform.localScale = size;
            Origin(obj.transform, visual.Element("origin"));
        }

        internal sealed class CameraSpec
        {
            public Transform Mount;
            public int Targets = RobotInstaller.World;
            public bool Large;
            public float VerticalFov = 60, Near = .05f, Far = 8;
        }

        internal static CameraSpec ReadCamera(XElement robot, Dictionary<string, Transform> links,
            bool configured, bool large)
        {
            if (!configured)
                return new CameraSpec { Mount = links["laser_link"], Large = large };
            var sensors = robot.Elements("gazebo").Elements("sensor")
                .Where(x => (string)x.Attribute("type") == "rgbd_camera").ToArray();
            if (sensors.Length != 1 || sensors[0].Element("pose") != null)
                throw new FormatException("Expected one rgbd_camera. Set its pose via a fixed URDF joint.");
            var sensor = sensors[0];
            var link = (string)sensor.Parent.Attribute("reference");
            if (link == null || !links.TryGetValue(link, out var mount))
                throw new FormatException("Unknown RGB-D reference link: " + link);
            var camera = sensor.Element("camera");
            var image = camera?.Element("image");
            var clip = camera?.Element("clip");
            int w = (int?)image?.Element("width") ?? 0, h = (int?)image?.Element("height") ?? 0;
            if (!((w == 80 && h == 60) || (w == 160 && h == 120)))
                throw new FormatException("Supported RGB-D sizes: 80x60 or 160x120.");
            float hfov = Number((string)camera.Element("horizontal_fov"));
            float near = Number((string)clip?.Element("near")), far = Number((string)clip?.Element("far"));
            if (hfov <= 0 || hfov >= Mathf.PI || near < .05f || far > 8 || far <= near)
                throw new FormatException("Expected 0 < horizontal_fov < pi and 0.05 <= near < far <= 8 m.");
            return new CameraSpec {
                Mount = mount, Large = w == 160,
                VerticalFov = 2 * Mathf.Atan(Mathf.Tan(hfov / 2) * h / w) * Mathf.Rad2Deg,
                Near = near, Far = far
            };
        }

        internal static Transform Import(string file, Transform parent, bool camera, bool configured,
            bool large, out CameraSpec spec)
        {
            var robot = Read(file);
            var links = BuildTree(robot, parent, "base_link");
            foreach (var link in robot.Elements("link"))
                foreach (var visual in link.Elements("visual"))
                    Visual(links[(string)link.Attribute("name")], visual);
            links["base_link"].localPosition = Vector3.up * 0.08f;
            spec = camera ? ReadCamera(robot, links, configured, large) : null;
            return links["laser_link"];
        }

        internal static XElement Read(string file)
        {
            var settings = new XmlReaderSettings { DtdProcessing = DtdProcessing.Prohibit, XmlResolver = null };
            XElement robot;
            using (var reader = XmlReader.Create(file, settings))
                robot = XElement.Load(reader);
            if (robot.Name != "robot" || robot.Descendants().Any(x => x.Name.NamespaceName.Contains("xacro")))
                throw new FormatException("Expand the Xacro to a URDF first.");

            return robot;
        }

        internal static Dictionary<string, Transform> BuildTree(XElement robot, Transform parent, string root)
        {
            var links = robot.Elements("link").ToDictionary(
                x => (string)x.Attribute("name"), x => Child(parent, (string)x.Attribute("name")));
            var attached = new HashSet<Transform>();
            foreach (var joint in robot.Elements("joint"))
            {
                var from = links[(string)joint.Element("parent").Attribute("link")];
                var to = links[(string)joint.Element("child").Attribute("link")];
                if (from == to || from.IsChildOf(to) || !attached.Add(to))
                    throw new FormatException("The joint graph must be a tree.");
                to.SetParent(from, false);
                Origin(to, joint.Element("origin"));
            }
            if (attached.Count != links.Count - 1 || !links.TryGetValue(root, out var top) || top.parent != parent)
                throw new FormatException("Expected a single tree rooted at " + root);
            return links;
        }
    }
}
