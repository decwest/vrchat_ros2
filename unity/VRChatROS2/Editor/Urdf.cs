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
        private static float Number(string value)
        {
            var result = float.Parse(value, CultureInfo.InvariantCulture);
            if (float.IsNaN(result) || float.IsInfinity(result))
                throw new FormatException("Non-finite URDF value");
            return result;
        }

        private static float[] Triple(string value)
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

        private static void Origin(Transform t, XElement origin)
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

        internal static Transform Import(string file, Transform parent)
        {
            var settings = new XmlReaderSettings { DtdProcessing = DtdProcessing.Prohibit, XmlResolver = null };
            XElement robot;
            using (var reader = XmlReader.Create(file, settings))
                robot = XElement.Load(reader);
            if (robot.Name != "robot" || robot.Descendants().Any(x => x.Name.NamespaceName.Contains("xacro")))
                throw new FormatException("Expand the Xacro to a URDF first.");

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
            if (attached.Count != links.Count - 1 || links["base_link"].parent != parent)
                throw new FormatException("Expected a single tree rooted at base_link.");
            foreach (var link in robot.Elements("link"))
                foreach (var visual in link.Elements("visual"))
                    Visual(links[(string)link.Attribute("name")], visual);
            // The sample base_link sits on the wheel axle.
            links["base_link"].localPosition = Vector3.up * 0.08f;
            return links["laser_link"];
        }
    }
}
