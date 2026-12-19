using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Xml;
using System.Xml.Linq;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

namespace Decwest.VRChatROS2
{
    // Inspect CAD visuals without adding the full-resolution meshes to an avatar.
    public sealed class MeshPreview
    {
        readonly string package;
        readonly string folder;
        readonly Dictionary<string, Material> materials = new Dictionary<string, Material>();
        int serial;

        MeshPreview(string package, string folder)
        {
            this.package = package;
            this.folder = folder;
        }

        [MenuItem("Tools/VRChat ROS 2/Preview mesh URDF in scene")]
        static void Open()
        {
            var file = EditorUtility.OpenFilePanel("Select package/urdf/robot.urdf", "", "urdf");
            if (file.Length == 0) return;
            Selection.activeGameObject = Import(file);
        }

        public static GameObject Import(string file)
        {
            var robot = Urdf.Read(file);
            var children = robot.Elements("joint").Select(j => (string)j.Element("child").Attribute("link")).ToArray();
            var root = robot.Elements("link").Select(l => (string)l.Attribute("name")).Single(n => !children.Contains(n));
            var folder = "Assets/VRChatROS2_Preview_" + Guid.NewGuid().ToString("N").Substring(0, 12);
            if (string.IsNullOrEmpty(AssetDatabase.CreateFolder("Assets", Path.GetFileName(folder))))
                throw new IOException("Cannot create preview assets");
            var top = new GameObject("URDF preview - " + (string)robot.Attribute("name"));
            try
            {
                var links = Urdf.BuildTree(robot, top.transform, root);
                AddVisuals(file, folder, robot, links);
                Undo.RegisterCreatedObjectUndo(top, "Preview mesh URDF");
                return top;
            }
            catch
            {
                UnityEngine.Object.DestroyImmediate(top);
                AssetDatabase.DeleteAsset(folder);
                throw;
            }
        }

        internal static void AddVisuals(string file, string folder, XElement robot,
            Dictionary<string, Transform> links)
        {
            var assets = new MeshPreview(new FileInfo(file).Directory.Parent.FullName, folder);
            foreach (var link in robot.Elements("link"))
                foreach (var visual in link.Elements("visual"))
                    assets.Add(links[(string)link.Attribute("name")], visual, robot);
        }

        // Hybrid drives a rigid model. Batch repeated materials at the zero joint pose,
        // keeping the URDF frame tree available for later sensor mounts.
        internal static void BatchRigid(Transform root, string folder)
        {
            int index = 0;
            foreach (var group in root.GetComponentsInChildren<MeshRenderer>(true)
                .GroupBy(r => r.sharedMaterial).Where(g => g.Count() > 1))
            {
                var parts = group.Select(r => new CombineInstance {
                    mesh = r.GetComponent<MeshFilter>().sharedMesh,
                    transform = root.worldToLocalMatrix * r.transform.localToWorldMatrix
                }).ToArray();
                var mesh = new Mesh { indexFormat = IndexFormat.UInt32, name = group.Key.name };
                mesh.CombineMeshes(parts);
                AssetDatabase.CreateAsset(mesh, folder + "/batch" + index++ + ".asset");
                var body = Urdf.Child(root, "Visual_" + mesh.name);
                body.gameObject.AddComponent<MeshFilter>().sharedMesh = mesh;
                body.gameObject.AddComponent<MeshRenderer>().sharedMaterial = group.Key;
                foreach (var part in group) UnityEngine.Object.DestroyImmediate(part.gameObject);
            }
        }

        string Resolve(string uri)
        {
            string prefix = "package://" + Path.GetFileName(package) + "/";
            if (uri == null || !uri.StartsWith(prefix, StringComparison.Ordinal))
                throw new FormatException("Expected " + prefix + " in " + uri);
            var parts = uri.Substring(prefix.Length).Split('/');
            string file = package;
            foreach (var part in parts)
            {
                if (part == "." || part == ".." || part.Length == 0 ||
                    part.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0)
                    throw new FormatException("Invalid package path");
                file = Path.Combine(file, part);
                if ((File.GetAttributes(file) & FileAttributes.ReparsePoint) != 0)
                    throw new FormatException("Linked files are not supported");
            }
            return file;
        }

        void Add(Transform link, XElement visual, XElement robot)
        {
            var xml = visual.Element("geometry")?.Element("mesh");
            if (xml == null) throw new NotSupportedException("Mesh preview requires mesh visuals");
            var file = Resolve((string)xml.Attribute("filename"));
            var s = Urdf.Triple((string)xml.Attribute("scale") ?? "1 1 1");
            if (s.Any(v => v <= 0)) throw new FormatException("Expected positive scale");
            var t = Urdf.Child(link, (string)visual.Attribute("name") ?? Path.GetFileNameWithoutExtension(file));
            Urdf.Origin(t, visual.Element("origin"));
            var scale = new Vector3(s[0], s[1], s[2]);
            Mesh mesh;
            switch (Path.GetExtension(file).ToLowerInvariant())
            {
                case ".stl": mesh = Stl(file, scale); break;
                case ".dae": mesh = Panel(file, scale); break;
                default: throw new NotSupportedException(file);
            }
            mesh.name = t.name;
            AssetDatabase.CreateAsset(mesh, folder + "/mesh" + serial++ + ".asset");
            t.gameObject.AddComponent<MeshFilter>().sharedMesh = mesh;
            t.gameObject.AddComponent<MeshRenderer>().sharedMaterial = MaterialFor(visual.Element("material"), robot);
        }

        Material MaterialFor(XElement reference, XElement robot)
        {
            if (reference == null) throw new FormatException("Missing mesh material");
            string name = (string)reference.Attribute("name");
            if (materials.TryGetValue(name, out var shared)) return shared;
            var source = robot.Descendants("material").First(m => (string)m.Attribute("name") == name && m.HasElements);
            var texture = source.Element("texture");
            var mat = new Material(Shader.Find(texture == null ? "Standard" : "Unlit/Texture")) { name = name };
            if (texture != null)
            {
                var path = Resolve((string)texture.Attribute("filename"));
                var tex = new Texture2D(2, 2, TextureFormat.RGBA32, false);
                if (!tex.LoadImage(File.ReadAllBytes(path))) throw new FormatException("Cannot load texture");
                AssetDatabase.CreateAsset(tex, folder + "/texture" + serial++ + ".asset");
                mat.mainTexture = tex;
            }
            else
            {
                var c = ((string)source.Element("color").Attribute("rgba")).Split((char[])null,
                    StringSplitOptions.RemoveEmptyEntries).Select(Urdf.Number).ToArray();
                if (c.Length != 4 || c[3] != 1 || c.Any(v => v < 0 || v > 1))
                    throw new FormatException("Expected opaque RGBA");
                mat.color = new Color(c[0], c[1], c[2], c[3]);
            }
            AssetDatabase.CreateAsset(mat, folder + "/material" + serial++ + ".mat");
            materials.Add(name, mat);
            return mat;
        }

        static Vector3 Vertex(float x, float y, float z, Vector3 scale)
        {
            return new Vector3(-y * scale.y, z * scale.z, x * scale.x);
        }

        static Mesh Triangles(Vector3[] vertices, Vector2[] uv = null)
        {
            var indices = new int[vertices.Length];
            for (int i = 0; i < indices.Length; i += 3)
            {
                // Reflecting the coordinate frame reverses winding.
                indices[i] = i;
                indices[i + 1] = i + 2;
                indices[i + 2] = i + 1;
            }
            var mesh = new Mesh { indexFormat = IndexFormat.UInt32, vertices = vertices };
            if (uv != null) mesh.uv = uv;
            mesh.triangles = indices;
            mesh.RecalculateNormals();
            return mesh;
        }

        static Mesh Stl(string file, Vector3 scale)
        {
            using (var reader = new BinaryReader(File.OpenRead(file)))
            {
                reader.BaseStream.Position = 80;
                uint count = reader.ReadUInt32();
                if (count == 0 || count > 2000000 || reader.BaseStream.Length != 84 + count * 50L)
                    throw new FormatException("Expected binary STL up to 2 million triangles");
                var v = new Vector3[count * 3];
                for (int i = 0; i < v.Length; i += 3)
                {
                    reader.BaseStream.Seek(12, SeekOrigin.Current);
                    for (int j = 0; j < 3; j++)
                        v[i+j] = Vertex(reader.ReadSingle(), reader.ReadSingle(), reader.ReadSingle(), scale);
                    reader.ReadUInt16();
                }
                return Triangles(v);
            }
        }

        // Static, untransformed Z-up COLLADA panel with packed POSITION and TEXCOORD.
        static Mesh Panel(string file, Vector3 scale)
        {
            XElement root;
            using (var r = XmlReader.Create(file, new XmlReaderSettings { XmlResolver = null }))
                root = XElement.Load(r);
            XNamespace ns = root.Name.Namespace;
            var geometry = root.Descendants(ns + "mesh").Single();
            var triangles = geometry.Elements(ns + "triangles").Single();
            var node = root.Descendants(ns + "node").Single();
            if ((string)root.Descendants(ns + "up_axis").Single() != "Z_UP" ||
                (float)root.Descendants(ns + "unit").Single().Attribute("meter") != 1 ||
                node.Elements().Any(e => e.Name != ns + "instance_geometry"))
                throw new NotSupportedException("Expected an untransformed Z_UP panel in metres");
            XElement Input(string kind) => triangles.Elements(ns + "input").Single(e =>
                (string)e.Attribute("semantic") == kind);
            float[] Values(XElement input, int stride)
            {
                var source = geometry.Elements(ns + "source").Single(e =>
                    "#" + (string)e.Attribute("id") == (string)input.Attribute("source"));
                if ((int)source.Descendants(ns + "accessor").Single().Attribute("stride") != stride)
                    throw new FormatException("Unsupported COLLADA accessor");
                return source.Element(ns + "float_array").Value.Split((char[])null,
                    StringSplitOptions.RemoveEmptyEntries).Select(Urdf.Number).ToArray();
            }
            var pos = Values(geometry.Element(ns + "vertices").Elements(ns + "input").Single(), 3);
            var tex = Values(Input("TEXCOORD"), 2);
            var ids = triangles.Element(ns + "p").Value.Split((char[])null,
                StringSplitOptions.RemoveEmptyEntries).Select(int.Parse).ToArray();
            if ((int)Input("VERTEX").Attribute("offset") != 0 || (int)Input("TEXCOORD").Attribute("offset") != 1 ||
                ids.Length != 6 * (int)triangles.Attribute("count") || triangles.Elements(ns + "input").Count() != 2)
                throw new FormatException("Expected paired vertex and UV indices");
            var vertices = new Vector3[ids.Length / 2];
            var uv = new Vector2[vertices.Length];
            for (int i = 0; i < vertices.Length; i++)
            {
                int k = ids[i*2]*3, j = ids[i*2+1]*2;
                vertices[i] = Vertex(pos[k], pos[k+1], pos[k+2], scale);
                uv[i] = new Vector2(tex[j], tex[j+1]);
            }
            return Triangles(vertices, uv);
        }
    }
}
