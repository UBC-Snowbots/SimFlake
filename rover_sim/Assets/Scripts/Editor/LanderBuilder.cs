using System;
using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// The mock lander for the Equipment Servicing mission (URC 2027 1.d), built into a world by its builder (Warehouse, URC site).
    /// Its shape is the real one's: a hexagonal sheet-metal body on three ladder legs under a pointed roof, measured on two photos (URC
    /// 2022 and 2025; one camera model per photo, one lander, every body corner within 1 px). The scale comes from the rovers' 30 cm
    /// wheels and is good to ~5-10 %; the lamps' 31 mm bezels (22 mm industrial ones are 30) agree. claude/servicing.md has the method.
    /// Seen from outside, going right round it: CONTROLS, leg, FRONT, leg, DRAWER, leg.
    ///   - CONTROLS (as in 2022): six push buttons, seven guarded toggle switches, a knob, the latched hinged door;
    ///   - DRAWER (as in 2025): the name plate with an L-handle and a selector on red bases, the drawer with the cache's nest;
    ///   - FRONT: in 2022 / 2025 it had an antenna, a gauge and a joystick, which the 2027 rules dropped. OUR GUESS: 2027's new tasks go
    ///     here: the two tubular locks and the key, the keyboard panel (the rules' figure), the 1/4-turn valve and the fuel inlet.
    /// Local frame of the returned root: origin on the floor under the FRONT face's middle, that face at z = 0, facing -z; +x = right seen
    /// from the front. Every face has the same kind of frame (<see cref="Face"/>).
    /// </summary>
    public static class LanderBuilder
    {
        /// <summary>The body, m: a hexagon's side (= its corner radius), bottom and top of the walls, the roof's lid (height, corner
        /// radius), the legs' pads (distance from the axis, radius).</summary>
        public const float Side = 0.51f, Bottom = 0.465f, Top = 1.374f, LidY = 1.785f, LidR = 0.102f, PadAt = 0.763f, PadR = 0.15f;
        public const float Sheet = 0.003f, Strip = 0.030f;
        /// <summary>Axis to the middle of a face.</summary>
        public const float Apothem = Side * 0.8660254f;
        public const float KeyboardCentreY = 0.8f;
        // on the FRONT face
        public static readonly Vector2 Lock1 = new Vector2(-0.065f, 1.115f), Lock2 = new Vector2(0.065f, 1.115f);
        public static readonly Vector3 ValveHub = new Vector3(-0.095f, 0.545f, -0.10f);
        /// <summary>The fuel inlet's pipe on the front face, and how far its plug's face stands out.</summary>
        public static readonly Vector3 Inlet = new Vector3(0.125f, 0.560f, 0f);
        public const float InletOut = 0.16f;
        // on the DRAWER and CONTROLS faces (measured)
        public static readonly Vector2 Drawer = new Vector2(0.003f, 0.680f), DrawerHole = new Vector2(0.390f, 0.237f);
        public static readonly Vector2 Door = new Vector2(0.005f, 0.711f), DoorHole = new Vector2(0.360f, 0.262f);
        static readonly Color Ink = new Color(0.08f, 0.08f, 0.08f);

        /// <summary>Where a leg's pad stands in the root's frame (k = 0: front left, 1: front right, 2: back).</summary>
        public static Vector3 Pad(int k) => new Vector3(0, 0, Apothem) + Quaternion.Euler(0, 60 - 120 * k, 0) * new Vector3(0, 0, -PadAt);

        /// <summary>Builds the lander under <paramref name="parent"/>; the key goes under <paramref name="loose"/> (a free body).
        /// <paramref name="ground"/>: the ground's height at a world x, z, for the legs' adjustable feet (null = level floor).</summary>
        public static Transform Build(Transform parent, Transform loose, Vector3 at, float yaw, Func<string, Color, float, float, Material> mat, Func<float, float, float> ground = null)
        {
            var kbPrefab = PropsSetup.EnsureKeyboard();
            var displayPrefab = PropsSetup.EnsureEPaper();
            var (lockPrefab, keyPrefab) = PropsSetup.EnsureLock();
            var root = new GameObject("Mock lander (URC 2022 / 2025 shape, URC 1.d)").transform;
            root.SetParent(parent, false);
            root.localPosition = at; root.localRotation = Quaternion.Euler(0, yaw, 0);

            var white = mat("Lander_White", new Color(0.86f, 0.87f, 0.89f), 0.1f, 0.45f);
            var blue = mat("Lander_Blue", new Color(0.02f, 0.13f, 0.42f), 0.1f, 0.45f);
            var black = mat("Panel_Black", new Color(0.03f, 0.03f, 0.03f), 0.1f, 0.35f);
            var shell = new Shell(root);
            Transform front = Face(root, "FRONT face (2027's tasks)", 0), controls = Face(root, "CONTROLS face", 120), drawer = Face(root, "DRAWER face", -120);
            Body(shell, root, front, controls, drawer, white, blue, black, mat);
            for (int k = 0; k < 3; k++) Leg(shell, Face(root, $"Leg {k + 1}", 60 - 120 * k), root, blue, mat, ground);

            KeyboardPanel(front, kbPrefab, displayPrefab, black);
            Locks(root, front, loose, lockPrefab, keyPrefab);
            Valve(front, mat);
            FuelInletPipe(front, mat);
            Text(front, "THE MARS SOCIETY", 0, 1.275f, 0.032f); Text(front, "University Rover Challenge", 0, 1.228f, 0.026f);
            ControlPanel(shell, controls, black, white, mat);
            HingedDoor(shell, controls, white);
            DrawerSide(shell, drawer, white, black);
            shell.Finish();
            root.gameObject.AddComponent<LanderRos>().topicName = "lander";
            return root;
        }

        /// <summary>A face's frame: origin on the floor under its middle, its surface at z = 0, facing -z, +x = right seen from outside.
        /// <paramref name="turn"/>: 0 = the front, + = round to the left seen from the front.</summary>
        static Transform Face(Transform root, string name, float turn)
        {
            var t = new GameObject(name).transform;
            t.SetParent(root, false);
            t.localRotation = Quaternion.Euler(0, turn, 0);
            t.localPosition = new Vector3(0, 0, Apothem) + t.localRotation * new Vector3(0, 0, -Apothem);
            return t;
        }

        // ---- building blocks -------------------------------------------------------------------------------------------
        /// <summary>Everything fixed that only has to look right, merged into one mesh per material (some 400 pieces); colliders are
        /// plain boxes on their own.</summary>
        sealed class Shell
        {
            readonly Transform root, hulls;
            readonly Dictionary<Material, List<CombineInstance>> parts = new Dictionary<Material, List<CombineInstance>>();
            static Mesh cube, cylinder;
            public Shell(Transform root)
            {
                this.root = root;
                hulls = new GameObject("Shell colliders").transform; hulls.SetParent(root, false);
                Mesh Primitive(PrimitiveType p) { var go = GameObject.CreatePrimitive(p); var m = go.GetComponent<MeshFilter>().sharedMesh; UnityEngine.Object.DestroyImmediate(go); return m; }
                cube = Primitive(PrimitiveType.Cube); cylinder = Primitive(PrimitiveType.Cylinder);       // (the built-in "Cylinder.fbx" has radius 1, not 0.5)
            }
            public void Add(Transform frame, Mesh m, Matrix4x4 trs, Material mat)
            {
                if (!parts.TryGetValue(mat, out var l)) parts[mat] = l = new List<CombineInstance>();
                l.Add(new CombineInstance { mesh = m, transform = root.worldToLocalMatrix * frame.localToWorldMatrix * trs });
            }
            public void Box(Transform frame, Vector3 c, Vector3 size, Material mat, bool collide = true, Quaternion? rot = null)
            {
                if (mat != null) Add(frame, cube, Matrix4x4.TRS(c, rot ?? Quaternion.identity, size), mat);
                if (collide) Hull(frame, c, size, rot);
            }
            public void Hull(Transform frame, Vector3 c, Vector3 size, Quaternion? rot = null)
            {
                var go = new GameObject("box"); go.transform.SetParent(hulls, false);
                go.transform.SetPositionAndRotation(frame.TransformPoint(c), frame.rotation * (rot ?? Quaternion.identity));
                go.AddComponent<BoxCollider>().size = size;
            }
            /// <summary>A round bar from a to b (looks only).</summary>
            public void Rod(Transform frame, Vector3 a, Vector3 b, float radius, Material mat) =>
                Add(frame, cylinder, Matrix4x4.TRS((a + b) / 2, Quaternion.FromToRotation(Vector3.up, b - a), new Vector3(2 * radius, (b - a).magnitude / 2, 2 * radius)), mat);
            /// <summary>The solid between two outlines.</summary>
            public Mesh Prism(Transform frame, Vector3[] a, Vector3[] b, Material mat)
            {
                var m = PropPart.PrismMesh("prism", a, b);
                Add(frame, m, Matrix4x4.identity, mat);
                return m;
            }
            public void Screw(Transform face, float x, float y, Material mat) => Rod(face, new Vector3(x, y, 0), new Vector3(x, y, -0.0015f), 0.0042f, mat);
            public void Finish()
            {
                var g = new GameObject("Shell").transform; g.SetParent(root, false);
                foreach (var kv in parts)
                {
                    var m = new Mesh { name = "lander " + kv.Key.name, indexFormat = UnityEngine.Rendering.IndexFormat.UInt32 };
                    m.CombineMeshes(kv.Value.ToArray(), true, true);
                    m.uv = null; m.uv2 = null; m.tangents = null; m.Optimize();
                    var go = new GameObject(kv.Key.name); go.transform.SetParent(g, false);
                    go.AddComponent<MeshFilter>().sharedMesh = m;
                    go.AddComponent<MeshRenderer>().sharedMaterial = kv.Key;
                }
            }
        }

        static GameObject Cube(Transform p, string n, Vector3 c, Vector3 s, Material m, bool collide = true)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = n; go.transform.SetParent(p, false);
            go.transform.localPosition = c; go.transform.localScale = s;
            go.GetComponent<MeshRenderer>().sharedMaterial = m;
            if (!collide) UnityEngine.Object.DestroyImmediate(go.GetComponent<Collider>());
            return go;
        }

        static TextMesh Label(Transform p, string text, Vector3 pos, float size, Color col)
        {
            var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            var t = new GameObject("Label: " + text.Split('\n')[0]).AddComponent<TextMesh>();
            t.transform.SetParent(p, false);
            t.transform.localPosition = pos;
            t.text = text; t.font = font; t.fontSize = 64; t.characterSize = size; t.anchor = TextAnchor.MiddleCenter;
            t.alignment = TextAlignment.Center; t.color = col;
            t.GetComponent<MeshRenderer>().sharedMaterial = WorldText.Material(font);
            return t;
        }
        /// <summary>A line printed on a face, <paramref name="h"/> m tall.</summary>
        static TextMesh Text(Transform face, string text, float x, float y, float h, float z = -0.0008f, bool bold = false)
        {
            var t = Label(face, text, new Vector3(x, y, z), h / 6.4f, Ink);
            if (bold) t.fontStyle = FontStyle.Bold;
            return t;
        }

        // ---- body ------------------------------------------------------------------------------------------------------
        static Vector3 Corner(int k, float y, float r) => new Vector3(r * Mathf.Sin((30 + 60 * k) * Mathf.Deg2Rad), y, Apothem - r * Mathf.Cos((30 + 60 * k) * Mathf.Deg2Rad));
        static Vector3[] Hexagon(float y, float r) => Enumerable.Range(0, 6).Select(k => Corner(k, y, r)).ToArray();

        static void Body(Shell shell, Transform root, Transform front, Transform controls, Transform drawer, Material white, Material blue, Material black, Func<string, Color, float, float, Material> mat)
        {
            var seam = mat("Lander_Seam", new Color(0.35f, 0.35f, 0.38f), 0.1f, 0.3f);
            for (int k = 0; k < 6; k++)
            {
                var f = new GameObject("face").transform;       // a frame to build in
                f.SetParent(root, false);
                f.localRotation = Quaternion.Euler(0, 60 * k, 0);
                f.localPosition = new Vector3(0, 0, Apothem) + f.localRotation * new Vector3(0, 0, -Apothem);
                var holes = k == 2 ? new[] { Around(Door, DoorHole) } : k == 4 ? new[] { Around(Drawer, DrawerHole) } : new Rect[0];
                SheetWithHoles(shell, f, new Rect(-Side / 2, Bottom, Side, Top - Bottom), white, holes);
                // the blue corner strips (an angle: half on each face), the eave's seam, the screws
                foreach (float s in new[] { -1f, 1f })
                {
                    shell.Box(f, new Vector3(s * (Side / 2 - Strip / 2 + 0.0005f), (Bottom + Top - 0.018f) / 2, -0.001f), new Vector3(Strip, Top - 0.018f - Bottom, 0.002f), blue, false);
                    shell.Screw(f, s * 0.152f, 1.362f, black); shell.Screw(f, s * 0.086f, 1.332f, black);
                }
                shell.Box(f, new Vector3(0, 1.349f, -0.0002f), new Vector3(Side - 2 * Strip, 0.0012f, 0.0006f), seam, false);
                UnityEngine.Object.DestroyImmediate(f.gameObject);
            }
            // floor: a hexagon is three rectangles
            shell.Prism(root, Hexagon(Bottom, Side - 0.002f), Hexagon(Bottom + Sheet, Side - 0.002f), white);
            for (int k = 0; k < 3; k++) shell.Hull(root, new Vector3(0, Bottom + Sheet / 2, Apothem), new Vector3(Side, Sheet, 2 * Apothem), Quaternion.Euler(0, 60 * k, 0));
            // roof: a pointed six-sided hood with a small lid (one convex collider)
            shell.Prism(root, Hexagon(Top, Side + 0.005f), Hexagon(LidY, LidR), white);
            shell.Prism(root, Hexagon(LidY, LidR + 0.004f), Hexagon(LidY + 0.006f, LidR + 0.004f), seam);
            shell.Prism(root, Hexagon(LidY + 0.006f, LidR), Hexagon(LidY + 0.026f, LidR * 0.82f), white);
            var roof = new GameObject("Roof collider").AddComponent<MeshCollider>();
            roof.transform.SetParent(root, false);
            roof.sharedMesh = PropPart.PrismMesh("roof hull", Hexagon(Top, Side), Hexagon(LidY + 0.026f, LidR)); roof.convex = true;
            // the black boxes with a red rim under the corners beside the front (marked HOT in the photos: thrusters)
            var red = mat("Lander_Red", new Color(0.72f, 0.06f, 0.05f), 0.1f, 0.4f);
            foreach (float a in new[] { -90f, -30f, 30f, 90f })
            {
                var q = Quaternion.Euler(0, -a, 0);
                Vector3 c = new Vector3(0, 0, Apothem) + q * new Vector3(0, 0, -0.335f);
                var q45 = q * Quaternion.Euler(0, 45, 0);
                shell.Box(root, c + Vector3.up * (Bottom - 0.020f), new Vector3(0.20f, 0.040f, 0.20f), black, true, q45);
                shell.Box(root, c + Vector3.up * (Bottom - 0.044f), new Vector3(0.206f, 0.008f, 0.206f), red, false, q45);
            }
        }

        static Rect Around(Vector2 c, Vector2 size) => new Rect(c - size / 2, size);

        /// <summary>A flat sheet at z = 0..Sheet with rectangular holes: rows cut at every hole's edges, each row's solid runs a box.</summary>
        static void SheetWithHoles(Shell shell, Transform face, Rect r, Material m, params Rect[] holes)
        {
            var ys = new SortedSet<float> { r.yMin, r.yMax };
            foreach (var h in holes) { ys.Add(h.yMin); ys.Add(h.yMax); }
            var y = new List<float>(ys);
            for (int i = 0; i + 1 < y.Count; i++)
            {
                float mid = (y[i] + y[i + 1]) / 2, x = r.xMin;
                var row = holes.Where(h => mid > h.yMin && mid < h.yMax).OrderBy(h => h.xMin).ToList();
                row.Add(new Rect(r.xMax, 0, 0, 0));
                foreach (var h in row)
                {
                    if (h.xMin > x) shell.Box(face, new Vector3((x + h.xMin) / 2, mid, Sheet / 2), new Vector3(h.xMin - x, y[i + 1] - y[i], Sheet), m);
                    x = h.xMax;
                }
            }
        }

        // ---- legs ------------------------------------------------------------------------------------------------------
        // a side plate's two bands as (distance from the lander's axis, height), measured on the photos' side views of the legs
        static readonly Vector2[] Outer = { new Vector2(0.4417f, 0.935f), new Vector2(0.50f, 0.915f), new Vector2(0.55f, 0.875f), new Vector2(0.60f, 0.82f), new Vector2(0.655f, 0.745f), new Vector2(0.71f, 0.65f),
            new Vector2(0.76f, 0.55f), new Vector2(0.80f, 0.45f), new Vector2(0.835f, 0.32f), new Vector2(0.862f, 0.20f), new Vector2(0.872f, 0.13f) };
        static readonly Vector2[] Inner = { new Vector2(0.4417f, 0.467f), new Vector2(0.50f, 0.435f), new Vector2(0.56f, 0.385f), new Vector2(0.61f, 0.32f), new Vector2(0.65f, 0.245f), new Vector2(0.685f, 0.16f), new Vector2(0.695f, 0.11f) };

        /// <summary>A leg on its face: two blue side plates (an outer and an inner band, joined at the foot) with round rungs between,
        /// two plates on the body, a foot shelf, and a pad on an adjustable post.</summary>
        static void Leg(Shell shell, Transform f, Transform root, Material blue, Func<string, Color, float, float, Material> mat, Func<float, float, float> ground)
        {
            var steel = mat("Lander_Aluminium", new Color(0.78f, 0.79f, 0.80f), 0.3f, 0.5f);
            const float t = 0.006f, band = 0.045f;
            float Wide(float r) => Mathf.Lerp(0.068f, 0.093f, (r - Apothem) / (0.87f - Apothem));
            Vector3 P(Vector2 q, float side, float off = 0) => new Vector3(side * (Wide(q.x) + off), q.y, Apothem - q.x);
            Vector2 In(Vector2[] c, int i, float toward)       // the band's other edge
            {
                Vector2 d = (c[Mathf.Min(i + 1, c.Length - 1)] - c[Mathf.Max(i - 1, 0)]).normalized;
                var q = c[i] + new Vector2(d.y, -d.x) * band * toward;
                return new Vector2(Mathf.Max(q.x, Apothem), q.y);
            }
            foreach (float s in new[] { -1f, 1f })
            {
                void Piece(params Vector2[] o) => shell.Prism(f, o.Select(q => P(q, s)).ToArray(), o.Select(q => P(q, s, t)).ToArray(), blue);
                foreach (var (c, toward) in new[] { (Outer, 1f), (Inner, -1f) })
                {
                    for (int i = 0; i + 1 < c.Length; i++) Piece(c[i], c[i + 1], In(c, i + 1, toward), In(c, i, toward));
                    for (int i = 0; i + 1 < c.Length; i += 2)     // colliders: a straight box over each two steps
                    {
                        int j = Mathf.Min(i + 2, c.Length - 1);
                        Vector3 a = P((c[i] + In(c, i, toward)) / 2, s, t / 2), b = P((c[j] + In(c, j, toward)) / 2, s, t / 2);
                        shell.Hull(f, (a + b) / 2, new Vector3(t, band, (b - a).magnitude), Quaternion.LookRotation(b - a, Vector3.Cross(b - a, Vector3.right)));
                    }
                }
                Piece(new Vector2(0.695f, 0.11f), new Vector2(0.715f, 0.085f), new Vector2(0.850f, 0.085f), new Vector2(0.872f, 0.13f), new Vector2(0.82f, 0.145f), new Vector2(0.74f, 0.145f));
                shell.Hull(f, P(new Vector2(0.78f, 0.115f), s, t / 2), new Vector3(t, 0.06f, 0.17f));
            }
            // rungs: on the outer band at the top, the middle and low, on the inner band twice
            foreach (var (r, y) in new[] { (0.515f, 0.885f), (0.675f, 0.665f), (0.795f, 0.375f), (0.480f, 0.480f), (0.655f, 0.300f) })
            {
                shell.Rod(f, new Vector3(-Wide(r), y, Apothem - r), new Vector3(Wide(r), y, Apothem - r), 0.0095f, steel);
                shell.Hull(f, new Vector3(0, y, Apothem - r), new Vector3(2 * Wide(r), 0.017f, 0.017f));
            }
            shell.Box(f, new Vector3(0, 0.8725f, -0.003f), new Vector3(0.136f, 0.125f, 0.006f), blue);
            shell.Box(f, new Vector3(0, 0.5225f, -0.003f), new Vector3(0.136f, 0.111f, 0.006f), blue);
            float z = Apothem - PadAt;
            shell.Box(f, new Vector3(0, 0.137f, z - 0.015f), new Vector3(2 * Wide(0.78f), 0.008f, 0.16f), blue);
            // the pad on the ground; its post makes up the difference
            float low = 0;
            if (ground != null) { var w = f.TransformPoint(new Vector3(0, 0, z)); low = Mathf.Clamp(ground(w.x, w.z) - root.position.y, -0.25f, 0.04f); }
            shell.Rod(f, new Vector3(0, low + 0.010f, z), new Vector3(0, 0.133f, z), 0.033f, steel);
            shell.Hull(f, new Vector3(0, (low + 0.133f) / 2, z), new Vector3(0.058f, 0.133f - low, 0.058f));
            // the pad itself, a part of its own that settles onto the soil (LanderFoot); it reaches a little below its ground
            var foot = new GameObject(f.name + " foot").transform;
            foot.SetParent(root, false); foot.SetPositionAndRotation(f.TransformPoint(new Vector3(0, low, z)), f.rotation);
            foot.gameObject.AddComponent<LanderFoot>();
            var pad = new Shell(foot);
            pad.Rod(foot, new Vector3(0, 0.010f, 0), new Vector3(0, 0.020f, 0), 0.055f, steel);
            pad.Rod(foot, new Vector3(0, -0.015f, 0), new Vector3(0, 0.010f, 0), PadR * 0.88f, blue);
            for (int i = 0; i < 6; i++)     // the pad's lobes
            {
                var a = Quaternion.Euler(0, 60 * i, 0) * new Vector3(0, 0, PadR * 0.78f);
                pad.Rod(foot, a - Vector3.up * 0.015f, a + Vector3.up * 0.0095f, PadR * 0.22f, blue);
            }
            for (int i = 0; i < 3; i++) pad.Hull(foot, new Vector3(0, 0.003f, 0), new Vector3(0.15f, 0.014f, 0.26f), Quaternion.Euler(0, 60 * i, 0));
            pad.Finish();
        }

        // ---- the DRAWER face (URC 2025) --------------------------------------------------------------------------------
        static void DrawerSide(Shell shell, Transform face, Material white, Material black)
        {
            // the bolted name plate above the drawer
            shell.Box(face, new Vector3(0.005f, 1.034f, -0.001f), new Vector3(0.40f, 0.434f, 0.002f), white);
            foreach (float y in new[] { 0.835f, 1.034f, 1.236f }) foreach (float x in new[] { -0.180f, 0.190f }) shell.Screw(face, x, y, black);
            const float z = -0.0028f;
            Text(face, "THE MARS SOCIETY", 0.005f, 1.202f, 0.036f, z); Text(face, "University Rover Challenge", 0.005f, 1.145f, 0.028f, z);
            Text(face, "ROVER", 0.005f, 1.075f, 0.052f, z, true); Text(face, "CHALLENGE", 0.005f, 1.035f, 0.030f, z, true); Text(face, "SERIES", 0.005f, 0.992f, 0.052f, z, true);
            var red = new Color(0.78f, 0.08f, 0.06f);
            var h = Rotary(face, "handle", RotaryControl.Style.Handle, new Vector3(-0.126f, 0.930f, -0.002f));
            // lies to the right, as in the photo; a quarter turn clockwise points it down
            h.zeroDeg = 90; h.rangeDeg = 90; h.clockwise = true; h.detentStep = 90; h.detentTorque = 0.10f; h.frictionTorque = 0.03f; h.handTorque = 0.4f;
            h.diameter = 36; h.height = 38; h.leverLength = 64; h.mass = 0.03f; h.baseColor = red;
            var s = Rotary(face, "selector", RotaryControl.Style.Selector, new Vector3(0.132f, 0.930f, -0.002f));
            s.zeroDeg = -45; s.rangeDeg = 90; s.clockwise = true; s.detentStep = 45; s.detentTorque = 0.08f; s.frictionTorque = 0.01f; s.handTorque = 0.3f;
            s.diameter = 36; s.height = 22; s.mass = 0.025f; s.baseColor = red; s.tickColor = Ink;
            Text(face, "HANDLE", -0.126f, 0.893f, 0.010f, z); Text(face, "SELECTOR", 0.132f, 0.893f, 0.010f, z);

            var d = new GameObject("Drawer (E4)").transform;
            d.SetParent(face, false); d.localPosition = Drawer;
            d.gameObject.AddComponent<LanderDrawer>();
        }

        static RotaryControl Rotary(Transform face, string name, RotaryControl.Style style, Vector3 at)
        {
            var t = new GameObject(name).transform;
            t.SetParent(face, false); t.localPosition = at;
            var r = t.gameObject.AddComponent<RotaryControl>();
            r.controlName = name; r.style = style;
            return r;
        }

        // ---- the CONTROLS face (URC 2022) ------------------------------------------------------------------------------
        static void ControlPanel(Shell shell, Transform face, Material black, Material white, Func<string, Color, float, float, Material> mat)
        {
            var g = new GameObject("Buttons, switches, knob (layout: photo URC 2022)").transform;
            g.SetParent(face, false);
            Color red = new Color(0.75f, 0.08f, 0.06f), yellow = new Color(0.95f, 0.60f, 0.06f), green = new Color(0.1f, 0.55f, 0.2f);
            float[] xs = { -0.170f, -0.121f, -0.072f, 0.002f, 0.051f, 0.101f };
            var names = new[] { ("button_red", red), ("button_yellow", yellow), ("button_green", green), ("button_red_2", red), ("button_yellow_2", yellow), ("button_green_2", green) };
            for (int i = 0; i < 6; i++)
            {
                var t = new GameObject(names[i].Item1).transform;
                t.SetParent(g, false); t.localPosition = new Vector3(xs[i], 1.028f, 0);
                var b = t.gameObject.AddComponent<PushButton>();
                b.controlName = names[i].Item1; b.capColor = names[i].Item2;
            }
            Text(face, "BUTTONS 1", xs[1], 1.056f, 0.010f); Text(face, "BUTTONS 2", xs[4], 1.056f, 0.010f);
            // seven toggles under red flip-up covers: two threes, and one by itself above the door's left corner
            for (int i = 0; i < 7; i++)
            {
                var t = new GameObject($"switch_{i + 1}").transform;
                t.SetParent(g, false); t.localPosition = i < 6 ? new Vector3(xs[i], 0.958f, 0) : new Vector3(-0.172f, 0.887f, 0);
                var s = t.gameObject.AddComponent<ToggleSwitch>();
                s.controlName = $"switch_{i + 1}"; s.guard = true;
                if (i == 6) s.coverOpen = 78f;      // up, it would meet the cover above it
                Text(face, $"{i + 1}", t.localPosition.x + 0.017f, t.localPosition.y + 0.014f, 0.010f);
            }
            var k = Rotary(g, "knob", RotaryControl.Style.Knob, new Vector3(0.155f, 0.956f, 0));
            k.zeroDeg = -150; k.rangeDeg = 300; k.clockwise = true; k.frictionTorque = 0.02f; k.handTorque = 0.15f;
            k.diameter = 32; k.height = 18; k.mass = 0.02f; k.color = red; k.tickColor = Ink;
            Text(face, "KNOB", 0.155f, 0.928f, 0.010f);
            // the black rectangle right of the single switch (a USB port's cover or a small display: too small to tell)
            shell.Box(face, new Vector3(0.085f, 0.882f, -0.001f), new Vector3(0.048f, 0.028f, 0.002f), black, false);
            Text(face, "THE MARS SOCIETY", 0.005f, 0.487f, 0.030f);
            foreach (float x in new[] { -0.098f, 0.100f }) shell.Screw(face, x, 0.540f, black);
        }

        static void HingedDoor(Shell shell, Transform face, Material white)
        {
            var p = new GameObject("Latched hinged panel (E5)").transform;
            p.SetParent(face, false); p.localPosition = Door;
            p.gameObject.AddComponent<LatchedPanel>();
            // the compartment behind it: back, sides, shelves
            Vector2 s = DoorHole; const float deep = 0.2f, t = 0.003f;
            shell.Box(p, new Vector3(0, 0, deep), new Vector3(s.x, s.y, t), white);
            foreach (float k in new[] { -1f, 1f })
            {
                shell.Box(p, new Vector3(k * s.x / 2, 0, deep / 2 + Sheet), new Vector3(t, s.y, deep), white);
                shell.Box(p, new Vector3(0, k * s.y / 2, deep / 2 + Sheet), new Vector3(s.x, t, deep), white);
            }
            Text(p, "PANEL OPEN", 0, 0, 0.022f, deep - 0.003f);
        }

        // ---- fuel inlet --------------------------------------------------------------------------------------------------
        static void FuelInletPipe(Transform face, Func<string, Color, float, float, Material> mat)
        {
            var g = new GameObject("Fuel inlet (E9)").transform;
            g.SetParent(face, false); g.localPosition = Inlet;
            var steel = mat("Pipe_Galvanised", new Color(0.62f, 0.63f, 0.62f), 0.8f, 0.4f);
            float len = InletOut - CamLock.PlugLen - 0.010f;
            Cube(g, "flange", new Vector3(0, 0, -0.003f), new Vector3(0.085f, 0.085f, 0.006f), steel);
            var pipe = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            pipe.name = "pipe (1-1/2 in, 48.3 mm)"; pipe.transform.SetParent(g, false);
            pipe.transform.localPosition = new Vector3(0, 0, -len / 2);
            pipe.transform.localRotation = Quaternion.Euler(90, 0, 0);
            pipe.transform.localScale = new Vector3(0.0483f, len / 2, 0.0483f);
            pipe.GetComponent<MeshRenderer>().sharedMaterial = steel;
            var f = new GameObject("cam-lock plug").transform;
            f.SetParent(g, false); f.localPosition = new Vector3(0, 0, -InletOut);
            f.localRotation = Quaternion.LookRotation(Vector3.back, Vector3.up);     // out of the lander's front
            f.gameObject.AddComponent<FuelInlet>();
            Text(face, "FUEL INLET", Inlet.x, Inlet.y - 0.072f, 0.012f);
        }

        // ---- keyboard panel (the rules' figure) ------------------------------------------------------------------------------
        /// <summary>The 12 mm black panel: width, thickness, how far it reaches below and above the keyboard's centre.</summary>
        public const float PanelWidth = 0.42f, PanelThickness = 0.012f, PanelBelow = 0.115f, PanelAbove = 0.205f;

        /// <summary>The keyboard panel alone (keyboard + 2 cm tags + e-paper display, /sim/keyboard/*), e.g. on a stand in a task world.
        /// Same local frame as on the lander: the panel's back at z = 0, facing -z, the keyboard centred at KeyboardCentreY.</summary>
        public static KeyboardProp KeyboardPanel(Transform parent, Material black) =>
            KeyboardPanel(parent, PropsSetup.EnsureKeyboard(), PropsSetup.EnsureEPaper(), black);

        static KeyboardProp KeyboardPanel(Transform root, GameObject kbPrefab, GameObject displayPrefab, Material black)
        {
            var g = new GameObject("Keyboard panel (rules 1.d.ii figure)").transform;
            g.SetParent(root, false);
            // a 12 mm black panel on the sheet; the keyboard centred at KeyboardCentreY, the display above (our guess: the rules
            // give neither the mounting nor the display's position)
            const float pw = PanelWidth, pt = PanelThickness, below = PanelBelow, above = PanelAbove;
            Cube(g, "panel (black)", new Vector3(0, KeyboardCentreY + (above - below) * 0.5f, -pt * 0.5f), new Vector3(pw, above + below, pt), black);
            Vector3 face = new Vector3(0, KeyboardCentreY, -pt);
            var kb = (GameObject)PrefabUtility.InstantiatePrefab(kbPrefab, g);
            kb.name = "Keyboard K552 (panel, mounted)";
            kb.transform.localPosition = face + new Vector3(0, 0, -0.0005f);
            kb.transform.localRotation = Quaternion.Euler(-90, 0, 0);   // keys face -z, the keyboard's back edge up
            var kp = kb.GetComponent<KeyboardProp>();
            kp.mounted = true;
            kp.cableLength = 0;
            PrefabUtility.RecordPrefabInstancePropertyModifications(kp);
            kb.AddComponent<KeyboardRos>().topicName = "keyboard";
            // ArUco 4x4_50 tags (2 cm printed squares incl. a 1-cell white border) diagonally off the keyboard's corners, as in the
            // rules' figure: id 1 top-left, 2 bottom-left, 3 bottom-right, 4 top-right (seen from the front)
            float hx = kp.width * 0.0005f + 0.0115f, hy = kp.depth * 0.0005f + 0.0115f;
            foreach (var (id, x, y) in new[] { (1, -hx, hy), (2, -hx, -hy), (3, hx, -hy), (4, hx, hy) })
                Tag(g, id, 0.02f, face + new Vector3(x, y, -0.0002f));
            // the launch-key e-paper display (Waveshare 4.2"), landscape, 2 cm above the top tags, showing what's typed
            var d = (GameObject)PrefabUtility.InstantiatePrefab(displayPrefab, g);
            d.name = "E-paper display Waveshare 4.2 (launch key)";
            var ep = d.GetComponent<EPaperDisplay>();
            float dh = (ep.spec != null ? ep.spec.board.y : 78.5f) * 0.001f;
            d.transform.localPosition = face + new Vector3(0, hy + 0.01f + 0.02f + dh * 0.5f, 0);
            d.transform.localRotation = Quaternion.Euler(-90, 0, 0);   // faces -z, image top up
            ep.keyboard = kp;
            PrefabUtility.RecordPrefabInstancePropertyModifications(ep);
            return kp;
        }

        static void Tag(Transform p, int id, float size, Vector3 at)
        {
            var t = new GameObject($"ArUco {id}").AddComponent<ArucoTag>();
            t.transform.SetParent(p, false);
            t.transform.localPosition = at;
            t.transform.localRotation = Quaternion.Euler(-90, 0, 0);
            t.id = id; t.size = size; t.template = PropsSetup.ArucoPaper;
        }

        // ---- locks + key ---------------------------------------------------------------------------------------------
        static void Locks(Transform root, Transform face, Transform loose, GameObject lockPrefab, GameObject keyPrefab)
        {
            var g = new GameObject("Tubular locks + key (1.d.ii)").transform;
            g.SetParent(face, false);
            var lp = lockPrefab.GetComponent<TubularLock>();
            float bezel = lp.bezelHeight * 0.001f;
            TubularLock first = null;
            int n = 1;
            foreach (var at in new[] { Lock1, Lock2 })
            {
                var go = (GameObject)PrefabUtility.InstantiatePrefab(lockPrefab, g);
                go.name = $"Lock {n} (tubular, 7-pin)";
                // the lock's face stands bezelHeight proud of the sheet; its +z goes into the panel (the lander's +z)
                go.transform.localPosition = new Vector3(at.x, at.y, -bezel);
                go.transform.localRotation = Quaternion.identity;
                var l = go.GetComponent<TubularLock>();
                l.controlName = $"lock_{n}";
                l.mountRoot = root;
                PrefabUtility.RecordPrefabInstancePropertyModifications(l);
                Label(g, $"LOCK {n}", new Vector3(at.x, at.y - 0.034f, -0.0008f), 0.0012f, new Color(0.08f, 0.08f, 0.08f));
                if (first == null) first = l;
                n++;
            }
            // the key starts in lock 1, home, resting on its pins (the lock re-seats it on Start)
            var key = (GameObject)PrefabUtility.InstantiatePrefab(keyPrefab, loose);
            key.name = "Tubular key (ArUco 5 / 6)";
            float rest = (lp.fullDepth - lp.pinStroke) * 0.001f;
            key.transform.SetPositionAndRotation(first.transform.position + first.transform.forward * rest, first.transform.rotation);
            first.startKey = key.GetComponent<TubularKey>();
            PrefabUtility.RecordPrefabInstancePropertyModifications(first);
        }

        // ---- valve ---------------------------------------------------------------------------------------------------
        static void Valve(Transform face, Func<string, Color, float, float, Material> mat)
        {
            var g = new GameObject("Quarter-turn ball valve (PLACEHOLDER: 3/4 in)").transform;
            g.SetParent(face, false);
            var brass = mat("Valve_Brass", new Color(0.78f, 0.6f, 0.3f), 0.85f, 0.5f);
            var pipeMat = mat("Pipe_Galvanised", new Color(0.62f, 0.63f, 0.62f), 0.8f, 0.4f);
            float pz = ValveHub.z + 0.03f;   // pipe centre behind the lever's hub
            // the pipe along the sheet, held off it by two brackets; the valve body (hex ends) at the hub
            var pipe = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            pipe.name = "pipe (3/4 in, 26.7 mm OD)"; pipe.transform.SetParent(g, false);
            pipe.transform.localPosition = new Vector3(ValveHub.x, ValveHub.y, pz);
            pipe.transform.localRotation = Quaternion.Euler(0, 0, 90);
            pipe.transform.localScale = new Vector3(0.0267f, 0.12f, 0.0267f);
            pipe.GetComponent<MeshRenderer>().sharedMaterial = pipeMat;
            foreach (float dx in new[] { -0.095f, 0.095f })
                Cube(g, "bracket", new Vector3(ValveHub.x + dx, ValveHub.y, pz * 0.5f), new Vector3(0.03f, 0.03f, -pz), pipeMat);
            Cube(g, "valve body", new Vector3(ValveHub.x, ValveHub.y, pz), new Vector3(0.075f, 0.042f, 0.042f), brass);
            Cube(g, "stem boss", new Vector3(ValveHub.x, ValveHub.y, (pz + ValveHub.z) * 0.5f), new Vector3(0.018f, 0.018f, pz - ValveHub.z - 0.004f), brass, false);
            var v = Rotary(g, "valve", RotaryControl.Style.Lever, ValveHub);
            // lever up = across the pipe = closed; a quarter turn counter-clockwise (seen from the front) = along the pipe = open
            v.zeroDeg = 0; v.rangeDeg = 90; v.clockwise = false;
            v.frictionTorque = 1.5f; v.breakawayTorque = 2.5f; v.handTorque = 4f;
            v.leverLength = 130; v.mass = 0.07f; v.color = new Color(0.7f, 0.7f, 0.72f); v.gripColor = new Color(0.85f, 0.1f, 0.08f);
            Text(face, "VALVE (1/4 TURN)", ValveHub.x, ValveHub.y - 0.057f, 0.012f);
        }
    }
}
