using System.Collections.Generic;
using UnityEditor;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// The mock lander for the Equipment Servicing mission (URC 2027 1.d), built into a world by its builder (Warehouse now).
    /// The rules give no layout, sizes or photos (only: everything between the ground and 1.5 m), so this is a PLACEHOLDER:
    /// an aluminium-extrusion frame 1.2 x 0.6 x 1.5 m with a front sheet facing the rover that carries
    ///   - centre: the keyboard panel from the rules' figure (K552 vertical, 2 cm tags ids 1-4, the e-paper launch-key display above);
    ///   - left: two tubular cam locks with their 1 cm tags (ids 1-4 each, as the figure), the key in lock 1; below them the
    ///     ¼-turn ball valve on a pipe;
    ///   - right: three push buttons, three toggle switches, a selector knob and a smooth knob.
    ///   - below the keyboard: the drawer with the cache's nest (LanderDrawer); lower right: the latched hinged panel (LatchedPanel);
    ///   - left side: the 1-1/2 in cam-lock fuel inlet (FuelInlet).
    /// The real lander (a photo from URC 2025, claude/servicing.md) is a white hexagonal body on blue legs; this one isn't yet.
    /// Local frame of the returned root: origin on the floor under the front sheet's centre, the sheet's front surface at z = 0,
    /// facing -z; +x = right seen from the front. Sizes and positions: the constants below.
    /// </summary>
    public static class LanderBuilder
    {
        public const float Width = 1.2f, Depth = 0.6f, Height = 1.5f, Sheet = 0.003f;
        public const float KeyboardCentreY = 0.8f;
        public static readonly Vector2 Lock1 = new Vector2(-0.46f, 1.0f), Lock2 = new Vector2(-0.33f, 1.0f);
        public static readonly Vector3 ValveHub = new Vector3(-0.40f, 0.45f, -0.10f);
        /// <summary>Middles of the drawer and the hinged panel on the front, and the fuel inlet's pipe on the left side.</summary>
        public static readonly Vector3 Drawer = new Vector3(0f, 0.42f, 0f), HingedPanel = new Vector3(0.40f, 0.34f, 0f), Inlet = new Vector3(-Width / 2, 0.55f, 0.30f);
        /// <summary>How far the inlet's plug face stands out from the lander's side.</summary>
        public const float InletOut = 0.16f;

        /// <summary>Builds the lander under <paramref name="parent"/>; the key goes under <paramref name="loose"/> (a free body).</summary>
        public static Transform Build(Transform parent, Transform loose, Vector3 at, float yaw, System.Func<string, Color, float, float, Material> mat)
        {
            var kbPrefab = PropsSetup.EnsureKeyboard();
            var displayPrefab = PropsSetup.EnsureEPaper();
            var (lockPrefab, keyPrefab) = PropsSetup.EnsureLock();
            var root = new GameObject("Mock lander (PLACEHOLDER layout, URC 1.d)").transform;
            root.SetParent(parent, false);
            root.localPosition = at; root.localRotation = Quaternion.Euler(0, yaw, 0);

            var alu = mat("Lander_Extrusion", new Color(0.72f, 0.74f, 0.76f), 0.7f, 0.45f);
            var sheet = mat("Lander_Sheet", new Color(0.78f, 0.79f, 0.8f), 0.1f, 0.3f);   // painted aluminium (light grey)
            var black = mat("Panel_Black", new Color(0.03f, 0.03f, 0.03f), 0.1f, 0.35f);
            Frame(root, alu, sheet);
            KeyboardPanel(root, kbPrefab, displayPrefab, black);
            Locks(root, loose, lockPrefab, keyPrefab, black);
            Valve(root, mat);
            Controls(root, black, mat);
            DrawerAndPanel(root, sheet);
            FuelInletPipe(root, sheet, mat);
            var ros = root.gameObject.AddComponent<LanderRos>();
            ros.topicName = "lander";
            Placard(root, "MOCK LANDER - PLACEHOLDER (URC 2027 1.d)\nlayout, sizes and controls are our guesses: the rules give none\n/sim/lander/joint_states, /sim/lander/events, /sim/lander/key_pose",
                new Vector3(0, Height + 0.12f, 0.05f), new Vector2(0.8f, 0.17f), mat);
            return root;
        }

        static GameObject Box(Transform p, string n, Vector3 c, Vector3 s, Material m, bool collide = true)
        {
            var go = GameObject.CreatePrimitive(PrimitiveType.Cube);
            go.name = n; go.transform.SetParent(p, false);
            go.transform.localPosition = c; go.transform.localScale = s;
            go.GetComponent<MeshRenderer>().sharedMaterial = m;
            if (!collide) Object.DestroyImmediate(go.GetComponent<Collider>());
            return go;
        }

        static void Label(Transform p, string text, Vector3 pos, float size, Color col)
        {
            var font = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            var t = new GameObject("Label: " + text.Split('\n')[0]).AddComponent<TextMesh>();
            t.transform.SetParent(p, false);
            t.transform.localPosition = pos;
            t.text = text; t.font = font; t.fontSize = 64; t.characterSize = size; t.anchor = TextAnchor.MiddleCenter;
            t.alignment = TextAlignment.Center; t.color = col;
            t.GetComponent<MeshRenderer>().sharedMaterial = WorldText.Material(font);
        }

        static void Placard(Transform p, string text, Vector3 pos, Vector2 size, System.Func<string, Color, float, float, Material> mat)
        {
            var g = new GameObject("Placard").transform;
            g.SetParent(p, false); g.localPosition = pos;
            Box(g, "board", Vector3.zero, new Vector3(size.x, size.y, 0.006f), mat("Sign_White", new Color(0.92f, 0.92f, 0.9f), 0, 0.3f), false);
            var lines = text.Split('\n');
            int longest = 0; foreach (var l in lines) longest = Mathf.Max(longest, l.Length);
            float lineH = Mathf.Min(size.y * 0.8f / lines.Length, size.x * 0.92f / (longest * 0.55f));
            Label(g, text, new Vector3(0, 0, -0.0035f), lineH / 6.4f, new Color(0.08f, 0.08f, 0.08f));
            Box(g, "post", new Vector3(0, -size.y * 0.5f - 0.04f, 0.01f), new Vector3(0.02f, 0.08f, 0.01f), mat("Lander_Extrusion", Color.white, 0, 0), false);
        }

        // ---- frame ---------------------------------------------------------------------------------------------------
        static void Frame(Transform root, Material alu, Material sheetMat)
        {
            var f = new GameObject("Frame (40 mm extrusion)").transform;
            f.SetParent(root, false);
            const float e = 0.04f;
            float hx = Width * 0.5f - e * 0.5f, z0 = Sheet + e * 0.5f, z1 = Depth - e * 0.5f;
            foreach (float x in new[] { -hx, hx })
                foreach (float z in new[] { z0, z1 })
                    Box(f, "upright", new Vector3(x, Height * 0.5f, z), new Vector3(e, Height, e), alu);
            foreach (float y in new[] { e * 0.5f + 0.06f, Height - e * 0.5f })
            {
                foreach (float z in new[] { z0, z1 }) Box(f, "rail", new Vector3(0, y, z), new Vector3(Width - 2 * e, e, e), alu);
                foreach (float x in new[] { -hx, hx }) Box(f, "rail", new Vector3(x, y, (z0 + z1) * 0.5f), new Vector3(e, e, z1 - z0 - e), alu);
            }
            Box(f, "mid rail (behind the sheet)", new Vector3(0, 0.62f, z0), new Vector3(Width - 2 * e, e, e), alu, false);
            foreach (float x in new[] { -hx, hx })
                foreach (float z in new[] { z0, z1 })
                    Box(f, "foot", new Vector3(x, 0.006f, z), new Vector3(0.08f, 0.012f, 0.08f), alu, false);
            // the front sheet the controls are mounted on, and a top sheet
            // cut out for the drawer and the hinged panel's compartment
            SheetWithHoles(root, "front sheet (aluminium 3 mm)", new Rect(-Width / 2, 0.1f, Width, Height - 0.1f), sheetMat,
                new Rect(Drawer.x - 0.188f, Drawer.y - 0.100f, 0.376f, 0.200f), new Rect(HingedPanel.x - 0.135f, HingedPanel.y - 0.135f, 0.27f, 0.27f));
            Box(root, "top sheet", new Vector3(0, Height + Sheet * 0.5f, Depth * 0.5f), new Vector3(Width, Sheet, Depth), sheetMat);
        }

        /// <summary>A flat sheet at z = 0..Sheet with rectangular holes: rows cut at every hole's edges, each row's solid runs a box.</summary>
        static void SheetWithHoles(Transform root, string name, Rect r, Material m, params Rect[] holes)
        {
            var g = new GameObject(name).transform;
            g.SetParent(root, false);
            var ys = new SortedSet<float> { r.yMin, r.yMax };
            foreach (var h in holes) { ys.Add(h.yMin); ys.Add(h.yMax); }
            var y = new List<float>(ys);
            for (int i = 0; i + 1 < y.Count; i++)
            {
                float mid = (y[i] + y[i + 1]) / 2, x = r.xMin;
                var row = new List<Rect>();
                foreach (var h in holes) if (mid > h.yMin && mid < h.yMax) row.Add(h);
                row.Sort((a, b) => a.xMin.CompareTo(b.xMin));
                row.Add(new Rect(r.xMax, 0, 0, 0));
                foreach (var h in row)
                {
                    if (h.xMin > x) Box(g, "sheet", new Vector3((x + h.xMin) / 2, mid, Sheet / 2), new Vector3(h.xMin - x, y[i + 1] - y[i], Sheet), m);
                    x = h.xMax;
                }
            }
        }

        // ---- drawer, hinged panel, fuel inlet ----------------------------------------------------------------------------------
        static void DrawerAndPanel(Transform root, Material sheet)
        {
            var ink = new Color(0.08f, 0.08f, 0.08f);
            var d = new GameObject("Drawer (E4)").transform;
            d.SetParent(root, false); d.localPosition = Drawer;
            d.gameObject.AddComponent<LanderDrawer>();
            Label(root, "DRAWER", Drawer + new Vector3(0, 0.125f, -0.0008f), 0.0013f, ink);
            var p = new GameObject("Latched hinged panel (E5)").transform;
            p.SetParent(root, false); p.localPosition = HingedPanel;
            var lp = p.gameObject.AddComponent<LatchedPanel>();
            // the compartment behind it: back, sides, top, bottom
            const float s = 0.27f, deep = 0.2f, t = 0.003f;
            Box(p, "compartment back", new Vector3(0, 0, deep), new Vector3(s, s, t), sheet);
            foreach (float k in new[] { -1f, 1f })
            {
                Box(p, "compartment side", new Vector3(k * s / 2, 0, deep / 2 + Sheet), new Vector3(t, s, deep), sheet);
                Box(p, "compartment shelf", new Vector3(0, k * s / 2, deep / 2 + Sheet), new Vector3(s, t, deep), sheet);
            }
            Label(p, "PANEL OPEN", new Vector3(0, 0, deep - 0.003f), 0.0016f, ink);
            Label(root, "PANEL", HingedPanel + new Vector3(0, lp.size.y / 2 + 0.018f, -0.0008f), 0.0013f, ink);
        }

        static void FuelInletPipe(Transform root, Material sheet, System.Func<string, Color, float, float, Material> mat)
        {
            var g = new GameObject("Fuel inlet (E9)").transform;
            g.SetParent(root, false); g.localPosition = Inlet;
            Box(g, "side plate", new Vector3(-0.0015f, 0, 0), new Vector3(0.003f, 0.40f, Depth - 0.08f), sheet);
            var pipe = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            float len = InletOut - CamLock.PlugLen - 0.010f;
            pipe.name = "pipe (1-1/2 in, 48.3 mm)"; pipe.transform.SetParent(g, false);
            pipe.transform.localPosition = new Vector3(-len / 2, 0, 0);
            pipe.transform.localRotation = Quaternion.Euler(0, 0, 90);
            pipe.transform.localScale = new Vector3(0.0483f, len / 2, 0.0483f);
            pipe.GetComponent<MeshRenderer>().sharedMaterial = mat("Pipe_Galvanised", new Color(0.62f, 0.63f, 0.62f), 0.8f, 0.4f);
            var f = new GameObject("cam-lock plug").transform;
            f.SetParent(g, false); f.localPosition = new Vector3(-InletOut, 0, 0);
            f.localRotation = Quaternion.LookRotation(Vector3.left, Vector3.up);     // out of the lander's side
            f.gameObject.AddComponent<FuelInlet>();
            Label(g, "FUEL INLET", new Vector3(-0.004f, 0.11f, 0), 0.0013f, new Color(0.08f, 0.08f, 0.08f));
            g.Find("Label: FUEL INLET").localRotation = Quaternion.Euler(0, 90, 0);
        }

        // ---- keyboard panel (the rules' figure) ------------------------------------------------------------------------------
        /// <summary>The 12 mm black panel: width, thickness, how far it reaches below and above the keyboard's centre.</summary>
        public const float PanelWidth = 0.46f, PanelThickness = 0.012f, PanelBelow = 0.115f, PanelAbove = 0.205f;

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
            Box(g, "panel (black)", new Vector3(0, KeyboardCentreY + (above - below) * 0.5f, -pt * 0.5f), new Vector3(pw, above + below, pt), black);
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
        static void Locks(Transform root, Transform loose, GameObject lockPrefab, GameObject keyPrefab, Material black)
        {
            var g = new GameObject("Tubular locks + key (1.d.ii)").transform;
            g.SetParent(root, false);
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
        static void Valve(Transform root, System.Func<string, Color, float, float, Material> mat)
        {
            var g = new GameObject("Quarter-turn ball valve (PLACEHOLDER: 3/4 in)").transform;
            g.SetParent(root, false);
            var brass = mat("Valve_Brass", new Color(0.78f, 0.6f, 0.3f), 0.85f, 0.5f);
            var pipeMat = mat("Pipe_Galvanised", new Color(0.62f, 0.63f, 0.62f), 0.8f, 0.4f);
            float pz = ValveHub.z + 0.03f;   // pipe centre behind the lever's hub
            // the pipe along the sheet, held off it by two brackets; the valve body (hex ends) at the hub
            var pipe = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
            pipe.name = "pipe (3/4 in, 26.7 mm OD)"; pipe.transform.SetParent(g, false);
            pipe.transform.localPosition = new Vector3(ValveHub.x, ValveHub.y, pz);
            pipe.transform.localRotation = Quaternion.Euler(0, 0, 90);
            pipe.transform.localScale = new Vector3(0.0267f, 0.18f, 0.0267f);
            pipe.GetComponent<MeshRenderer>().sharedMaterial = pipeMat;
            foreach (float dx in new[] { -0.15f, 0.15f })
                Box(g, "bracket", new Vector3(ValveHub.x + dx, ValveHub.y, pz * 0.5f), new Vector3(0.03f, 0.03f, -pz), pipeMat);
            Box(g, "valve body", new Vector3(ValveHub.x, ValveHub.y, pz), new Vector3(0.075f, 0.042f, 0.042f), brass);
            Box(g, "stem boss", new Vector3(ValveHub.x, ValveHub.y, (pz + ValveHub.z) * 0.5f), new Vector3(0.018f, 0.018f, pz - ValveHub.z - 0.004f), brass, false);
            var hub = new GameObject("valve lever").transform;
            hub.SetParent(g, false);
            hub.localPosition = ValveHub;
            var v = hub.gameObject.AddComponent<RotaryControl>();
            v.controlName = "valve"; v.style = RotaryControl.Style.Lever;
            // lever up = across the pipe = closed; a quarter turn counter-clockwise (seen from the front) = along the pipe = open
            v.zeroDeg = 0; v.rangeDeg = 90; v.clockwise = false;
            v.frictionTorque = 1.5f; v.breakawayTorque = 2.5f; v.handTorque = 4f;
            v.leverLength = 130; v.mass = 0.07f; v.color = new Color(0.7f, 0.7f, 0.72f); v.gripColor = new Color(0.85f, 0.1f, 0.08f);
            Label(g, "VALVE (1/4 TURN)", new Vector3(ValveHub.x, ValveHub.y - 0.09f, -0.0008f), 0.0016f, new Color(0.08f, 0.08f, 0.08f));
        }

        // ---- buttons, switches, knobs --------------------------------------------------------------------------------
        static void Controls(Transform root, Material black, System.Func<string, Color, float, float, Material> mat)
        {
            var g = new GameObject("Buttons, switches, knobs (PLACEHOLDERS)").transform;
            g.SetParent(root, false);
            var ink = new Color(0.08f, 0.08f, 0.08f);
            Box(g, "control plate (black)", new Vector3(0.43f, 0.93f, -0.0015f), new Vector3(0.27f, 0.46f, 0.003f), black);
            float face = -0.003f;
            var buttons = new[] { ("button_green", new Color(0.1f, 0.55f, 0.2f)), ("button_red", new Color(0.75f, 0.08f, 0.06f)), ("button_yellow", new Color(0.95f, 0.75f, 0.1f)) };
            for (int i = 0; i < 3; i++)
            {
                var t = new GameObject(buttons[i].Item1).transform;
                t.SetParent(g, false);
                t.localPosition = new Vector3(0.34f + 0.09f * i, 1.08f, face);
                var b = t.gameObject.AddComponent<PushButton>();
                b.controlName = buttons[i].Item1; b.capColor = buttons[i].Item2;
                Label(g, buttons[i].Item1.Replace("button_", "").ToUpper(), new Vector3(t.localPosition.x, 1.08f - 0.028f, face - 0.0005f), 0.0011f, Color.white);
            }
            for (int i = 0; i < 3; i++)
            {
                var t = new GameObject($"switch_{i + 1}").transform;
                t.SetParent(g, false);
                t.localPosition = new Vector3(0.34f + 0.09f * i, 0.94f, face);
                var s = t.gameObject.AddComponent<ToggleSwitch>();
                s.controlName = $"switch_{i + 1}"; s.startOn = false;
                Label(g, $"ON\n\n\nOFF", new Vector3(t.localPosition.x, 0.94f, face - 0.0005f), 0.0009f, Color.white);
            }
            var sel = new GameObject("selector").transform;
            sel.SetParent(g, false);
            sel.localPosition = new Vector3(0.36f, 0.77f, face);
            var sc = sel.gameObject.AddComponent<RotaryControl>();
            sc.controlName = "selector"; sc.style = RotaryControl.Style.Selector;
            sc.zeroDeg = -45; sc.rangeDeg = 90; sc.clockwise = true; sc.detentStep = 45; sc.detentTorque = 0.08f;
            sc.frictionTorque = 0.01f; sc.handTorque = 0.3f; sc.diameter = 36; sc.height = 22; sc.mass = 0.025f;
            Label(g, "SELECTOR", new Vector3(0.36f, 0.77f - 0.042f, face - 0.0005f), 0.0011f, Color.white);
            var knob = new GameObject("knob").transform;
            knob.SetParent(g, false);
            knob.localPosition = new Vector3(0.50f, 0.77f, face);
            var kc = knob.gameObject.AddComponent<RotaryControl>();
            kc.controlName = "knob"; kc.style = RotaryControl.Style.Knob;
            kc.zeroDeg = -150; kc.rangeDeg = 300; kc.clockwise = true; kc.frictionTorque = 0.02f; kc.handTorque = 0.15f;
            kc.diameter = 32; kc.height = 18; kc.mass = 0.02f;
            Label(g, "KNOB", new Vector3(0.50f, 0.77f - 0.042f, face - 0.0005f), 0.0011f, Color.white);
        }
    }
}
