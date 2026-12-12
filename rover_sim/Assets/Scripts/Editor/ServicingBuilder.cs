using System;
using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.EditorTools
{
    /// <summary>
    /// The Equipment Servicing course objects that aren't on the lander (URC 2027 1.d.ii, claude/servicing.md), shared by the
    /// Warehouse and the URC site: the sample tube in its rack beside the open cache, and the fuel tank with its hose on the ground.
    /// The props build themselves at run time; this places them and tells the lander's <see cref="LanderRos"/> about them.
    /// </summary>
    public static class ServicingBuilder
    {
        public delegate Material Mat(string name, Color c, float metallic, float smooth);
        public const float DrumR = 0.292f, DrumH = 0.88f, OutletY = 0.10f, HoseLength = 7.62f;

        static Transform Group(Transform parent, string name, Vector3 world, Quaternion rot)
        {
            var t = new GameObject(name).transform;
            t.SetParent(parent, false); t.SetPositionAndRotation(world, rot);
            return t;
        }

        static GameObject Prim(PrimitiveType type, Transform p, string n, Vector3 at, Vector3 scale, Material m, Vector3 euler = default, bool collide = true)
        {
            var go = GameObject.CreatePrimitive(type);
            go.name = n; go.transform.SetParent(p, false);
            go.transform.localPosition = at; go.transform.localEulerAngles = euler; go.transform.localScale = scale;
            go.GetComponent<MeshRenderer>().sharedMaterial = m;
            if (!collide) UnityEngine.Object.DestroyImmediate(go.GetComponent<Collider>());
            return go;
        }

        /// <summary>The tube standing in a wooden rack and the cache beside it, lid open, its lock toward -z of <paramref name="rot"/>.
        /// <paramref name="ground"/> = the ground's height at a world x, z.</summary>
        public static Transform SampleStation(Transform parent, Vector3 at, Quaternion rot, Func<float, float, float> ground, Mat mat)
        {
            var g = Group(parent, "Sample tube + cache container (E2, E3)", at, rot);
            Vector3 On(float x) { var p = g.TransformPoint(new Vector3(x, 0, 0)); p.y = ground(p.x, p.z); return p; }
            var wood = mat("TableTop", new Color(0.55f, 0.45f, 0.33f), 0, 0.15f);
            var rack = Group(g, "Tube rack", On(-0.2f), rot);
            // a block with a square hole (four pieces): 20 mm across for the 16 mm tube
            const float W = 0.10f, D = 0.08f, H = 0.055f, h = 0.010f, floor = 0.010f;
            Prim(PrimitiveType.Cube, rack, "rack floor", new Vector3(0, floor / 2 - 0.01f, 0), new Vector3(W, floor + 0.02f, D), wood);
            float bx = (W / 2 - h) / 2, bz = (D / 2 - h) / 2, y = (floor + H) / 2, hh = H - floor;
            foreach (float s in new[] { -1f, 1f })
            {
                Prim(PrimitiveType.Cube, rack, "rack side", new Vector3(s * (h + bx), y, 0), new Vector3(bx * 2, hh, D), wood);
                Prim(PrimitiveType.Cube, rack, "rack side", new Vector3(0, y, s * (h + bz)), new Vector3(2 * h, hh, bz * 2), wood);
            }
            Group(g, "Sample tube (16 x 100 mm)", rack.TransformPoint(new Vector3(0, floor + 0.001f, 0)), rot).gameObject.AddComponent<SampleTube>();
            Group(g, "Cache container (URC 2022 size; lid and lock PLACEHOLDER)", On(0.15f) + Vector3.up * 0.002f, rot).gameObject.AddComponent<CacheContainer>();
            return g;
        }

        /// <summary>A 55 gal drum <paramref name="away"/> m left of the inlet (PLACEHOLDER: the rules don't say what the tank is) and the 25 ft
        /// hose: out from the drum away from the lander, round, and back to end in front of the lander's left leg, pointing at it.</summary>
        public static Transform TankAndHose(Transform parent, Transform lander, float away, Func<float, float, float> ground, Mat mat)
        {
            var g = Group(parent, "Fuel tank + hose (E9)", lander.position, lander.rotation);
            Vector3 On(float x, float z, float up = 0) { var p = lander.TransformPoint(new Vector3(x, 0, z)); p.y = ground(p.x, p.z) + up; return p; }
            var red = mat("FuelDrumRed", new Color(0.62f, 0.08f, 0.06f), 0.3f, 0.45f);
            var steel = mat("Lander_Steel", new Color(0.66f, 0.67f, 0.68f), 0.8f, 0.55f);
            float ix = LanderBuilder.Inlet.x, dx = ix - away, dz = LanderBuilder.Inlet.z;
            var drum = Group(g, "Fuel tank (PLACEHOLDER: 55 gal steel drum)", On(dx, dz), lander.rotation);
            Prim(PrimitiveType.Cylinder, drum, "drum (584 x 880 mm)", new Vector3(0, DrumH / 2, 0), new Vector3(2 * DrumR, DrumH / 2, 2 * DrumR), red);
            foreach (float y in new[] { 0.29f, 0.59f })
                Prim(PrimitiveType.Cylinder, drum, "rolling hoop", new Vector3(0, y, 0), new Vector3(2 * DrumR + 0.02f, 0.012f, 2 * DrumR + 0.02f), red, default, false);
            Prim(PrimitiveType.Cylinder, drum, "bung", new Vector3(0.15f, DrumH + 0.008f, 0.1f), new Vector3(0.06f, 0.008f, 0.06f), steel, default, false);
            // the outlet faces the rover's side (-z)
            Prim(PrimitiveType.Cylinder, drum, "outlet nipple (1-1/2 in)", new Vector3(0, OutletY, -DrumR - 0.03f), new Vector3(0.048f, 0.045f, 0.048f), steel, new Vector3(90, 0, 0), false);

            var hose = Group(g, "Fuel hose (DEWALT DXWP69646: 1-1/2 in x 25 ft lay-flat)", drum.position, lander.rotation);
            const float lie = FuelHose.Solid / 2 + 0.002f, turn = 0.45f;
            var w = new List<Vector3> { drum.TransformPoint(new Vector3(0, OutletY, -DrumR - 0.06f)) };
            float z0 = dz - DrumR - 0.06f, xEnd = dx + 2 * turn + 0.25f, zEnd = dz - 0.55f, off = OutletY;
            w.Add(On(dx, z0 - 0.35f, lie));
            // straight out, a half turn, and back: the straights are as long as the hose needs to end at zEnd
            float arc = Mathf.PI * turn, used = Mathf.Sqrt(0.35f * 0.35f + off * off);
            float slack = (xEnd - dx) - 2 * turn;
            float zFar = z0 - 0.35f - (HoseLength - CamLock.CouplerLen - used - arc - slack * 0.1f - (zEnd - (z0 - 0.35f))) / 2;
            for (float z = z0 - 0.45f; z > zFar; z -= 0.1f) w.Add(On(dx, z, lie));
            for (int i = 0; i <= 16; i++)
            {
                float a = Mathf.PI * i / 16;
                w.Add(On(dx + turn - turn * Mathf.Cos(a), zFar - turn * Mathf.Sin(a), lie));
            }
            for (float z = zFar + 0.1f; z < zEnd + 1f; z += 0.1f)
                w.Add(On(Mathf.Lerp(dx + 2 * turn, xEnd, Mathf.SmoothStep(0, 1, (z - zFar) / (zEnd - zFar))), z, lie));
            var f = hose.gameObject.AddComponent<FuelHose>();
            f.length = HoseLength - CamLock.CouplerLen;
            f.path = new Vector3[w.Count];
            for (int i = 0; i < w.Count; i++) f.path[i] = hose.InverseTransformPoint(w[i]);
            return g;
        }

        /// <summary>Have the lander's ground truth (/sim/lander/*) report these objects too.</summary>
        public static void Report(Transform lander, params Transform[] also) => lander.GetComponent<LanderRos>().also = also;
    }
}
