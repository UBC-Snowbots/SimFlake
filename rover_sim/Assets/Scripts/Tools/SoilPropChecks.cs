using System.Collections;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

// Objects that lie in the soil (SoilProp; claude/arm-soil-plan.md, phase 4), on every soil round the lander:
//   --servicing-only soilrest   each prop set down and dropped: at rest and asleep, where you see the ground, a dent where it lay
//   --servicing-only soilpick   the arm picks the hammer up by its shank, the fingertips 15-25 mm in the soil (needs --servicing-rig arm)
public partial class ServicingTestRunner
{
    static readonly string[] PickSoils = { "Mdrs_WashSand", "Mdrs_BentoniteCrust", "Mdrs_Hardpack" };

    static float AsItWas(float x, float z)
    {
        if (!(SoilWorld.Instance.FindBase(x, z) is SoilTerrain t)) return float.NaN;
        t.Roughness(x, z, out float a, out float b); return t.BaseHeight(x, z) + SoilNoise.Relief(x, z, a, b);
    }

    /// <summary>Corners of all its hulls, in the world.</summary>
    static IEnumerable<Vector3> Corners(Rigidbody b)
    {
        foreach (var c in b.GetComponentsInChildren<Collider>())
        {
            if (c.isTrigger || c.attachedRigidbody != b) continue;
            if (c is MeshCollider m) foreach (var v in m.sharedMesh.vertices) yield return c.transform.TransformPoint(v);
            else if (c is BoxCollider x) for (int i = 0; i < 8; i++) yield return c.transform.TransformPoint(x.center + Vector3.Scale(x.size / 2, new Vector3((i & 1) * 2 - 1, (i & 2) - 1, (i & 4) / 2 - 1)));
        }
    }

    /// <summary>How deep its deepest corner is under the ground as it was, and how far its lowest one is over it (m).</summary>
    static (float deep, float over) Lies(Rigidbody b)
    {
        float deep = float.MinValue; foreach (var v in Corners(b)) deep = Mathf.Max(deep, AsItWas(v.x, v.z) - v.y);
        return (deep, -deep);
    }

    static float DentAt(Vector3 p, float r)
    {
        var f = SoilWorld.Instance.Field; float lo = 0;
        for (float x = -r; x <= r; x += f.cell / 2) for (float z = -r; z <= r; z += f.cell / 2)
            if (x * x + z * z <= r * r) lo = Mathf.Min(lo, f.PeekHeight(p.x + x, p.z + z) - AsItWas(p.x + x, p.z + z));
        return -lo;
    }

    static void PutAt(Rigidbody b, Vector3 p, Quaternion r)
    {
        b.velocity = b.angularVelocity = Vector3.zero; b.transform.SetPositionAndRotation(p, r); b.position = p; b.rotation = r;
        foreach (var o in b.GetComponentsInChildren<Rigidbody>()) { o.position = o.transform.position; o.rotation = o.transform.rotation; o.velocity = o.angularVelocity = Vector3.zero; }     // (the cache's lid and lock)
        Physics.SyncTransforms(); b.WakeUp();
    }

    IEnumerator SoilRest()
    {
        var spots = SoilSpots(); var src = HammerItem.Make("Hammer (to copy)", open + Vector3.up * 3, Quaternion.identity); src.gameObject.SetActive(false);
        long ticks = SoilProp.Ticks, awake = SoilProp.AwakeSteps;
        foreach (var kv in spots)
        {
            Vector3 p = kv.Value.p;
            // a hammer lying, one dropped from 1 m, a tube lying, a key, a cache: apart from each other
            var put = new List<(string what, Rigidbody b, float r)>();
            Rigidbody Copy(GameObject of, string n) { var go = Instantiate(of); go.name = n; go.SetActive(true); foreach (var x in go.GetComponents<HammerRos>()) DestroyImmediate(x); foreach (var j in go.GetComponents<Joint>()) DestroyImmediate(j); return go.GetComponent<Rigidbody>(); }
            Vector3 At(float x, float z, float up) => new Vector3(p.x + x, AsItWas(p.x + x, p.z + z) + up, p.z + z);
            var hl = Copy(src.gameObject, "hammer set down"); PutAt(hl, At(-0.5f, -0.5f, RockPickHammer.LyingHeight + 0.01f), RockPickHammer.Lying(25)); put.Add(("hammer, set down", hl, 0.05f));
            var hd = Copy(src.gameObject, "hammer dropped"); PutAt(hd, At(0.5f, -0.5f, 1f), RockPickHammer.Lying(60) * Quaternion.Euler(25, 0, 15)); put.Add(("hammer, dropped 1 m", hd, 0.05f));
            T New<T>(string n) where T : Component => new GameObject(n).AddComponent<T>();       // (they build themselves: a copy would have every part twice)
            var tb = New<SampleTube>("tube").Body; PutAt(tb, At(-0.5f, 0.4f, 0.03f), Quaternion.Euler(90, 20, 0)); put.Add(("tube", tb, 0.03f));
            var kb = New<TubularKey>("key").Body; PutAt(kb, At(0f, 0.4f, 0.03f), Quaternion.Euler(0, 40, 90)); put.Add(("key", kb, 0.03f));
            var cb = New<CacheContainer>("cache").Body; PutAt(cb, At(0.5f, 0.4f, 0.02f), Quaternion.Euler(0, 15, 0)); put.Add(("cache", cb, 0.1f));
            var start = put.ToDictionary(x => x.b, x => x.b.position);
            var slept = new Dictionary<Rigidbody, float>(); float t0 = Time.fixedTime; float most = 0;
            while (Time.fixedTime - t0 < 6)
            {
                yield return new WaitForFixedUpdate();
                foreach (var (w, b, r) in put) { if (b.IsSleeping()) { if (!slept.ContainsKey(b)) slept[b] = Time.fixedTime - t0; } else slept.Remove(b); }
            }
            foreach (var (w, b, r) in put)
            {
                var sp = b.GetComponent<SoilProp>(); var (deep, _) = Lies(b);
                // how far it went from where it was put, and how steep it is there: a slope may take it along
                Vector3 went = Vector3.ProjectOnPlane(b.position - start[b], Vector3.up); float e = 0.15f, sx = start[b].x, sz = start[b].z;
                float steep = Mathf.Atan(new Vector2(AsItWas(sx + e, sz) - AsItWas(sx - e, sz), AsItWas(sx, sz + e) - AsItWas(sx, sz - e)).magnitude / (2 * e)) * Mathf.Rad2Deg;
                if (sp == null) { Check(SoilProp.On == false, $"{kv.Key}, {w}: no SoilProp on it; went {F(went.magnitude)} m on {F(steep)} deg, asleep {b.IsSleeping()}"); continue; }
                if (steep > 25 && went.magnitude > 0.15f) { Info($"{kv.Key}, {w}: slid {F(went.magnitude)} m down {F(steep)} deg, {Mm(deep)} in the ground you see"); continue; }       // (steeper than its friction holds)
                Check(slept.ContainsKey(b) && (went.magnitude < (w.Contains("dropped") ? 1.5f : 0.15f) || steep > 15), $"{kv.Key}, {w}: went {F(went.magnitude)} m on {F(steep)} deg, {(slept.TryGetValue(b, out float ts) ? $"asleep after {F(ts)} s" : $"AWAKE after 6 s ({F(b.velocity.magnitude * 1000)} mm/s, {F(b.angularVelocity.magnitude)} rad/s)")}, {sp.Updates} updates of its ground, {F(b.mass * 1000)} g");
                if (w == "cache")
                {
                    // bedded in: its floor at the middle height of the ground under it, the bumps (a few mm on sand, 1 cm on talus) make room
                    float mean = 0; int n = 0;
                    for (float x = -0.4f; x <= 0.41f; x += 0.1f) for (float z = -0.4f; z <= 0.41f; z += 0.1f)
                    { var q = b.transform.TransformPoint(x * CacheContainer.W, 0, z * CacheContainer.D); mean += AsItWas(q.x, q.z) - q.y; n++; }
                    mean /= n;
                    Check(Mathf.Abs(mean) < 0.005f && deep < 0.015f, $"{kv.Key}, {w}: its floor lies {Mm(mean)} under the middle of the ground you see, its deepest corner {Mm(deep)} (pressed with {F(sp.Load)} N, it carries {F(sp.Carries)} N)");
                    most = Mathf.Max(most, Mathf.Abs(mean)); continue;
                }
                Check(deep > -0.002f && deep < (w.Contains("dropped") ? 0.02f : 0.005f), $"{kv.Key}, {w}: lies {Mm(deep)} in the ground you see (soil: {Mm(sp.Depth)}; pressed with {F(sp.Load)} N, it carries {F(sp.Carries)} N)");
                most = Mathf.Max(most, deep);
            }
            var mark = new GameObject("spot").transform; mark.position = p; var look = FindObjectOfType<SoilRenderer>(); if (look != null) look.target = mark;
            yield return Shot("soilrest_" + kv.Key, mark, new Vector3(0.2f, 0.9f, -1.1f), new Vector3(0, 0, -0.05f));
            yield return Shot("soilrest_hammer_" + kv.Key, hl.transform, hl.transform.InverseTransformVector(new Vector3(0.1f, 0.3f, -0.35f)), hl.GetComponent<RockPickHammer>().ComputedCentreOfMass);
            // away with them: what did they leave?
            var where = put.Select(x => (x.what, x.b.worldCenterOfMass, x.r, Lies(x.b).deep)).ToArray();
            foreach (var (w, b, r) in put) Destroy(b.gameObject);
            yield return new WaitForSeconds(0.5f);
            foreach (var (w, c, r, deep) in where) Info($"{kv.Key}, {w}: left a dent {Mm(DentAt(c, r))} deep");
            yield return Shot("soilrest_dents_" + kv.Key, mark, new Vector3(0.2f, 0.9f, -1.1f), new Vector3(0, 0, -0.05f));
            Destroy(mark.gameObject);
            yield return new WaitForFixedUpdate();
        }
        Info($"a thing that moves on the soil took {F((SoilProp.Ticks - ticks) * 1000.0f / System.Diagnostics.Stopwatch.Frequency / Mathf.Max(1, SoilProp.AwakeSteps - awake))} ms per physics step, asleep next to nothing");

        // close together: each one's ground carries only itself. A tube let down into a cache, a key beside it, a hammer across its front
        {
            Vector3 p1 = spots.Last(x => x.Key.Contains("Sand")).Value.p; if (spots.TryGetValue("Mdrs_WashSand", out var ws)) p1 = ws.p;
            Rigidbody Made<T>(string n) where T : Component { var go = new GameObject(n); go.AddComponent<T>(); return go.GetComponent<Rigidbody>(); }
            var box = Made<CacheContainer>("cache (group)"); PutAt(box, new Vector3(p1.x, AsItWas(p1.x, p1.z) + 0.01f, p1.z), Quaternion.identity);
            yield return new WaitForSeconds(2);
            Vector3 was0 = box.position; var q0 = box.rotation; float shove = 0, load = 0; var bp = box.GetComponent<SoilProp>();
            var tu = Made<SampleTube>("tube (group)"); PutAt(tu, box.transform.TransformPoint(0, 0.12f, 0), box.rotation);
            var ke = Made<TubularKey>("key (group)"); Vector3 kp = p1 + new Vector3(0.16f, 0, 0); PutAt(ke, new Vector3(kp.x, AsItWas(kp.x, kp.z) + 0.03f, kp.z), Quaternion.Euler(0, 40, 90));
            for (int i = 0; i < 800; i++) { yield return new WaitForFixedUpdate(); if (i > 60) { shove = Mathf.Max(shove, (box.position - was0).magnitude); if (bp != null) load = Mathf.Max(load, bp.Load); } }
            float turn = Quaternion.Angle(q0, box.rotation); bool upright = Vector3.Angle(tu.transform.up, box.transform.up) < 5;
            Check(shove < 0.003f && turn < 1f && load < 40 && upright && box.velocity.magnitude < 0.002f && ke.velocity.magnitude < 0.002f,      // (the tube rattles in its foam, with or without soil: TODO)
                $"close together: a tube dropped into the cache, a key beside it: the cache moved {Mm(shove)}, {F(turn)} deg, pressed with {F(load)} N at most; tube in it {upright}; asleep: {string.Join(", ", new[] { box, tu, ke }.Select(b => $"{b.name} {(b.IsSleeping() ? "yes" : $"NO ({F(b.velocity.magnitude * 1000)} mm/s, {F(b.angularVelocity.magnitude)} rad/s)")}"))}");
            foreach (var b in new[] { box, tu, ke }) Destroy(b.gameObject);
            yield return new WaitForFixedUpdate();
        }

        // the soil switched off, to other qualities and on again under a hammer that lies there (F9)
        var hs = Instantiate(src.gameObject); hs.SetActive(true); foreach (var x in hs.GetComponents<HammerRos>()) DestroyImmediate(x);
        var hb = hs.GetComponent<Rigidbody>(); Vector3 at0 = spots.First().Value.p; PutAt(hb, new Vector3(at0.x, AsItWas(at0.x, at0.z) + RockPickHammer.LyingHeight + 0.01f, at0.z), RockPickHammer.Lying(0));
        yield return new WaitForSeconds(3);
        var sw = SoilWorld.Instance; var was = sw.quality; Vector3 from = hb.worldCenterOfMass; string log = ""; float worst = 0, fast = 0;
        foreach (var q in new[] { SoilQuality.Off, SoilQuality.Low, SoilQuality.Ultra, SoilQuality.Off, was })
        {
            sw.SetQuality(q);
            for (int i = 0; i < 400; i++) { yield return new WaitForFixedUpdate(); fast = Mathf.Max(fast, hb.velocity.magnitude); }
            float moved = (hb.worldCenterOfMass - from).magnitude; worst = Mathf.Max(worst, moved); log += $" {q} {Mm(moved)}{(hb.IsSleeping() ? "" : " AWAKE")},";
        }
        Check(worst < 0.05f && fast < 1.5f && hb.IsSleeping(), $"soil quality switched under a hammer that lies there: it moved{log} at most {F(fast)} m/s");
        Destroy(hs);
    }

    IEnumerator SoilPick()
    {
        var spots = SoilSpots(); var src = HammerItem.Make("Hammer (to copy)", open + Vector3.up * 3, Quaternion.identity); src.gameObject.SetActive(false); var w = SoilWorld.Instance;
        foreach (string soil in PickSoils)
        {
            if (!spots.TryGetValue(soil, out var spot)) { Info(soil + ": none of it here"); continue; }
            Vector3 p = spot.p; var go = Instantiate(src.gameObject); go.name = "Hammer (picked up)"; go.SetActive(true);
            foreach (var r in go.GetComponents<HammerRos>()) DestroyImmediate(r);
            var h = go.GetComponent<RockPickHammer>(); const float up = 0.19f;        // m up the handle: the shank, near its centre of mass
            PutAt(h.Body, new Vector3(p.x, AsItWas(p.x, p.z) + RockPickHammer.LyingHeight + 0.01f, p.z), RockPickHammer.Lying(0));
            yield return rig == null ? null : rig.Wait(0.01f);
            for (int i = 0; i < 400; i++) yield return new WaitForFixedUpdate();
            var sp = h.GetComponent<SoilProp>();
            Check(h.Body.IsSleeping() && h.OnGround && !h.Lifted, $"{soil}: the hammer lies there, asleep ({h.Body.IsSleeping()}), {Mm(Lies(h.Body).deep)} in");
            // pads either side of the shank, closing across it
            Vector3 Grip() => h.transform.TransformPoint(0, up, 0);
            Vector3 g = Grip(); float ground = AsItWas(g.x, g.z); Vector3 across = Vector3.ProjectOnPlane(h.transform.right, Vector3.up).normalized;
            var down = Quaternion.LookRotation(Vector3.down, Vector3.Cross(Vector3.down, across));
            yield return NewRig(g + Vector3.up * 0.12f, down, 0.06f, false, Vector3.ProjectOnPlane(h.transform.up, Vector3.up).normalized);
            const float tipIn = 0.020f; float palm = ground - tipIn + TipAhead;
            yield return rig.MoveTo(new Vector3(g.x, palm, g.z), down, 0.05f, () => rig.PeakForce > 110);
            float inBy = ground - (rig.PalmPos.y - TipAhead), took = rig.PeakForce;
            var mark = new GameObject("spot").transform; mark.position = g; var look = FindObjectOfType<SoilRenderer>(); if (look != null) look.target = mark;
            yield return Shot("soilpick_in_" + soil, mark, new Vector3(0.35f, 0.25f, -0.3f), Vector3.zero);
            yield return rig.Close();
            Vector3 held = rig.InPalm(Grip()); float sq = rig.Squeeze, gap = rig.Gap; Quaternion turn = Quaternion.Inverse(rig.PalmRot) * h.transform.rotation; Vector3 from = h.Body.worldCenterOfMass;
            yield return Shot("soilpick_closed_" + soil, mark, new Vector3(0.35f, 0.25f, -0.3f), Vector3.zero);
            float liftedAt = float.NaN; float y0 = rig.PalmPos.y; rig.OnStep = () => { if (float.IsNaN(liftedAt) && h.Lifted) liftedAt = rig.PalmPos.y - y0; };
            rig.ResetPeaks();
            yield return rig.MoveBy(Vector3.up * 0.2f, 0.08f);
            rig.OnStep = null;
            yield return Shot("soilpick_up_" + soil, mark, new Vector3(0.45f, 0.4f, -0.5f), new Vector3(0, 0.1f, 0));
            yield return rig.Wait(1f);
            float slip = (rig.InPalm(Grip()) - held).magnitude, tilt = Quaternion.Angle(turn, Quaternion.Inverse(rig.PalmRot) * h.transform.rotation), rose = h.Body.worldCenterOfMass.y - from.y;
            Check(rose > 0.17f && slip < 0.008f, $"{soil}: tips {Mm(inBy)} in ({F(took)} N), closed on the shank ({Mm(gap)} apart, {F(sq)} N a finger), lifted {Mm(rose)}, slipped {Mm(slip)}, turned {F(tilt)} deg, {Load}");
            Check(h.Lifted && !h.OnGround, $"{soil}: Lifted says so (from {Mm(liftedAt)} up on), on the ground: {h.OnGround}");
            float dent = DentAt(from, 0.12f);
            Check(soil.Contains("Hardpack") || dent > 0.004f, $"{soil}: a dent stays, {Mm(dent)} deep");
            // put it down again: it falls from 5 cm
            yield return rig.MoveBy(Vector3.down * 0.15f, 0.15f);
            yield return rig.OpenBy(0.02f); yield return rig.MoveBy(Vector3.up * 0.15f, 0.2f);
            yield return rig.Wait(2f);
            Check(!h.Lifted && h.OnGround && h.Body.velocity.magnitude < 0.005f, $"{soil}: let go from 5 cm it lies again ({Mm(Lies(h.Body).deep)} in, asleep {h.Body.IsSleeping()}), not lifted");
            yield return Shot("soilpick_down_" + soil, mark, new Vector3(0.35f, 0.25f, -0.3f), Vector3.zero);
            rig.Destroy(); rig = null; Destroy(go); Destroy(mark.gameObject);
            yield return new WaitForFixedUpdate();
        }
    }
}
