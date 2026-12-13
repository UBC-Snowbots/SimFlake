using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using UnityEngine;

/// <summary>
/// <c>--lander-test &lt;dir&gt;</c> (with <c>--world Warehouse</c>; works in -batchmode -nographics, pictures need graphics). Checks the
/// mock lander's interactables through physics:
///   1. locks + key (the well-defined task, 1.d.ii): the key starts in lock 1 resting on its pins; it won't turn unless pushed
///      home; pushed and turned it reaches the end (clockwise); turned it can't be pulled out; back home it pulls out; a "hand"
///      brings it to lock 2 misaligned (nib off the notch, off the axis: refused, the tip stops on the face) and aligned
///      (captured); pushed home and turned, lock 2 reads Turned; released at home it rests on the pins, still in;
///   2. push buttons: press / release, the force where the contact closes (quasi-static ramp);
///   3. toggle switches: a push flips each, it stays, a second push flips it back;
///   4. selector: the detent holds against a small torque, settles on a detent;
///   5. knob: turns, stays where it's left, stops at both ends (also checks the joints' twist sign);
///   6. valve: doesn't move below breakaway, opens with a hand's torque, stays open, closes.
/// Log lines start with [LanderTest]; exit code 1 if a check fails. Pictures: <c>lander_*.jpg</c>.
/// </summary>
[DefaultExecutionOrder(-30)]
public class LanderTestRunner : MonoBehaviour
{
    static string Arg(string n) { var a = Environment.GetCommandLineArgs(); int i = Array.IndexOf(a, n); return i >= 0 && i + 1 < a.Length ? a[i + 1] : null; }
    static string F(float v) => v.ToString("0.###", CultureInfo.InvariantCulture);

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void Boot()
    {
        if (Arg("--lander-test") == null) return;
        TitleScreen.DeferIfTitle(() => new GameObject("Lander Test Runner").AddComponent<LanderTestRunner>());
    }

    readonly List<string> failures = new List<string>();
    string dir;

    void Check(bool ok, string what)
    {
        Debug.Log($"[LanderTest] {(ok ? "ok  " : "FAIL")} {what}");
        if (!ok) failures.Add(what);
    }

    IEnumerator Steps(int n) { var w = new WaitForFixedUpdate(); for (int i = 0; i < n; i++) yield return w; }
    static int S(float seconds) => Mathf.CeilToInt(seconds / Time.fixedDeltaTime);

    /// <summary>Do <paramref name="each"/> every physics step for <paramref name="seconds"/>.</summary>
    IEnumerator Hold(float seconds, Action each)
    {
        var w = new WaitForFixedUpdate();
        int n = S(seconds);
        for (int i = 0; i < n; i++) { each(); yield return w; }
    }

    T Control<T>(string name) where T : MonoBehaviour, IPropControl
        => FindObjectsOfType<T>().FirstOrDefault(c => c.ControlName == name);

    IEnumerator Start()
    {
        while (TitleScreen.PendingRover >= 0 || TitleScreen.PendingConfig >= 0) yield return null;
        dir = Arg("--lander-test");
        Directory.CreateDirectory(dir);
        yield return Steps(S(1f));   // settle
        var l1 = Control<TubularLock>("lock_1");
        var l2 = Control<TubularLock>("lock_2");
        var key = FindObjectOfType<TubularKey>();
        if (l1 == null || l2 == null || key == null) { Debug.LogError("[LanderTest] no locks / key in the scene"); Application.Quit(1); yield break; }
        yield return Pictures(l1, l2, key, "start");

        // ---- 1. locks + key ----------------------------------------------------------------------------------------------
        Debug.Log($"[LanderTest] key: mass {F(key.Mass * 1000)} g, centre of mass {V(key.Body.centerOfMass * 1000)} mm, {key.Colliders.Length} colliders");
        Check(key.Mass > 0.008f && key.Mass < 0.02f, $"key mass {F(key.Mass * 1000)} g (a tubular key: ~10-15 g)");
        float rest = l1.fullDepth - l1.pinStroke;
        Check(l1.Key == key && l2.Key == null, $"the key starts in lock 1 ({l1.ControlState}), lock 2 empty ({l2.ControlState})");
        Check(Mathf.Abs(l1.DepthMm - rest) < 0.4f && !l1.PinsSet, $"resting on the pins: {F(l1.DepthMm)} mm deep (rest {F(rest)}), pins not set");

        // turn without pushing it home: blocked by the pins
        yield return Hold(0.4f, () => key.Turn(key.HandTorque));
        key.ReleaseTurn();
        Check(l1.AngleDeg < 3f, $"not pushed home: doesn't turn ({F(l1.AngleDeg)} deg)");
        // pushed home and turned
        float maxDepth = 0;
        yield return Hold(0.2f, () => { key.Press(3f, 0); maxDepth = Mathf.Max(maxDepth, l1.DepthMm); });
        Check(l1.PinsSet, $"pushed with 3 N: pins set ({F(l1.DepthMm)} mm, full {F(l1.fullDepth)}; deepest {F(maxDepth)})");
        float t0 = Time.time, turnedAt = -1;
        yield return Hold(1.0f, () => { key.Press(3f, 0); key.Turn(key.HandTorque); if (turnedAt < 0 && l1.Turned) turnedAt = Time.time - t0; });
        key.ReleaseTurn(); key.ReleasePress();
        float side = Vector3.Dot(key.NibDir, l1.transform.right);
        Check(l1.Turned && turnedAt >= 0, $"pushed and turned ({F(key.HandTorque)} N m): turned to {F(l1.AngleDeg)} deg in {F(turnedAt)} s");
        Check(side > 0.95f, $"clockwise seen from the front: the nib points right ({F(side)})");
        yield return Steps(S(0.3f));
        Check(l1.Turned, $"stays turned when let go ({F(l1.AngleDeg)} deg)");
        // turned: the nib is behind the face
        yield return Hold(0.4f, () => key.Press(-3f, 0));
        key.ReleasePress();
        Check(l1.Key == key && l1.DepthMm > l1.fullDepth - 0.6f, $"turned: a 3 N pull doesn't get it out ({F(l1.DepthMm)} mm)");
        // overturn: the stop
        yield return Hold(0.3f, () => { key.Press(3f, 0); key.Turn(key.HandTorque); });
        Check(l1.AngleDeg < l1.turnAngle + 3f, $"stops at the end ({F(l1.AngleDeg)} deg, end {F(l1.turnAngle)})");
        // back home and out
        yield return Hold(1.0f, () => { key.Press(3f, 0); key.Turn(-key.HandTorque); });
        key.ReleaseTurn(); key.ReleasePress();
        Check(l1.AtHome && l1.AngleDeg < 2f, $"turned back home ({F(l1.AngleDeg)} deg)");
        var trace = new System.Text.StringBuilder();
        float shallowest = 99;
        for (int i = 0; i < S(0.4f); i++) { shallowest = Mathf.Min(shallowest, l1.DepthMm); if (i % 4 == 0) trace.Append($" {F(l1.DepthMm)}"); yield return new WaitForFixedUpdate(); }
        Debug.Log($"[LanderTest] released at home, depth every 20 ms (mm):{trace}; pins {F(l1.pinSpringRest)}-{F(l1.pinSpringFull)} N, bore friction {F(l1.boreFriction)} N");
        Check(l1.Key == key && l1.DepthMm > 2f && l1.DepthMm <= rest + 0.05f, $"let go at home: the pins push it out past rest and it coasts to {F(l1.DepthMm)} mm (rest {F(rest)}), still in");
        float outAt = -1; t0 = Time.time;
        yield return Hold(0.6f, () => { if (l1.Key == key) key.Press(-1.5f, 0); else if (outAt < 0) outAt = Time.time - t0; });
        key.ReleasePress();
        Check(l1.Key == null && key.InLock == null, $"pulled with 1.5 N at home: out in {F(outAt)} s");

        // a hand: a kinematic body the key hangs from on a stiff joint (like a gripper holding it), moved toward lock 2
        var hand = new GameObject("test hand").AddComponent<Rigidbody>();
        hand.isKinematic = true;
        Vector3 Ahead(TubularLock l, float mm, Vector2 lateralMm, float nibDeg, float tiltDeg)
            => l.transform.TransformPoint(new Vector3(lateralMm.x, lateralMm.y, -mm) * 0.001f);
        Quaternion Rot(TubularLock l, float nibDeg, float tiltDeg)
            => l.transform.rotation * Quaternion.AngleAxis(tiltDeg, Vector3.right) * Quaternion.AngleAxis(-nibDeg, Vector3.forward);
        ConfigurableJoint grip = null;
        void Grab(Vector3 p, Quaternion r)
        {
            if (grip != null) Destroy(grip);
            key.transform.SetPositionAndRotation(p, r); key.Body.position = p; key.Body.rotation = r;
            key.Body.velocity = Vector3.zero; key.Body.angularVelocity = Vector3.zero;
            hand.transform.SetPositionAndRotation(p, r); hand.position = p; hand.rotation = r;
            grip = key.gameObject.AddComponent<ConfigurableJoint>();
            grip.connectedBody = hand;
            grip.xMotion = grip.yMotion = grip.zMotion = ConfigurableJointMotion.Free;
            grip.angularXMotion = grip.angularYMotion = grip.angularZMotion = ConfigurableJointMotion.Free;
            // a firm but compliant grip: ~2000 N/m, ~2 N m/rad (fingers on a key)
            var lin = new JointDrive { positionSpring = 2000, positionDamper = 20, maximumForce = 40 };
            grip.xDrive = grip.yDrive = grip.zDrive = lin;
            grip.rotationDriveMode = RotationDriveMode.Slerp;
            grip.slerpDrive = new JointDrive { positionSpring = 2, positionDamper = 0.02f, maximumForce = 5 };
        }
        void Let() { if (grip != null) Destroy(grip); grip = null; }
        IEnumerator Approach(TubularLock l, Vector2 lateral, float nib, float tilt, float seconds, float overMm)
        {
            Vector3 from = Ahead(l, 15, lateral, nib, tilt), to = Ahead(l, -overMm, lateral, nib, tilt);
            Grab(from, Rot(l, nib, tilt));
            int n = S(seconds);
            for (int i = 0; i <= n; i++) { hand.MovePosition(Vector3.Lerp(from, to, (float)i / n)); yield return new WaitForFixedUpdate(); }
        }
        // refused: nib 30 deg off the notch; 2 mm off the axis
        foreach (var (what, lat, nib) in new[] { ("nib 30 deg off the notch", Vector2.zero, 30f), ("2 mm off the axis", new Vector2(2, 0), 0f) })
        {
            float deepest = -99;
            yield return Approach(l2, lat, nib, 0, 0.6f, 3);
            for (int i = 0; i < S(0.2f); i++) { deepest = Mathf.Max(deepest, l2.transform.InverseTransformPoint(key.Tip).z * 1000); yield return new WaitForFixedUpdate(); }
            float tipZ = l2.transform.InverseTransformPoint(key.Tip).z * 1000;
            Check(l2.Key == null && tipZ < 1.0f, $"{what}: refused, the tip stops on the face ({F(tipZ)} mm)");
        }
        // aligned, a little off within the chamfer: captured
        yield return Approach(l2, new Vector2(0.3f, -0.2f), 3f, 1f, 0.8f, 4);
        Check(l2.Key == key, $"aligned (0.36 mm off, nib 3 deg, tilt 1 deg): captured by lock 2 ({l2.ControlState}, {F(l2.DepthMm)} mm)");
        Let();
        yield return Hold(1.2f, () => { key.Press(3f, 0); key.Turn(key.HandTorque); });
        key.ReleaseTurn(); key.ReleasePress();
        yield return Steps(S(0.3f));
        Check(l2.Turned, $"lock 2 turned: the task's success ({F(l2.AngleDeg)} deg, {l2.ControlState})");
        yield return Pictures(l1, l2, key, "turned");
        Destroy(hand.gameObject);

        // ---- 2. push buttons ----------------------------------------------------------------------------------------------
        foreach (var b in FindObjectsOfType<PushButton>().OrderBy(x => x.ControlName))
        {
            int before = b.Presses;
            float deepest = 0;
            yield return Hold(0.3f, () => { b.Press(8f, 0.01f); deepest = Mathf.Max(deepest, b.TravelMm); });
            bool down = b.Down;
            b.ReleasePress();
            yield return Steps(S(0.3f));
            Check(down && b.Presses == before + 1 && !b.Down && b.TravelMm < 0.3f, $"{b.ControlName}: pressed with 8 N ({F(deepest)} mm, travel {F(b.travel)}), released ({F(b.TravelMm)} mm)");
        }
        var gb = Control<PushButton>("button_green");
        if (gb != null)
        {
            float f = 0, at = -1;
            yield return Hold(3f, () => { f += 3f * Time.fixedDeltaTime; gb.Press(f, 0); if (at < 0 && gb.Down) at = f; });
            gb.ReleasePress();
            float expect = gb.forceTop + (gb.forceBottom - gb.forceTop) * gb.actuation / gb.travel;
            Check(at > 0 && Mathf.Abs(at - expect) < gb.friction + 0.15f, $"{gb.ControlName}: contact closes at {F(at)} N on a slow push (spring {F(expect)} N + friction {F(gb.friction)})");
            yield return Steps(S(0.3f));
        }

        // ---- 3. toggle switches -------------------------------------------------------------------------------------------
        foreach (var s in FindObjectsOfType<ToggleSwitch>().OrderBy(x => x.ControlName))
        {
            bool start = s.On;
            if (s.guard)
            {
                yield return Hold(0.2f, () => s.Press(s.HandForce, 0));
                s.ReleasePress();
                yield return Steps(S(0.2f));
                bool held = s.On == start;
                yield return Hold(0.3f, () => s.PushCover(0.03f));
                yield return Steps(S(0.3f));
                Check(held && s.CoverDeg > s.coverOpen - 5f, $"{s.ControlName}: shut, its cover keeps it {s.ControlState} against {F(s.HandForce)} N; flipped up it stays up ({F(s.CoverDeg)} deg)");
            }
            yield return Hold(0.15f, () => s.Press(s.HandForce, 0));
            s.ReleasePress();
            yield return Steps(S(0.3f));
            bool flipped = s.On != start;
            float a = s.AngleDeg;
            yield return Hold(0.15f, () => s.Press(s.HandForce, 0));
            s.ReleasePress();
            yield return Steps(S(0.3f));
            Check(flipped && Mathf.Abs(Mathf.Abs(a) - s.throwDeg) < 1.5f && s.On == start, $"{s.ControlName}: a {F(s.HandForce)} N push flips it ({(start ? "on" : "off")} -> {(flipped ? (start ? "off" : "on") : "unchanged")}), it rests at {F(a)} deg, a second push flips it back ({s.ControlState})");
            if (s.guard)
            {
                yield return Hold(0.15f, () => s.Press(s.HandForce, 0));
                s.ReleasePress();
                yield return Steps(S(0.2f));
                bool on = s.On;
                yield return Hold(0.5f, () => { if (s.CoverDeg > 1f) s.PushCover(-0.09f); });
                yield return Steps(S(0.3f));
                Check(on && !s.On && s.CoverDeg < 2f, $"{s.ControlName}: its cover shut on it switches it off ({s.ControlState}, cover {F(s.CoverDeg)} deg)");
            }
        }

        // ---- 4. selector ----------------------------------------------------------------------------------------------
        var sel = Control<RotaryControl>("selector");
        if (sel != null)
        {
            yield return Hold(0.4f, () => sel.Turn(sel.detentTorque * 0.5f));
            sel.ReleaseTurn();
            yield return Steps(S(0.2f));
            Check(sel.Detent == 0 && sel.Position < 10f, $"selector: half the detent torque doesn't move it off position 0 ({F(sel.Position)} deg)");
            int moved = 0;
            yield return Hold(1.0f, () => { if (sel.Detent < 1) sel.Turn(sel.HandTorque); else { sel.ReleaseTurn(); moved++; } });
            sel.ReleaseTurn();
            yield return Steps(S(0.4f));
            float off = Mathf.Abs(sel.Position - sel.Detent * sel.detentStep);
            Check(sel.Detent >= 1 && off < 2f, $"selector: turned and let go, it settles on detent {sel.Detent} ({F(sel.Position)} deg, {F(off)} off)");
        }

        // ---- 5. knob ----------------------------------------------------------------------------------------------------
        foreach (var rc in FindObjectsOfType<RotaryControl>())
            Debug.Log($"[LanderTest] {rc.ControlName}: at {F(rc.Position)} deg, start {F(rc.startDeg)} ({rc.ControlState})");
        var knob = Control<RotaryControl>("knob");
        if (knob != null)
        {
            Check(Mathf.Abs(knob.Position - knob.startDeg) < 2f, $"knob: starts where it was built to ({F(knob.Position)} deg)");
            float p0 = knob.Position;
            yield return Hold(0.3f, () => knob.Turn(-knob.HandTorque));
            knob.ReleaseTurn();
            Check(knob.Position > -2f, $"knob: stops at 0 turning back ({F(knob.Position)} deg)");
            yield return Hold(0.25f, () => knob.Turn(knob.HandTorque));
            knob.ReleaseTurn();
            float mid = knob.Position;
            yield return Steps(S(0.4f));
            Check(mid > p0 + 20 && Mathf.Abs(knob.Position - mid) < 15f, $"knob: turns (the joint's twist sign is right) to {F(mid)} deg and stays near it ({F(knob.Position)})");
            yield return Hold(2.5f, () => knob.Turn(knob.HandTorque));
            knob.ReleaseTurn();
            Check(Mathf.Abs(knob.Position - knob.rangeDeg) < 3f, $"knob: stops at the end of its {F(knob.rangeDeg)} deg range ({F(knob.Position)})");
        }

        // ---- 6. valve ---------------------------------------------------------------------------------------------------
        var valve = Control<RotaryControl>("valve");
        if (valve != null)
        {
            yield return Hold(0.5f, () => valve.Turn(valve.breakawayTorque * 0.6f));
            valve.ReleaseTurn();
            Check(valve.Position < 2f && valve.ControlState == "closed", $"valve: {F(valve.breakawayTorque * 0.6f)} N m (below breakaway {F(valve.breakawayTorque)}) doesn't move it ({F(valve.Position)} deg)");
            float openAt = -1; t0 = Time.time;
            yield return Hold(1.5f, () => { valve.Turn(valve.HandTorque); if (openAt < 0 && valve.ControlState == "open") openAt = Time.time - t0; });
            valve.ReleaseTurn();
            yield return Steps(S(0.5f));
            Vector3 lever = valve.Part.transform.up;
            Check(valve.ControlState == "open" && openAt > 0, $"valve: {F(valve.HandTorque)} N m opens it in {F(openAt)} s, stays open ({F(valve.Position)} deg)");
            Check(Mathf.Abs(Vector3.Dot(lever, valve.transform.right)) > 0.98f, $"valve: open = lever along the pipe ({V(lever)})");
            yield return Pictures(l1, l2, key, "valve_open");
            yield return Hold(1.5f, () => valve.Turn(-valve.HandTorque));
            valve.ReleaseTurn();
            yield return Steps(S(0.3f));
            Check(valve.ControlState == "closed", $"valve: closes again ({F(valve.Position)} deg)");
        }

        foreach (var f in failures) Debug.LogError("[LanderTest] FAIL " + f);
        Debug.Log($"[LanderTest] done: {(failures.Count == 0 ? "PASS" : failures.Count + " FAILED")} ({dir})");
        Application.Quit(failures.Count == 0 ? 0 : 1);
    }

    static string V(Vector3 v) => $"({F(v.x)}, {F(v.y)}, {F(v.z)})";

    IEnumerator Pictures(TubularLock l1, TubularLock l2, TubularKey key, string tag)
    {
        if (SystemInfo.graphicsDeviceType == UnityEngine.Rendering.GraphicsDeviceType.Null) yield break;
        var cam = new GameObject("Lander test camera").AddComponent<Camera>();
        cam.nearClipPlane = 0.005f; cam.farClipPlane = 300;
        var main = Camera.main;
        if (main != null) { cam.clearFlags = main.clearFlags; cam.backgroundColor = main.backgroundColor; }
        IEnumerator Shot(string name, Vector3 from, Vector3 at, float fov, int w = 1600, int h = 900)
        {
            yield return new WaitForEndOfFrame();
            var rt = new RenderTexture(w, h, 24) { antiAliasing = 4 };
            var tex = new Texture2D(w, h, TextureFormat.RGB24, false);
            cam.fieldOfView = fov;
            cam.transform.position = from; cam.transform.LookAt(at, Vector3.up);
            cam.targetTexture = rt; cam.Render();
            RenderTexture.active = rt; tex.ReadPixels(new Rect(0, 0, w, h), 0, 0); tex.Apply(); RenderTexture.active = null;
            File.WriteAllBytes(Path.Combine(dir, $"lander_{tag}_{name}.jpg"), tex.EncodeToJPG(92));
            cam.targetTexture = null; rt.Release(); Destroy(tex);
        }
        var lander = l1.transform.root;
        Vector3 out1 = -l1.transform.forward, mid = (l1.transform.position + l2.transform.position) * 0.5f;
        var front = l1.GetComponentInParent<LanderRos>() != null ? l1.GetComponentInParent<LanderRos>().transform : l1.transform.parent;
        Vector3 c = front.position + Vector3.up * 0.85f;
        if (tag == "start")
        {
            yield return Shot("front", c + out1 * 2.4f + Vector3.up * 0.2f, c, 50);
            yield return Shot("three_quarter", c + out1 * 1.9f + front.right * 1.8f + Vector3.up * 0.4f, c, 50);
            var ctl = FindObjectOfType<PushButton>().transform.position;
            Vector3 side = -FindObjectOfType<PushButton>().transform.forward;
            yield return Shot("controls", ctl + side * 0.6f + Vector3.down * 0.15f, ctl + Vector3.down * 0.15f, 45);
            var v = FindObjectsOfType<RotaryControl>().FirstOrDefault(r => r.ControlName == "valve");
            if (v != null) yield return Shot("valve", v.transform.position + out1 * 0.4f + front.right * 0.15f + Vector3.up * 0.1f, v.transform.position, 45);
            yield return Shot("lock1_key_close", l1.transform.position + out1 * 0.09f + front.right * 0.06f + Vector3.up * 0.03f, l1.transform.position, 45);
            yield return Shot("lock2_close", l2.transform.position + out1 * 0.08f, l2.transform.position, 45);
            // the key's two faces straight on (tags 5 and 6)
            Vector3 bow = key.transform.TransformPoint(0, 0, -0.031f);
            yield return Shot("key_face_front", bow + key.transform.right * 0.12f, bow, 30);
            yield return Shot("key_face_back", bow - key.transform.right * 0.12f, bow, 30);
            // the rover's view: a 640x480, 42 deg (vertical) camera 0.5 m straight in front (ArUco check: tags 1-4 + key tags)
            yield return Shot("locks_640_0.5m", mid + out1 * 0.5f, mid, 42, 640, 480);
            yield return Shot("locks_640_0.3m_side", mid + out1 * 0.3f - front.right * 0.12f, mid, 42, 640, 480);
        }
        else yield return Shot("locks", mid + out1 * 0.3f + Vector3.up * 0.04f, mid, 45);
        Destroy(cam.gameObject);
    }
}
