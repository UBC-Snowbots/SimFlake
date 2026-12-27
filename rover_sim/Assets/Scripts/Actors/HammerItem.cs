using System.Collections.Generic;
using System.Linq;
using UnityEngine;

/// <summary>
/// Easter egg: the astronaut picks up the URC rock pick hammer (<see cref="RockPickHammer"/>) with E and uses it as a weapon.
/// It is the real hammer: while carried it is kinematic with its colliders off and posed in the right fist (its sound and
/// /sim/hammer/pose come along); thrown or put down it is a physical object again, and E picks it up again.
///   - LMB: overhead blow, face first, in the plane of the view (the head crosses the view's centre ~0.7 m out). The face
///     is swept for hits every frame of the strike; the first thing it meets takes the blow:
///       energy = ½ m_eff v_n² (m_eff = the hammer's effective mass at the face along the swing + a share of the arm),
///       damage = <see cref="damagePerJoule"/> x energy to a robot part (<see cref="Damageable"/>: cameras break, motors die,
///       arm links weaken), the impulse m_eff v_n (1 + e) pushes what was hit (keys, the rover, loose things),
///       sparks on metal / rock, dust on soil, and the hammer's own clang or thud (<see cref="HammerSound"/>).
///       The hammer bounces back off what it hit.
///   - RMB: throw it end over end (released on the way up of a swing); for <see cref="ThrownFor"/> s, or until it rests,
///     its impacts (the hammer's physics, <see cref="RockPickHammer.Impacts"/>) damage robot parts the same way.
///   - R: put it down at the feet (Fetch's opposite, Give).
/// Secret item (<see cref="ActorItem.secret"/>): while carried, the Esc menu shows the damage section (REPAIR ROVER).
/// </summary>
public class HammerItem : ActorItem
{
    public const string Label = "ROCK PICK HAMMER";

    [Tooltip("Health points per joule of a blow. A full swing is ~30-40 J: a camera (100 hp) breaks in two or three.")]
    public float damagePerJoule = 1.5f;
    [Tooltip("Throwing speed (m/s) added to the astronaut's own, along the view.")]
    public float throwSpeed = 8f;
    [Tooltip("Spin when thrown (rad/s): end over end.")]
    public float throwSpin = 11f;
    /// <summary>s a thrown hammer's impacts count as blows (or until it rests).</summary>
    public const float ThrownFor = 4f;
    /// <summary>Share of the arm that moves with the hammer in a blow (kg, estimate: the wrist is stiff, the elbow less so).</summary>
    public const float ArmMass = 0.3f;
    /// <summary>Head speed is capped here (m/s): a strong overhead blow with a 1 kg hammer is ~8-11 m/s.</summary>
    public const float MaxHeadSpeed = 11f;

    public RockPickHammer Hammer { get; private set; }
    /// <summary>What the last blow did (tests, log).</summary>
    public string LastReport { get; private set; } = "";
    public int Blows { get; private set; }
    public int Swings { get; private set; }
    public bool Swinging => swingStart >= 0;
    /// <summary>s into the current swing (-1: none).</summary>
    public float SwingTime => swingStart >= 0 ? Time.time - swingStart : -1f;

    // swing timing (s): wind up over the shoulder, strike, come back
    const float WindUp = 0.32f, Strike = 0.2f, Recover = 0.42f;
    // arm angle phi (deg, in the view's vertical plane: 0 = straight ahead, + = up) and the wrist cock (handle angle - arm angle)
    const float PhiIdle = -20f, PhiTop = 115f, PhiEnd = -40f, CockTop = 60f, CockEnd = -5f;
    const float GripUp = 0.06f;   // the fist round the handle, m up from the butt
    const float ArmReach = 0.45f; // shoulder to the fist's grip point (this model's arms are short)

    float swingStart = -1f, hitAt = -1f, hitPhi, hitCock;
    bool throwing, hitThisSwing;
    Vector3 handlePos, lastFace, gripPos; Quaternion handleRot = Quaternion.identity;
    bool faceValid;
    float swingBlend;   // 0 carried .. 1 in the swing's frame
    static Texture2D icon;

    // ------------------------------------------------------------------ picking up / letting go

    /// <summary>Makes a hammer in the world pickable with E, crosshair on it, no HUD prompt (called by the hammer when it starts).</summary>
    public static void MakePickable(RockPickHammer h)
    {
        if (h == null) return;
        var k = h.GetComponent<ItemPickup>();
        if (k == null) k = h.gameObject.AddComponent<ItemPickup>();
        k.label = Label;
        k.reach = 2.0f;
        k.hidden = true;     // an easter egg: no "[E] PICK UP" prompt
        k.needsAim = true;   // and only with the crosshair on it
        k.make = items => Give(items, h);
        k.taken = _ => k.enabled = false;
        k.enabled = true;
    }

    // ------------------------------------------------------------------ more hammers (the command device's item menu)

    /// <summary>Hammers made at run time in this world (the item menu). The multiplayer host tells clients about them (a joining
    /// one too), who make the same one under the same name: from then on it is synced like the world's own hammer.</summary>
    public static readonly List<RockPickHammer> Spawned = new List<RockPickHammer>();
    public const int MaxSpawned = 8;
    static int spawnCount;

    /// <summary>A new rock pick hammer (it builds itself) named <paramref name="name"/>, a root of the active scene so the path is
    /// the same on every machine.</summary>
    public static RockPickHammer Make(string name, Vector3 p, Quaternion r)
    {
        var go = new GameObject(name);
        go.transform.SetPositionAndRotation(p, r);
        var h = go.AddComponent<RockPickHammer>();
        MakePickable(h);
        Spawned.RemoveAll(x => x == null);
        Spawned.Add(h);
        return h;
    }

    /// <summary>The item menu: a new hammer in the actor's hand. A network client asks the host, which makes it in front of the
    /// astronaut and tells everyone; the client then picks it up as it would the world's hammer.</summary>
    public static void GiveNew(AstronautController a)
    {
        if (a == null || a.Hotbar == null) return;
        if (a.Hotbar.items.Any(it => it is HammerItem)) { SimMenu.Notify("ALREADY CARRYING A HAMMER"); return; }
        if (a.Hotbar.items.Count >= ActorHotbar.Slots) { SimMenu.Notify("HOTBAR FULL"); return; }
        if (SimFlake.Net.NetSession.IsClient) { SimFlake.Net.NetSession.Instance.RequestItemDrop(Label); return; }
        var h = SpawnFor(a.transform, a.displayName);
        if (h != null) { h.GetComponent<ItemPickup>().PickUp(a); a.PickUpFromBody(); }   // given, not picked up: out of the belt
    }

    /// <summary>Single player / host: a new hammer in front of <paramref name="t"/>, told to clients. Null past <see cref="MaxSpawned"/>.</summary>
    public static RockPickHammer SpawnFor(Transform t, string forWhom)
    {
        Spawned.RemoveAll(x => x == null);
        if (Spawned.Count >= MaxSpawned) { SimMenu.Notify("TOO MANY HAMMERS IN THIS WORLD"); return null; }
        Vector3 p = t.position + t.forward * 0.8f + Vector3.up * 0.4f;
        var h = Make($"Rock pick hammer (item menu {++spawnCount})", p, RockPickHammer.Lying(t.eulerAngles.y + 90));
        Debug.Log($"[HammerItem] new hammer '{h.name}' for {forWhom}");
        if (SimFlake.Net.NetSession.IsHost) SimFlake.Net.NetSession.Instance.HostHammerSpawned(h, forWhom);
        return h;
    }

    /// <summary>Add the hammer to an actor's Items: it is carried (kinematic, in the fist).</summary>
    public static HammerItem Give(Transform items, RockPickHammer h)
    {
        var it = new GameObject("Rock pick hammer").AddComponent<HammerItem>();
        it.transform.SetParent(items, false);
        it.itemName = Label;
        it.secret = true;
        it.Hammer = h;
        thrown.Remove(h);
        h.SetHeld(true);
        it.worldModel = h.gameObject;
        return it;
    }

    /// <summary>Let go: the hammer becomes a physical object again with this velocity and spin; the item goes away.</summary>
    void Release(Vector3 velocity, Vector3 spin, bool asThrow)
    {
        var h = Hammer;
        if (h == null) return;
        var owner = Owner;
        worldModel = null;
        if (SimFlake.Net.NetSession.IsClient) SimFlake.Net.NetSession.Instance.ReleaseHammer(h, handlePos, handleRot, velocity, spin, asThrow);
        h.gameObject.SetActive(true);
        h.transform.SetPositionAndRotation(handlePos, handleRot);
        h.Body.position = handlePos; h.Body.rotation = handleRot;
        h.SetHeld(false);
        Physics.SyncTransforms();
        h.Body.velocity = velocity;
        h.Body.angularVelocity = spin;
        if (asThrow) thrown[h] = (owner, Time.time + ThrownFor);
        MakePickable(h);
        Hammer = null;
        Debug.Log($"[HammerItem] {(asThrow ? "thrown" : "put down")} at {handlePos:F2}, {velocity.magnitude:0.0} m/s");
        // off the hotbar (unparent first: Refresh looks at the children now, Destroy happens at the end of the frame)
        transform.SetParent(null, false);
        if (owner != null && owner.Hotbar != null) owner.Hotbar.Refresh();
        Destroy(gameObject);
    }

    void OnDestroy()
    {
        // the actor went away while carrying it: drop it where it is
        if (Hammer != null && Hammer.Held)
        {
            Hammer.gameObject.SetActive(true);
            Hammer.SetHeld(false);
            MakePickable(Hammer);
        }
    }

    // ------------------------------------------------------------------ input

    public override Texture2D Icon => icon != null ? icon : icon = MakeIcon((u, v) =>
    {
        // diagonal handle (grip black + yellow band, steel shank) up to the head across the top right
        float t = (u + v) * 0.5f, d = (v - u) / 1.414f;
        bool handle = Mathf.Abs(d) < 0.045f && t > 0.12f && t < 0.78f;
        float hx = u - 0.66f, hy = v - 0.72f;   // head centre, along the other diagonal
        float a = (hx - hy) / 1.414f, b = (hx + hy) / 1.414f;
        bool head = Mathf.Abs(b) < 0.06f - (a > 0 ? a * 0.18f : 0) && a > -0.17f && a < 0.32f;
        if (head) return new Color(0.7f, 0.71f, 0.74f);
        if (handle) return t < 0.38f ? (t > 0.3f ? new Color(0.95f, 0.7f, 0.05f) : new Color(0.1f, 0.1f, 0.11f)) : new Color(0.62f, 0.63f, 0.66f);
        return Color.clear;
    });

    public override string Status => $"{Label}   {(LastReport.Length > 0 && Time.time - hitAt < 2f ? "<color=#ffad2e>" + LastReport + "</color>   " : "")}[LMB] SWING   [RMB] THROW   [R] PUT DOWN";

    public override void Primary() { if (CanSwing) { StartSwing(); throwing = false; hitThisSwing = false; Swings++; } }
    public override void Secondary() { if (CanSwing) { StartSwing(); throwing = true; hitThisSwing = true; } }
    // the next one can start out of the way back from the last (about the rhythm it always had)
    bool CanSwing => Hammer != null && !puttingDown && (!Swinging || (hitAt >= 0 ? Time.time - hitAt : SwingTime - WindUp - Strike) > 0.24f);
    void StartSwing()
    {
        fromPhi = PhiIdle; fromCock = 90f;
        if (Swinging) SwingAngles(Time.time - swingStart, out fromPhi, out fromCock);
        swingStart = Time.time; hitAt = -1f; faceValid = false;
    }
    float fromPhi = PhiIdle, fromCock = 90f;
    public override void Reload()
    {
        if (Swinging || puttingDown || Hammer == null || Owner == null) return;
        // down by the feet, lying on its side, handle along the view: the body bends down with it (AstronautHands.cs), the hand lets go there
        var t = Owner.transform;
        downPos = t.position + t.forward * 0.45f + t.right * 0.1f + Vector3.up * (RockPickHammer.LyingHeight + 0.03f);
        if (Physics.Raycast(downPos + Vector3.up * 0.6f, Vector3.down, out var g, 1.2f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore) && !g.collider.transform.IsChildOf(t))
            downPos.y = g.point.y + RockPickHammer.LyingHeight + 0.015f;
        downRot = RockPickHammer.Lying(t.eulerAngles.y);
        puttingDown = true;
        // no hands to do it with (a test calling it before the hammer is out): just there
        if (Owner.ItemInHand != this) OnStowed();
    }
    bool puttingDown; Vector3 downPos; Quaternion downRot = Quaternion.identity;
    public override bool PutDownAt(out Vector3 pos, out Quaternion rot) { pos = downPos; rot = downRot; return puttingDown; }
    public override void OnStowed()
    {
        if (!puttingDown || Hammer == null) return;
        puttingDown = false;
        handlePos = Hammer.transform.position; handleRot = Hammer.transform.rotation;
        if (Vector3.Distance(handlePos, downPos) > 0.15f) { handlePos = downPos; handleRot = downRot; }     // the arm didn't get there (a slope): not in mid-air
        Release(Vector3.zero, Vector3.zero, false);
    }

    protected override void OnSelectedChanged(bool s)
    {
        if (s) RobotDamage.EnsureAll();
        else { swingStart = -1f; puttingDown = false; }
    }

    // In a loop on the belt at the right hip, head up, face forward. Taken by the neck, under the head; the handle runs through the
    // fist to its place at the other end on the way up.
    public override void StowPlace(AstronautController body, out Vector3 pos, out Quaternion rot)
        => body.OnBody(true, new Vector3(0.2f, -0.2f, 0.01f), Quaternion.Euler(-6f, 0, 0) * Quaternion.LookRotation(Vector3.right, Vector3.up), out pos, out rot);
    public override bool TakeHold(out Vector3 grip, out Vector3 fingers, out Vector3 thumb)
    { grip = new Vector3(0, 0.2f, 0); fingers = Vector3.left; thumb = Vector3.up; return true; }
    public override float HoldGrip => 1f;
    public override float DrawTime => 0.34f;

    // ------------------------------------------------------------------ the swing

    /// <summary>(arm angle phi, wrist cock) at time s into the swing. The strike is the blow (what it hits, how hard): from the top
    /// down at an even 775 deg/s; the wind-up before it and the way back are only movement.</summary>
    void SwingAngles(float s, out float phi, out float cock)
    {
        if (hitAt >= 0)
        {
            // after a hit: the head stops dead and springs back in the wrist, rings out, then home
            float u = Time.time - hitAt, k = Mathf.Clamp01((u - 0.09f) / (Recover - 0.09f)), e = AstronautController.MinJerk(k);
            float kick = Mathf.Exp(-u / 0.07f) * Mathf.Sin(u * 38f);
            phi = Mathf.Lerp(hitPhi + 9f * kick + 7f * (1f - Mathf.Exp(-u / 0.03f)), PhiIdle, e);
            cock = Mathf.Lerp(hitCock + 26f * kick + 10f * (1f - Mathf.Exp(-u / 0.03f)), 90f, AstronautController.MinJerk((u - 0.06f) / (Recover - 0.06f)));
            return;
        }
        if (s < WindUp)
        {
            // down a little first, then up and over the shoulder past the top, the wrist laying the hammer back last; and from there
            // into the strike, which it enters at the top already at its full speed
            const float raise = WindUp - Start;
            float phiOver = (PhiTop - PhiEnd) / Strike * Start * 0.5f, cockOver = (CockTop - CockEnd) / Strike * Start * 0.5f;
            if (s < raise)
            {
                float k = s / raise, dip = -7f * Mathf.Pow(Mathf.Sin(Mathf.PI * Mathf.Clamp01(k / 0.5f)), 2);
                phi = Mathf.Lerp(fromPhi, PhiTop + phiOver, AstronautController.MinJerk(k)) + dip;
                cock = Mathf.Lerp(fromCock, CockTop + cockOver, AstronautController.MinJerk((k - 0.2f) / 0.8f));
            }
            else
            {
                float u = (s - raise) / Start;
                phi = PhiTop + phiOver * (1f - u * u); cock = CockTop + cockOver * (1f - u * u);
            }
        }
        else if (s < WindUp + Strike)
        {
            float k = (s - WindUp) / Strike;   // even speed through the strike
            phi = Mathf.Lerp(PhiTop, PhiEnd, k); cock = Mathf.Lerp(CockTop, CockEnd, k);
        }
        else
        {
            // the arm runs out below, slows, and comes back up the way it hangs
            float u = s - WindUp - Strike, over = 17f * (1f - Mathf.Exp(-u / 0.05f)) , k = AstronautController.MinJerk((u - 0.05f) / (Recover - 0.05f));
            phi = Mathf.Lerp(PhiEnd - over, PhiIdle, k); cock = Mathf.Lerp(CockEnd - 0.9f * over, 90f, AstronautController.MinJerk((u - 0.03f) / (Recover - 0.03f)));
        }
    }
    const float Start = 0.08f;       // s from the turn at the back to full speed at the top

    // The whole body swings the hammer: the shoulders turn away with the wind-up and lead the arm down, the back bends into it.
    public override void Body(AstronautController body, ref AstronautController.Bearing b)
    {
        if (!Swinging) return;
        float s = SwingTime;
        if (hitAt >= 0) { b.lean = 5f; b.twist = -5f; b.rate = 18f; return; }
        if (s < WindUp * 0.8f) { b.twist = 13f; b.lean = -6f; b.side = -3f; b.rate = 20f; }
        else if (s < WindUp + Strike) { b.twist = -14f; b.lean = 9f; b.drop = 0.03f; b.rate = 30f; }
        else if (s < WindUp + Strike + 0.12f) { b.twist = -10f; b.lean = 8f; b.drop = 0.02f; b.rate = 16f; }
        else b.rate = 12f;
    }

    void ComputePose(AstronautController body)
    {
        var t = body.transform; var L = body.Look;
        // carried: fist in front of the right hip, handle up and a little forward, the face looking ahead
        Vector3 carryGrip = t.position + t.up * (1.0f - body.Crouch * body.crouchHipDrop) + t.forward * 0.3f + t.right * 0.2f;
        Vector3 carryUp = (t.up * 0.85f + t.forward * 0.45f).normalized;
        Vector3 carryPick = Vector3.ProjectOnPlane(-t.forward, carryUp).normalized;
        {
            // the carry moves with the chest (else the fist stays still while the body bounces past it at a run)
            Quaternion cr = Quaternion.LookRotation(carryPick, carryUp);
            body.Carried(ref carryGrip, ref cr, false);
            carryUp = cr * Vector3.up; carryPick = cr * Vector3.forward;
        }

        float s = swingStart >= 0 ? Time.time - swingStart : -1f;
        if (s > WindUp + Strike + Recover || (hitAt >= 0 && Time.time - hitAt > Recover)) { swingStart = -1f; hitAt = -1f; s = -1f; }
        swingBlend = Mathf.MoveTowards(swingBlend, s >= 0 ? 1f : 0f, Time.deltaTime / (s >= 0 ? 0.12f : 0.3f));
        Vector3 grip = carryGrip, up = carryUp, pick = carryPick;
        if (swingBlend > 0)
        {
            SwingAngles(Mathf.Max(s, 0), out float phi, out float cock);
            if (s < 0) { phi = PhiIdle; cock = 90f; }
            // the swing's plane: the view's vertical plane, turned in so that the head crosses the view's centre
            Vector3 shoulder = L.TransformPoint(new Vector3(0.17f, -0.25f, -0.02f)) - t.TransformDirection(body.EyeSway);
            Vector3 fwd = Quaternion.AngleAxis(-13f, L.up) * L.forward, upv = L.up;
            Vector3 U(float deg) => Mathf.Cos(deg * Mathf.Deg2Rad) * fwd + Mathf.Sin(deg * Mathf.Deg2Rad) * upv;
            float psi = phi + cock;
            Vector3 sGrip = shoulder + U(phi) * ArmReach;
            Vector3 sUp = U(psi), sPick = U(psi + 90f);   // pick on the trailing side: the face leads the strike (psi falling)
            float b = AstronautController.MinJerk(swingBlend);
            grip = Vector3.Lerp(carryGrip, sGrip, b);
            up = Vector3.Slerp(carryUp, sUp, b).normalized;
            pick = Vector3.ProjectOnPlane(Vector3.Slerp(carryPick, sPick, b), up).normalized;
            if (s >= 0 && hitAt < 0) { lastPhi = phi; lastCock = cock; }
        }
        gripPos = grip;
        handleRot = Quaternion.LookRotation(Vector3.Cross(pick, up), up);
        handlePos = grip - up * GripUp;
    }
    float lastPhi, lastCock;

    public override bool HandsStayRunning => true;

    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        if (Hammer == null) return;
        ComputePose(body);
        Vector3 up = handleRot * Vector3.up, pick = handleRot * Vector3.right;
        var t = body.transform;
        // fist round the handle: knuckles toward the face, thumb up the handle
        right.active = right.ik = true;
        right.fingers = -pick;
        right.thumb = up;
        right.position = body.WristForGrip(true, gripPos, -pick, up);
        right.grip = 1f;
        right.hasPole = true;
        right.pole = t.position + t.up * Mathf.Lerp(0.7f, 1.0f, swingBlend) + t.right * 0.55f - t.forward * 0.15f;
    }

    public override void PoseWorld(AstronautController body)
    {
        if (Hammer == null) return;
        Hammer.transform.SetPositionAndRotation(handlePos, handleRot);
        float s = swingStart >= 0 ? Time.time - swingStart : -1f;
        bool striking = s >= WindUp && s <= WindUp + Strike && hitAt < 0;
        Vector3 face = Hammer.transform.TransformPoint(new Vector3(-0.055f, 0.286f, 0f));
        if (throwing && striking && lastPhi < 70f) { Throw(body); return; }
        if (striking && !hitThisSwing && faceValid) Sweep(lastFace, face);
        lastFace = face; faceValid = striking;
    }

    void Throw(AstronautController body)
    {
        var L = body.Look;
        Vector3 v = body.Velocity + (L.forward * throwSpeed + L.up * 0.6f);
        Vector3 w = Quaternion.AngleAxis(-13f, L.up) * L.right * throwSpin;
        swingStart = -1f;
        Release(v, w, true);
    }

    // ------------------------------------------------------------------ hitting things

    static readonly RaycastHit[] hitBuf = new RaycastHit[32];

    void Sweep(Vector3 from, Vector3 to)
    {
        Vector3 d = to - from;
        float len = d.magnitude;
        if (len < 1e-4f || Owner == null) return;
        var ray = new Ray(from, d / len);
        int n = Physics.SphereCastNonAlloc(ray, 0.014f, hitBuf, len, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        RaycastHit best = default; float bd = float.PositiveInfinity;
        for (int i = 0; i < n; i++)
        {
            var h = hitBuf[i];
            if (h.collider == null || h.distance >= bd) continue;
            if (h.collider.transform.IsChildOf(Owner.transform) || h.collider.transform.IsChildOf(Hammer.transform)) continue;
            if (h.distance == 0 && h.point == Vector3.zero) continue;   // started inside: ignore
            best = h; bd = h.distance;
        }
        // parts with only a hit box (no colliders): the face's path through the box
        Damageable boxPart = null; float boxD = float.PositiveInfinity;
        foreach (var p in Damageable.All)
        {
            if (p == null || p.box.size.sqrMagnitude <= 0) continue;
            float tb = p.RayBox(ray, Mathf.Min(len, bd));
            if (tb < boxD) { boxD = tb; boxPart = p; }
        }
        if (boxPart == null && float.IsInfinity(bd)) return;
        float dt = Mathf.Max(Time.deltaTime, 1e-3f);
        Vector3 v = d / dt;
        if (v.magnitude > MaxHeadSpeed) v = v.normalized * MaxHeadSpeed;
        if (boxPart != null && boxD < bd) Blow(ray.GetPoint(boxD), -ray.direction, v, null, boxPart);
        else Blow(best.point, best.normal, v, best.collider, null);
    }

    void Blow(Vector3 p, Vector3 normal, Vector3 v, Collider col, Damageable boxPart)
    {
        var h = Hammer;
        hitThisSwing = true;
        hitAt = Time.time; hitPhi = lastPhi; hitCock = lastCock;
        Blows++;
        float vn = Mathf.Max(Vector3.Dot(v, -normal), 0.2f * v.magnitude);
        Vector3 into = -normal;
        float m = h.EffectiveMassAt(p, into) + ArmMass;
        bool hard = col == null || RockPickHammer.IsHard(col);
        float e = hard ? 0.3f : 0f;
        float joules = 0.5f * m * vn * vn;
        float impulse = m * vn * (1 + e);
        // push what was hit (forces act over the next physics step)
        var ab = col != null ? col.attachedArticulationBody : boxPart != null ? boxPart.GetComponentInParent<ArticulationBody>() : null;
        var rb = col != null ? col.attachedRigidbody : null;
        if (ab != null) ab.AddForceAtPosition(into * impulse / Time.fixedDeltaTime, p);
        else if (rb != null && !rb.isKinematic) rb.AddForceAtPosition(into * impulse, p, ForceMode.Impulse);
        // the hammer's own sound: what the blow took out of the motion (the rest bounces it back)
        h.RaiseImpact(new RockPickHammer.Impact { part = RockPickHammer.Part.Head, hard = hard, joules = joules * (1 - e * e), speed = vn, point = p, other = col });
        string what = Damage(col, boxPart, joules, p, v.normalized, normal);
        LastReport = $"{what} ({joules:0} J)";
        Debug.Log($"[HammerItem] blow {Blows}: {vn:0.0} m/s into {(col != null ? col.name : boxPart?.label)}, m_eff {m:F2} kg, {joules:0.0} J -> {what}");
    }

    /// <summary>Damage a robot part for a blow of <paramref name="joules"/>; effects on anything else. Returns what was hit.</summary>
    string Damage(Collider col, Damageable boxPart, float joules, Vector3 p, Vector3 dir, Vector3 normal)
    {
        float dmg = damagePerJoule * joules;
        Damageable.Cause = "knocked off";
        try { return DamageOrEffects(col, boxPart, dmg, joules, p, dir, normal); }
        finally { Damageable.Cause = "shot off"; }
    }

    string DamageOrEffects(Collider col, Damageable boxPart, float dmg, float joules, Vector3 p, Vector3 dir, Vector3 normal)
    {
        if (boxPart != null)
        {
            boxPart.Hit(dmg, p, dir, normal, boxPart.transform);
            return Part(boxPart);
        }
        if (col == null) return "nothing";
        var near = col.GetComponentInParent<Damageable>();
        if (near != null)
        {
            var body = col.attachedArticulationBody;
            var parts = near.GetComponents<Damageable>().Where(q => q.onlyBody == null || q.onlyBody == body).ToList();
            for (int i = 0; i < parts.Count; i++) parts[i].Hit(dmg, p, dir, normal, col.transform, showEffects: i == 0);
            if (parts.Count > 0) return string.Join(" + ", parts.Select(Part));
        }
        if (col.attachedArticulationBody != null || col.GetComponentInParent<RobotDamage>() != null || RockPickHammer.IsHard(col))
        {
            DamageEffects.Sparks(p, Vector3.Reflect(dir, normal), Mathf.Clamp((int)(joules / 3), 3, 16));
            if (col.attachedArticulationBody != null || col.GetComponentInParent<RobotDamage>() != null) DamageEffects.Mark(p, normal, col.transform);
            return col.attachedArticulationBody != null ? "structure " + col.attachedArticulationBody.name : col.name;
        }
        DamageEffects.Dust(p, normal, new Color(0.62f, 0.52f, 0.4f));
        return col is TerrainCollider ? "ground" : col.name;
    }

    static string Part(Damageable d) => d.label + (d.Destroyed ? " (destroyed)" : $" ({d.health:0} hp)");

    // ------------------------------------------------------------------ thrown

    static readonly Dictionary<RockPickHammer, (AstronautController by, float until)> thrown = new Dictionary<RockPickHammer, (AstronautController, float)>();
    /// <summary>What thrown hammers hit (tests).</summary>
    public static string LastThrowReport { get; private set; } = "";
    public static int ThrownBlows { get; private set; }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Hook()
    {
        RockPickHammer.Impacts -= OnThrownImpact;
        RockPickHammer.Impacts += OnThrownImpact;
    }

    static void OnThrownImpact(RockPickHammer h, RockPickHammer.Impact e)
    {
        if (h.Held || !thrown.TryGetValue(h, out var th)) return;
        if (Time.time > th.until || (h.Body.velocity.magnitude < 0.05f && h.OnGround)) { thrown.Remove(h); return; }
        if (e.other == null || e.joules < 0.5f) return;
        var near = e.other.GetComponentInParent<Damageable>();
        if (near == null) return;
        var body = e.other.attachedArticulationBody;
        Vector3 dir = h.Body.velocity.sqrMagnitude > 1e-4f ? h.Body.velocity.normalized : Vector3.down;
        var parts = near.GetComponents<Damageable>().Where(q => q.onlyBody == null || q.onlyBody == body).ToList();
        if (parts.Count == 0) return;
        float perJ = 1.5f;
        Damageable.Cause = "knocked off";
        try { for (int i = 0; i < parts.Count; i++) parts[i].Hit(perJ * e.joules, e.point, dir, -dir, e.other.transform, showEffects: i == 0); }
        finally { Damageable.Cause = "shot off"; }
        ThrownBlows++;
        LastThrowReport = $"{string.Join(" + ", parts.Select(Part))} ({e.joules:0} J)";
        Debug.Log($"[HammerItem] thrown hammer hit {e.other.name}: {e.joules:0.0} J -> {LastThrowReport}");
    }
}
