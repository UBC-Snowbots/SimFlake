using System.Collections.Generic;
using System.Text;
using UnityEngine;

/// <summary>
/// A double-barrelled 12-gauge (sawn-off coach gun) for testing how the rover copes with damage. LMB fires one barrel,
/// RMB breaks it open and reloads (also automatic when both are empty). Each shell is 9 pellets of 00 buckshot
/// (8.4 mm, 3.5 g, ~400 m/s) in a cone of <see cref="spreadDeg"/>; every pellet is a ray:
///   - hits on a robot part (<see cref="Damageable"/>, set up on every rover and arm by <see cref="RobotDamage.EnsureAll"/>)
///     take <see cref="pelletDamage"/> off its health (less beyond <see cref="fullDamageRange"/>): cameras go offline,
///     motors die, arm links weaken and come off, the electronics bay takes the whole rover down;
///   - the pellet's momentum pushes what it hits (articulation bodies, rigidbodies);
///   - sparks and a pellet mark on metal, dust on the ground.
/// Model: Resources/Actors/Shotgun.prefab (CC0 double-barrel by Jean PFP, OpenGameArt; set up by
/// <c>Editor/ShotgunSetup.cs</c>), held at the hip in both hands, aimed where the astronaut looks.
/// </summary>
public class ShotgunItem : ActorItem
{
    public int pelletsPerShell = 9;
    [Tooltip("Half-angle of the pellet cone (deg). Cylinder bore: ~1 inch of pattern per yard (0.8 deg); sawn-off a bit more.")]
    public float spreadDeg = 1.2f;
    [Tooltip("Health points one pellet takes off a part, up to fullDamageRange.")]
    public float pelletDamage = 25f;
    [Tooltip("m: full damage up to here, then falling to nothing at 4x this.")]
    public float fullDamageRange = 10f;
    public float range = 150f;
    [Tooltip("Momentum one pellet hands over (N·s): 3.5 g at ~400 m/s, most of it.")]
    public float pelletImpulse = 1.2f;
    public float reloadTime = 1.8f;

    public int Loaded { get; private set; } = 2;
    public bool Reloading => reloadStart >= 0;
    /// <summary>What the last shot hit (for tests and the log).</summary>
    public string LastReport { get; private set; } = "";
    public int ShotsFired { get; private set; }

    GameObject model;
    Transform muzzle, forend;
    float recoil, reloadStart = -1f;
    Vector3 gunPos; Quaternion gunRot = Quaternion.identity;
    static Texture2D icon;

    public override Texture2D Icon => icon != null ? icon : icon = MakeIcon((u, v) =>
    {
        // side view: barrels to the right, stock bent down to the left
        bool barrel = u > 0.3f && u < 0.95f && v > 0.56f && v < 0.68f;
        bool rib = u > 0.3f && u < 0.95f && Mathf.Abs(v - 0.62f) < 0.008f;
        bool fore = u > 0.5f && u < 0.84f && v > 0.5f && v < 0.57f;
        bool action = u > 0.24f && u < 0.36f && v > 0.5f && v < 0.68f;
        float sx = u - 0.25f, sy = v - 0.55f;
        bool stock = sx < 0.02f && sx > -0.22f && sy < 0.02f && Mathf.Abs(sy - sx * 1.1f) < 0.065f;
        bool guard = (new Vector2(u - 0.34f, v - 0.46f)).magnitude is float d && d > 0.035f && d < 0.055f && v < 0.5f;
        if (rib) return new Color(0.35f, 0.36f, 0.38f);
        if (barrel || action) return new Color(0.72f, 0.73f, 0.75f);
        if (fore || stock) return new Color(0.45f, 0.25f, 0.12f);
        if (guard) return new Color(0.6f, 0.6f, 0.62f);
        return Color.clear;
    });

    public override string Status
    {
        get
        {
            string shells = (Loaded >= 1 ? "<color=#ff6050>■</color>" : "□") + (Loaded >= 2 ? "<color=#ff6050>■</color>" : "□");
            return $"SHOTGUN  {shells}  {(Reloading ? "<color=#ffad2e>RELOADING</color>" : Loaded == 0 ? "EMPTY" : "")}   [LMB] FIRE   [RMB] RELOAD";
        }
    }

    public override void Primary()
    {
        if (Reloading) return;
        if (Loaded <= 0) { StartReload(); return; }
        Fire();
    }

    public override void Secondary() { if (!Reloading && Loaded < 2) StartReload(); }

    void StartReload() { reloadStart = Time.time; }

    protected override void OnSelectedChanged(bool s)
    {
        if (s) RobotDamage.EnsureAll();
        else if (Reloading) { reloadStart = -1; Loaded = 2; }
    }

    // ------------------------------------------------------------------ model

    GameObject Build(Transform parent)
    {
        var prefab = Resources.Load<GameObject>("Actors/Shotgun");
        GameObject g;
        if (prefab != null) g = Instantiate(prefab, parent, false);
        else
        {
            // stand-in if the asset is missing: grip at the origin, +z = muzzle
            g = new GameObject("Shotgun (stand-in)");
            g.transform.SetParent(parent, false);
            var steel = Mat(new Color(0.6f, 0.6f, 0.62f), 0.7f, 0.9f); var wood = Mat(new Color(0.4f, 0.22f, 0.1f), 0.4f);
            foreach (float x in new[] { -0.012f, 0.012f })
                Box(g.transform, "barrel", new Vector3(x, 0.04f, 0.29f), new Vector3(0.022f, 0.24f, 0.022f), steel, PrimitiveType.Cylinder).transform.localRotation = Quaternion.Euler(90, 0, 0);
            Box(g.transform, "action", new Vector3(0, 0.03f, 0.04f), new Vector3(0.04f, 0.05f, 0.1f), steel);
            Box(g.transform, "forend", new Vector3(0, 0.015f, 0.22f), new Vector3(0.035f, 0.025f, 0.2f), wood);
            Box(g.transform, "grip", new Vector3(0, -0.03f, -0.06f), new Vector3(0.035f, 0.05f, 0.18f), wood).transform.localRotation = Quaternion.Euler(-25, 0, 0);
            new GameObject("Muzzle").transform.SetParent(g.transform, false); g.transform.Find("Muzzle").localPosition = new Vector3(0, 0.04f, 0.53f);
            new GameObject("Forend").transform.SetParent(g.transform, false); g.transform.Find("Forend").localPosition = new Vector3(0, 0.01f, 0.24f);
        }
        foreach (var c in g.GetComponentsInChildren<Collider>()) Destroy(c);
        foreach (var r in g.GetComponentsInChildren<Renderer>()) r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.On;
        muzzle = g.transform.Find("Muzzle");
        forend = g.transform.Find("Forend");
        return g;
    }

    void Start()
    {
        worldModel = model = Build(transform);
        model.SetActive(Selected);
    }

    void Update()
    {
        recoil = Mathf.MoveTowards(recoil, 0, Time.deltaTime * 4.5f);
        if (Reloading && Time.time - reloadStart >= reloadTime)
        {
            reloadStart = -1;
            Loaded = 2;
        }
        // the empty cases come out when the gun is broken open
        if (Reloading && !ejected && Time.time - reloadStart > reloadTime * 0.3f) { ejected = true; Eject(2 - spentAtReload); }
        if (!Reloading) { ejected = false; spentAtReload = Loaded; }
    }
    bool ejected; int spentAtReload = 2;

    /// <summary>0 .. 1 .. 0 over the reload (gun broken open and lowered at the middle).</summary>
    float ReloadAmount => Reloading ? Mathf.Sin(Mathf.Clamp01((Time.time - reloadStart) / reloadTime) * Mathf.PI) : 0;

    // ------------------------------------------------------------------ holding it

    /// <summary>Where the eyes' line of sight meets the world (pellets converge there), ignoring the astronaut. From the
    /// eyes in third person too: an orbiting camera must not swing the gun round.</summary>
    Vector3 AimPoint(AstronautController body, out bool hitSomething)
    {
        var L = body.Look;
        hitSomething = FirstHit(new Ray(L.position, L.forward), 300f, out var hit);
        return hitSomething ? hit.point : L.position + L.forward * 60f;
    }

    void ComputePose(AstronautController body)
    {
        var L = body.Look;
        float rel = ReloadAmount, rec = Mathf.SmoothStep(0, 1, recoil);
        // held low in front of the chest, the stock under the right forearm (close enough for the left hand to reach the forend)
        gunPos = L.TransformPoint(new Vector3(0.11f + 0.03f * rel, -0.29f - 0.05f * rel + 0.015f * rec, 0.16f - 0.06f * rec - 0.03f * rel));
        Vector3 aim = AimPoint(body, out _);
        Vector3 fwd = aim - gunPos;
        if (fwd.sqrMagnitude < 0.25f) fwd = L.forward;
        gunRot = Quaternion.LookRotation(fwd.normalized, L.up) * Quaternion.Euler(-14f * rec + 40f * rel, 0, -10f * rel);
    }

    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        ComputePose(body);
        Vector3 f = gunRot * Vector3.forward, u = gunRot * Vector3.up, r = gunRot * Vector3.right;
        var t = body.transform;
        // right hand round the wrist of the stock: knuckles forward and down the grip, thumb over the top
        right.active = right.ik = true;
        right.position = gunPos - f * 0.075f + r * 0.03f - u * 0.035f;
        right.fingers = (f * 0.75f - u * 0.45f - r * 0.35f).normalized;
        right.thumb = (u * 0.6f - r * 0.5f + f * 0.4f).normalized;
        right.grip = 0.92f;
        right.hasPole = true; right.pole = t.position + t.up * 0.9f + t.right * 0.45f - t.forward * 0.1f;
        // left hand under the forend, palm up, fingers round its right side; lets go to load
        Vector3 fe = forend != null ? gunPos + gunRot * forend.localPosition : gunPos + f * 0.24f;
        float rel = ReloadAmount;
        left.active = left.ik = true;
        left.position = Vector3.Lerp(fe - u * 0.045f - r * 0.035f - f * 0.03f, gunPos + f * 0.02f - r * 0.12f + u * 0.02f, rel);
        left.fingers = (f * 0.55f + r * 0.6f + u * 0.25f).normalized;
        left.thumb = (u * 0.5f - r * 0.3f + f * 0.7f).normalized;
        left.grip = 0.75f;
        left.hasPole = true; left.pole = t.position + t.up * 0.8f - t.right * 0.5f + t.forward * 0.1f;
    }

    public override void PoseWorld(AstronautController body)
    {
        if (model == null) return;
        model.transform.SetPositionAndRotation(gunPos, gunRot);
    }

    // ------------------------------------------------------------------ firing

    bool FirstHit(Ray ray, float maxDist, out RaycastHit best)
    {
        best = default;
        int n = Physics.RaycastNonAlloc(ray, hitBuf, maxDist, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        float bd = float.PositiveInfinity; bool any = false;
        for (int i = 0; i < n; i++)
        {
            var h = hitBuf[i];
            if (h.collider == null || h.distance >= bd) continue;
            if (Owner != null && h.collider.transform.IsChildOf(Owner.transform)) continue;
            best = h; bd = h.distance; any = true;
        }
        return any;
    }
    static readonly RaycastHit[] hitBuf = new RaycastHit[64];

    float DamageAt(float d) => pelletDamage * (d <= fullDamageRange ? 1f : Mathf.Clamp01(1 - (d - fullDamageRange) / (3 * fullDamageRange)));

    /// <summary>Fire one barrel now.</summary>
    public void Fire()
    {
        if (Owner == null || model == null) return;
        RobotDamage.EnsureAll();
        ComputePose(Owner); PoseWorld(Owner);
        Loaded--; ShotsFired++;
        Vector3 m = muzzle != null ? muzzle.position : gunPos + gunRot * Vector3.forward * 0.55f;
        Vector3 aim = AimPoint(Owner, out _);
        Vector3 dir0 = (aim - m).sqrMagnitude > 0.01f ? (aim - m).normalized : gunRot * Vector3.forward;
        // the barrels can't bend: never more than 8 deg off the bore
        Vector3 bore = gunRot * Vector3.forward;
        if (Vector3.Angle(bore, dir0) > 8f) dir0 = Vector3.RotateTowards(bore, dir0, 8f * Mathf.Deg2Rad, 0);
        recoil = 1f;
        DamageEffects.Muzzle(m, dir0);
        DamageEffects.Shot(m);

        var tally = new Dictionary<string, int>();
        Quaternion q = Quaternion.LookRotation(dir0);
        for (int i = 0; i < pelletsPerShell; i++)
        {
            // uniform over the cone's disc
            float a = Random.value * Mathf.PI * 2, rr = Mathf.Sqrt(Random.value) * Mathf.Tan(spreadDeg * Mathf.Deg2Rad);
            Vector3 d = (q * new Vector3(Mathf.Cos(a) * rr, Mathf.Sin(a) * rr, 1f)).normalized;
            string what = Pellet(new Ray(m, d));
            tally[what] = tally.TryGetValue(what, out int c) ? c + 1 : 1;
        }
        var sb = new StringBuilder();
        foreach (var kv in tally) sb.Append(sb.Length > 0 ? ", " : "").Append(kv.Value).Append(" x ").Append(kv.Key);
        LastReport = sb.ToString();
        Debug.Log($"[Shotgun] shot {ShotsFired} from {m:F2} towards {aim:F2} ({Vector3.Distance(m, aim):0.0} m): {LastReport}");
        if (Loaded <= 0) StartReload();
    }

    // One pellet: the nearest of (world collider, part hit box). Returns what it hit, for the log.
    string Pellet(Ray ray)
    {
        bool hitWorld = FirstHit(ray, range, out var hit);
        float maxD = hitWorld ? hit.distance + 0.03f : range;
        Damageable boxPart = null; float boxD = float.PositiveInfinity;
        foreach (var d in Damageable.All)
        {
            if (d == null || d.box.size.sqrMagnitude <= 0) continue;
            float t = d.RayBox(ray, maxD);
            if (t < boxD) { boxD = t; boxPart = d; }
        }
        if (boxPart != null)
        {
            Vector3 p = ray.GetPoint(boxD);
            boxPart.Hit(DamageAt(boxD), p, ray.direction, -ray.direction, boxPart.transform);
            Push(boxPart.GetComponentInParent<ArticulationBody>(), null, ray.direction, p);
            return boxPart.label + (boxPart.Destroyed ? " (destroyed)" : $" ({boxPart.health:0} hp)");
        }
        if (!hitWorld) return "nothing";
        Push(hit.articulationBody, hit.rigidbody, ray.direction, hit.point);
        var part = hit.collider.GetComponentInParent<Damageable>();
        if (part != null && (part.onlyBody == null || hit.collider.attachedArticulationBody == part.onlyBody))
        {
            part.Hit(DamageAt(hit.distance), hit.point, ray.direction, hit.normal, hit.collider.transform);
            return part.label + (part.Destroyed ? " (destroyed)" : $" ({part.health:0} hp)");
        }
        if (hit.collider.attachedArticulationBody != null || hit.collider.GetComponentInParent<RobotDamage>() != null)
        {
            // structure (rocker, bogie, frame): sparks and a dent, nothing stops working
            DamageEffects.Sparks(hit.point, Vector3.Reflect(ray.direction, hit.normal), 10);
            DamageEffects.Mark(hit.point, hit.normal, hit.collider.transform);
            return "structure " + hit.collider.attachedArticulationBody?.name;
        }
        DamageEffects.Dust(hit.point, hit.normal, new Color(0.62f, 0.52f, 0.4f));
        return hit.collider is TerrainCollider ? "ground" : hit.collider.name;
    }

    void Push(ArticulationBody ab, Rigidbody rb, Vector3 dir, Vector3 p)
    {
        // forces are applied over the next physics step: impulse / dt
        if (ab != null) ab.AddForceAtPosition(dir * pelletImpulse / Time.fixedDeltaTime, p);
        else if (rb != null && !rb.isKinematic) rb.AddForceAtPosition(dir * pelletImpulse, p, ForceMode.Impulse);
    }

    // Spent cases: physical, they bounce off the ground and lie there for a while.
    void Eject(int count)
    {
        if (model == null || count <= 0) return;
        for (int i = 0; i < count; i++)
        {
            var c = new GameObject("Spent shell");
            c.transform.SetPositionAndRotation(gunPos + gunRot * new Vector3((i - 0.5f) * 0.024f, 0.035f, 0.05f), gunRot);
            var hull = Box(c.transform, "hull", new Vector3(0, 0, 0.015f), new Vector3(0.0185f, 0.025f, 0.0185f), shellRed ??= Mat(new Color(0.65f, 0.08f, 0.06f), 0.35f), PrimitiveType.Cylinder);
            hull.transform.localRotation = Quaternion.Euler(90, 0, 0);
            var head = Box(c.transform, "head", new Vector3(0, 0, -0.008f), new Vector3(0.02f, 0.006f, 0.02f), shellBrass ??= Mat(new Color(0.78f, 0.6f, 0.25f), 0.7f, 1f), PrimitiveType.Cylinder);
            head.transform.localRotation = Quaternion.Euler(90, 0, 0);
            var col = c.AddComponent<CapsuleCollider>(); col.direction = 2; col.radius = 0.0095f; col.height = 0.065f; col.center = new Vector3(0, 0, 0.01f);
            var rb = c.AddComponent<Rigidbody>(); rb.mass = 0.008f;
            rb.velocity = (Owner != null ? Owner.Velocity : Vector3.zero) + gunRot * new Vector3((i - 0.5f) * 0.4f, 1.2f, -1.5f);
            rb.angularVelocity = Random.insideUnitSphere * 15f;
            Destroy(c, 30f);
        }
    }
    static Material shellRed, shellBrass;
}
