using UnityEngine;

/// <summary>
/// The soil pushing back on one link of the arm that is in it (<see cref="SoilTools"/> has one per part). A joint between the link and a
/// point of the soil, with a limit to its force: held below what the soil can carry (<see cref="SoilTool.Result"/>) the soil is a stiff
/// spring, over it the soil gives way and the point comes along. So the solver itself finds how hard the soil must push to stop the
/// link: forces added from outside are unstable on a finger of 76 g (claude/arm-soil-plan.md, "The forces").
/// The drives act along the soil point's own axes (measured: not the link's, as long as swapBodies is off; with it the force even had the
/// wrong sign here). Each axis has its own limit, so the point is turned to have x along the sideways force: else a diagonal drag gets up to 41 % too much.
/// Every physics step: <see cref="Read"/> (what the soil did in the last one), then <see cref="Set"/> or <see cref="Release"/> for the next.
/// </summary>
public sealed class SoilPush
{
    /// <summary>N/m: the soil before it gives way. An estimate, stiff against the arm (3-4 N/mm at the gripper): 60 N move it 1.2 mm.</summary>
    public const float Stiffness = 5e4f;
    /// <summary>N s/m, 0.6 of critical for 0.5 kg.</summary>
    public const float Damping = 95f;
    /// <summary>s: smoothing of where the force acts. The footprint's middle jumps by parts of a cell.</summary>
    const float PointTime = 0.04f;
    /// <summary>Limit across the sideways force, as a part of the one along it: enough to steer it round, little enough not to add up.</summary>
    const float Across = 0.3f;
    /// <summary>m in one physics step: it was put somewhere else, it didn't move there.</summary>
    const float Jump = 0.05f;
    /// <summary>m sideways after which the soil under the link is other soil: it no longer holds what it held.</summary>
    const float Forget = 0.01f;
    /// <summary>m of motion after which the soil's limits are the new ones. They come from the way the link is moving right now, at rest that
    /// is rounding noise: limits that jump by half have it stick and slip. Straight down they count at once.</summary>
    const float Renew = 0.003f, RenewDown = 2e-4f;

    /// <summary>Its objects are called this + the link (not for the network: <c>NetWorld.Synced</c>).</summary>
    public const string ObjectName = "soil holding ";

    readonly ArticulationBody body;
    readonly GameObject go; readonly ConfigurableJoint joint;
    ArmLinkContacts contacts;
    bool on;
    Vector3 strain;                     // m, the soil's point - the link's
    Vector3 local;                      // the link's point, in its frame
    Vector3 pos; Quaternion rot;        // the link, one physics step ago
    Vector3 went;                       // how far the link's point moved in the last physics step
    SoilTool.Result soil;               // what the soil can hold, the last time the link was in it
    float carry, drag;                  // N, its limits down and sideways, smoothed over the way
    Travel travel;
    float held, deepest;                // the push the soil held at the lowest point so far, N, and where that was
    float capY, capH;
    Quaternion turn = Quaternion.identity;      // x along the sideways force

    /// <summary>What the soil did to the link in the last physics step, N (world), and where.</summary>
    public Vector3 Force { get; private set; }
    public Vector3 Point { get; private set; }
    /// <summary>The link was put somewhere else (a rover stood up again): what is known about the soil round it is of no use.</summary>
    public bool Jumped { get; private set; }
    /// <summary>W: what the soil took in the last physics step by giving way (the force at its limit x how far its point came along with the link),
    /// not the springing in and out below the limit. Sideways (shear: the scrape) and down/up (pressing in) apart. For the sound (<see cref="ArmSound"/>).</summary>
    public float ShearPower { get; private set; }
    public float PressPower { get; private set; }

    public SoilPush(string name, ArticulationBody body)
    {
        this.body = body;
        go = new GameObject(ObjectName + name);
        go.transform.position = body.transform.position;
        var rb = go.AddComponent<Rigidbody>();
        rb.isKinematic = true; rb.useGravity = false; rb.detectCollisions = false;
        joint = go.AddComponent<ConfigurableJoint>();
        joint.autoConfigureConnectedAnchor = false;
        joint.enableCollision = true;       // (false would have PhysX look through all the arm's collision pairs again)
        joint.axis = Vector3.right; joint.secondaryAxis = Vector3.up;
        joint.anchor = Vector3.zero;
        joint.xMotion = joint.yMotion = joint.zMotion = ConfigurableJointMotion.Free;
        joint.angularXMotion = joint.angularYMotion = joint.angularZMotion = ConfigurableJointMotion.Free;
        joint.connectedArticulationBody = body;
        Drives(0, 0);
    }

    static JointDrive Drive(float cap) => new JointDrive { positionSpring = cap > 0 ? Stiffness : 0, positionDamper = cap > 0 ? Damping : 0, maximumForce = cap };
    void Drives(float y, float h) { capY = y; capH = h; joint.yDrive = Drive(y); joint.xDrive = Drive(h); joint.zDrive = Drive(Across * h); }

    /// <summary>What the soil did in the last physics step. (PhysX doesn't say: a drive's force isn't in Joint.currentForce.)</summary>
    public void Read(float dt)
    {
        Force = Vector3.zero;
        if (!on || body == null) return;
        var t = body.transform;
        Vector3 p = t.position + t.rotation * local, step = p - (pos + rot * local);
        pos = t.position; rot = t.rotation;
        if (step.sqrMagnitude > Jump * Jump) { Release(); Jumped = true; return; }
        strain -= step; went = step;
        // the solver's spring and damper act with the step's end; by positions: the speeds PhysX reports are off by cm/s here
        Vector3 f = Quaternion.Inverse(turn) * (Stiffness * strain - Damping / dt * step);
        Force = turn * new Vector3(Mathf.Clamp(f.x, -capH, capH), Mathf.Clamp(f.y, -capY, capY), Mathf.Clamp(f.z, -Across * capH, Across * capH));
        Point = p;
        if (contacts == null && !body.TryGetComponent(out contacts)) return;
        contacts.AddForce(p, Force, "soil");
    }

    /// <summary>What the soil can do in the next physics step.</summary>
    public void Set(in SoilTool.Result s, float dt)
    {
        Jumped = false; ShearPower = PressPower = 0;
        if (body == null) { Release(); return; }
        var t = body.transform;
        if (s.inSoil) soil = s;
        // pressed into the soil it springs back by a fraction of a mm when the push lets up, out of the print it made: still held
        else if (!on || strain.y <= 0) { Release(); return; }
        Vector3 at = Quaternion.Inverse(t.rotation) * (soil.point - t.position);
        if (!on)
        {
            on = true; strain = Vector3.zero; local = at; pos = t.position; rot = t.rotation;
            went = soil.velocity * dt; held = 0; deepest = float.MaxValue; travel = default;
            carry = soil.bearing; drag = soil.drag;
        }
        else local += (at - local) * Mathf.Min(1, dt / PointTime);      // the strain stays: the force doesn't jump as its point moves

        // pushing down: what the soil carries there, or what it carried already at the lowest point (springing back takes nothing off that)
        if (strain.y <= 0 || s.inSoil && s.lowest < deepest - 1e-4f) { held = 0; deepest = soil.lowest; }
        var (side, down) = travel.Add(went); float renew = side / Renew + down / RenewDown;
        carry += ((s.inSoil ? s.bearing : 0) - carry) * Mathf.Min(1, renew);
        drag += (soil.drag - drag) * Mathf.Min(1, (side + down) / Renew);
        held *= Mathf.Max(0, 1 - side / Forget);
        float bearing = held = Mathf.Max(carry, held);

        // over what the soil holds, it gives way: the strain stops growing
        Vector3 f = Stiffness * strain;
        float fy = f.y;
        f.y = Mathf.Clamp(f.y, -soil.pullOut, bearing);
        float h = drag + Mathf.Tan(soil.ground.frictionAngle * Mathf.Deg2Rad * 2 / 3) * Mathf.Max(0, f.y);
        float fh = Mathf.Sqrt(f.x * f.x + f.z * f.z);
        var flat = Vector2.ClampMagnitude(new Vector2(f.x, f.z), h);
        // given way: the limit x the distance the soil's point is moved along (it stays put below the limit)
        if (dt > 0) { ShearPower = fh > h ? h * (fh - h) / Stiffness / dt : 0; PressPower = Mathf.Abs(f.y) * Mathf.Abs(fy - f.y) / Stiffness / dt; }
        strain = new Vector3(flat.x, f.y, flat.y) / Stiffness;
        // one limit per axis: the one for the side it will be on at the end of the step
        float y = strain.y - went.y > 0 ? bearing : soil.pullOut;

        if (flat.sqrMagnitude > 0.25f) turn = Quaternion.Euler(0, -Mathf.Atan2(flat.y, flat.x) * Mathf.Rad2Deg, 0);       // (below 0.5 N: keep it)
        go.transform.SetPositionAndRotation(t.position + t.rotation * local + strain, turn);       // put there, not moved there: it has no speed
        joint.connectedAnchor = t.InverseTransformPoint(t.position + t.rotation * local);
        Drives(y, h);
    }

    public void Release()
    {
        ShearPower = PressPower = 0;
        if (!on) return;
        on = false; strain = Vector3.zero;
        if (joint != null) Drives(0, 0);
    }

    public void Destroy()
    {
        on = false; Force = Vector3.zero; ShearPower = PressPower = 0;
        if (go == null) return;
        Drives(0, 0); go.SetActive(false);      // now: Destroy waits for the end of the frame, physics steps later
        Object.Destroy(go);
    }
}

/// <summary>How far a thing in the soil has really gone, not how much it trembles: a solver's jitter of a few um per step adds up to mm per second, and soil that forgets
/// what it held over that lets a pressed finger creep. Counts what goes beyond <see cref="Slack"/> from where it was.</summary>
public struct Travel
{
    const float Slack = 2e-4f;
    Vector3 net;
    /// <summary>A step, m; returns how far that took it sideways and down.</summary>
    public (float side, float down) Add(Vector3 step)
    {
        net += step;
        float flat = Mathf.Sqrt(net.x * net.x + net.z * net.z), side = Mathf.Max(0, flat - Slack), down = Mathf.Max(0, -net.y - Slack);
        if (side > 0) { net.x *= Slack / flat; net.z *= Slack / flat; }
        net.y = Mathf.Clamp(net.y, -Slack, Slack);
        return (side, down);
    }
}
