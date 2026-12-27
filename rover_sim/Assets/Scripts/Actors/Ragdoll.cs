using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Turns an astronaut's skeleton (the Quaternius rig's bone names, see <see cref="ActorHealth.Parts"/>) into a ragdoll at
/// run time: 11 rigid bodies (pelvis, chest, head, upper and lower arms and legs) with capsule colliders sized from the
/// bones, joined by CharacterJoints, ~85 kg in all (a person in a suit). Bones in between (belly, shoulders, neck, hands,
/// feet) keep their pose relative to their parent. The bodies collide with the world (and the rover: it can drive over a
/// body) but not with each other. Used when someone dies (<see cref="ActorHealth.Die"/>) and when a living astronaut goes limp
/// (K, <c>AstronautLimp.cs</c>; <see cref="Remove"/> takes it apart again to get up): the Animator and controller must be off
/// first. On a network client the host's ragdoll arrives as bone poses (physics is the host's).
/// </summary>
public static class Ragdoll
{
    struct Seg { public string bone, parent, to; public float radius, mass; public bool sphere; }

    // bone (the body), the body it hangs from, the bone its capsule reaches to, radius (m), mass (kg)
    static readonly Seg[] Segs =
    {
        new Seg { bone = "Hips", parent = null, to = "Torso", radius = 0.16f, mass = 16f },
        new Seg { bone = "Chest", parent = "Hips", to = "Neck", radius = 0.18f, mass = 22f },
        new Seg { bone = "Head", parent = "Chest", to = "Head_end", radius = 0.15f, mass = 7f, sphere = true },
        new Seg { bone = "UpperArm.L", parent = "Chest", to = "LowerArm.L", radius = 0.065f, mass = 3f },
        new Seg { bone = "UpperArm.R", parent = "Chest", to = "LowerArm.R", radius = 0.065f, mass = 3f },
        new Seg { bone = "LowerArm.L", parent = "UpperArm.L", to = "Middle2.L", radius = 0.055f, mass = 2.5f },
        new Seg { bone = "LowerArm.R", parent = "UpperArm.R", to = "Middle2.R", radius = 0.055f, mass = 2.5f },
        new Seg { bone = "UpperLeg.L", parent = "Hips", to = "LowerLeg.L", radius = 0.085f, mass = 9f },
        new Seg { bone = "UpperLeg.R", parent = "Hips", to = "LowerLeg.R", radius = 0.085f, mass = 9f },
        new Seg { bone = "LowerLeg.L", parent = "UpperLeg.L", to = "Foot.L", radius = 0.065f, mass = 5.5f },
        new Seg { bone = "LowerLeg.R", parent = "UpperLeg.R", to = "Foot.R", radius = 0.065f, mass = 5.5f },
    };

    public static List<Rigidbody> Make(Transform skeleton, Vector3 velocity, List<(Vector3 point, Vector3 impulse)> pushes)
    {
        var bodies = new List<Rigidbody>();
        if (skeleton == null) return bodies;
        var byName = new Dictionary<string, Transform>();
        foreach (var t in skeleton.GetComponentsInChildren<Transform>(true)) if (!byName.ContainsKey(t.name)) byName[t.name] = t;
        if (!byName.ContainsKey("Hips") && byName.TryGetValue("Body", out var body)) byName["Hips"] = body;
        Transform pelvis = byName.ContainsKey("Hips") ? Pelvis(skeleton) : null;
        var rbs = new Dictionary<string, Rigidbody>();
        var cols = new List<Collider>();
        foreach (var s in Segs)
        {
            if (!byName.TryGetValue(s.bone, out var shape)) continue;
            var bone = s.parent == null && pelvis != null ? pelvis : shape;     // the body; 'shape' is where its collider goes from
            byName.TryGetValue(s.to, out var end);
            if (end == null && byName.TryGetValue(s.to.Replace("Middle2", "Wrist"), out var wrist)) end = wrist;
            Vector3 a = shape.position, b = end != null ? end.position : a + shape.up * 0.25f;
            if (s.bone.StartsWith("LowerLeg") && byName.TryGetValue(s.to + "_end", out var toe)) b = Vector3.Lerp(b, toe.position, 0.3f);
            if (s.bone.StartsWith("LowerLeg")) b += (a - b).normalized * 0.05f;      // its round end on the sole, not in the ground (that kicked the leg up)
            float scale = Mathf.Max(1e-4f, Mathf.Abs(bone.lossyScale.x));
            Collider c;
            if (s.sphere)
            {
                var sc = bone.gameObject.AddComponent<SphereCollider>();
                sc.center = bone.InverseTransformPoint((a + b) * 0.5f);
                sc.radius = s.radius / scale;
                c = sc;
            }
            else
            {
                var cc = bone.gameObject.AddComponent<CapsuleCollider>();
                Vector3 la = bone.InverseTransformPoint(a), lb = bone.InverseTransformPoint(b), d = lb - la;
                int axis = Mathf.Abs(d.x) > Mathf.Abs(d.y) ? (Mathf.Abs(d.x) > Mathf.Abs(d.z) ? 0 : 2) : (Mathf.Abs(d.y) > Mathf.Abs(d.z) ? 1 : 2);
                cc.direction = axis;
                cc.center = (la + lb) * 0.5f;
                cc.radius = s.radius / scale;
                cc.height = d.magnitude + 2 * cc.radius;
                c = cc;
            }
            var rb = bone.gameObject.AddComponent<Rigidbody>();
            rb.mass = s.mass;
            rb.drag = 0.05f; rb.angularDrag = 0.4f;
            rb.interpolation = RigidbodyInterpolation.Interpolate;
            rb.collisionDetectionMode = CollisionDetectionMode.ContinuousSpeculative;
            rb.solverIterations = 12;
            rb.velocity = velocity;
            rbs[s.bone] = rb;
            bodies.Add(rb);
            cols.Add(c);
            if (s.parent != null && rbs.TryGetValue(s.parent, out var parent))
            {
                var j = bone.gameObject.AddComponent<CharacterJoint>();
                j.connectedBody = parent;
                bool limb = s.bone.Contains("Lower");
                if (limb && byName.TryGetValue(s.parent, out var upper) && end != null)
                {
                    // knees and elbows are hinges: from straight to well bent, not the other way (the limits count from the pose now)
                    Vector3 u = (shape.position - upper.position).normalized, l = (end.position - shape.position).normalized, n = Vector3.Cross(u, l);
                    float bent = Vector3.Angle(u, l);
                    Vector3 straight = Vector3.ProjectOnPlane(skeleton.right * (s.bone.StartsWith("LowerLeg") ? 1f : -1f), l).normalized;
                    n = bent > 12f ? n.normalized : bent > 4f ? Vector3.Slerp(straight, n.normalized, (bent - 4f) / 8f) : straight;
                    if (bent < 12f && Vector3.Dot(n, straight) < 0) n = straight;
                    j.axis = bone.InverseTransformDirection(n); j.swingAxis = bone.InverseTransformDirection(l);
                    j.lowTwistLimit = new SoftJointLimit { limit = -Mathf.Max(5f, 138f - bent) };
                    j.highTwistLimit = new SoftJointLimit { limit = Mathf.Max(0f, bent - 1f) };
                    j.swing1Limit = j.swing2Limit = new SoftJointLimit { limit = 7f };
                    j.enableProjection = true; j.projectionDistance = 0.04f; j.projectionAngle = 10f;
                    j.enablePreprocessing = false;
                    continue;
                }
                j.lowTwistLimit = new SoftJointLimit { limit = limb ? -60f : -35f };
                j.highTwistLimit = new SoftJointLimit { limit = limb ? 60f : 35f };
                j.swing1Limit = new SoftJointLimit { limit = s.bone.StartsWith("UpperArm") ? 80f : 45f };
                j.swing2Limit = new SoftJointLimit { limit = s.bone.StartsWith("UpperArm") ? 60f : 30f };
                j.enableProjection = true; j.projectionDistance = 0.04f; j.projectionAngle = 10f;
                j.enablePreprocessing = false;
            }
        }
        // the parts of one body don't collide with each other (their joints hold them)
        for (int i = 0; i < cols.Count; i++) for (int k = i + 1; k < cols.Count; k++) Physics.IgnoreCollision(cols[i], cols[k]);
        // each part carries on at the speed the animation had it at (a swinging leg swings on)
        var self = skeleton.GetComponentInParent<AstronautController>();
        if (self != null) self.PassOnMotion(bodies, velocity);
        // this rig's feet hang from the root, not from the shins (they are IK targets): hold them on the shins' ends
        if (!skeleton.TryGetComponent(out RagdollFeet rf)) rf = skeleton.gameObject.AddComponent<RagdollFeet>();
        rf.Hold(byName);
        // the shots that killed push the part they hit
        if (pushes != null) foreach (var (p, imp) in pushes) Push(bodies, p, imp);
        return bodies;
    }

    /// <summary>The bone the pelvis body goes on: the topmost skinned bone above the hips ("Body" in this rig). A skinned
    /// bone left standing stretches the mesh up to where the person stood. Its collider is still round the hips.</summary>
    public static Transform Pelvis(Transform skeleton)
    {
        if (skeleton == null) return null;
        Transform hips = null, body = null;
        foreach (var t in skeleton.GetComponentsInChildren<Transform>(true))
        {
            if (hips == null && t.name == "Hips") hips = t;
            if (body == null && t.name == "Body") body = t;
        }
        if (hips == null) hips = body;
        if (hips == null) return null;
        var actor = skeleton.GetComponentInParent<CharacterLook>();
        var used = new HashSet<Transform>();
        foreach (var smr in (actor != null ? actor.transform : skeleton).GetComponentsInChildren<SkinnedMeshRenderer>(true))
            foreach (var b in smr.bones) if (b != null) used.Add(b);
        var pelvis = hips;
        while (pelvis.parent != null && pelvis.parent != skeleton && used.Contains(pelvis.parent)) pelvis = pelvis.parent;
        return pelvis;
    }

    /// <summary>An impulse at a point: on the body whose centre of mass is nearest (a shot, a push).</summary>
    public static void Push(List<Rigidbody> bodies, Vector3 point, Vector3 impulse)
    {
        Rigidbody best = null; float bd = float.PositiveInfinity;
        foreach (var rb in bodies) { if (rb == null) continue; float d = (rb.worldCenterOfMass - point).sqrMagnitude; if (d < bd) { bd = d; best = rb; } }
        if (best != null) best.AddForceAtPosition(impulse, point, ForceMode.Impulse);
    }

    /// <summary>Take a ragdoll apart again (getting up): joints, colliders and bodies go, the bones stay where they lie.
    /// At once, so nothing simulates them after the animation has them back.</summary>
    public static void Remove(List<Rigidbody> bodies)
    {
        foreach (var rb in bodies) if (rb != null) { var rf = rb.GetComponentInParent<RagdollFeet>(); if (rf != null) rf.LetGo(); break; }
        foreach (var rb in bodies) if (rb != null) foreach (var j in rb.GetComponents<CharacterJoint>()) Object.DestroyImmediate(j);
        foreach (var rb in bodies)
        {
            if (rb == null) continue;
            foreach (var c in rb.GetComponents<Collider>()) Object.DestroyImmediate(c);
            Object.DestroyImmediate(rb);
        }
        bodies.Clear();
    }
}
