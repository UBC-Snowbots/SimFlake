using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Keeps a limp body's feet on its legs (part of <see cref="Ragdoll"/>). In the Quaternius rig the foot bones are children of
/// the root (targets for leg IK), so without this they stay at the pelvis' height and distance while the shins swing, and
/// the shoes stretch between the two. Each foot follows its shin from where it was when the body went limp, easing into a
/// relaxed ankle (toes a little pointed), and its toes don't go into the ground.
/// </summary>
[DefaultExecutionOrder(-20)]   // before anything that reads the bones (network snapshots, the view in a limp body's eyes)
public class RagdollFeet : MonoBehaviour
{
    class Foot { public Transform shin, end, foot, toe; public Quaternion rel; public Vector3 bend; public float t, lift; }
    readonly Foot[] feet = { new Foot(), new Foot() };
    readonly RaycastHit[] hits = new RaycastHit[8];
    bool on;
    const float Relax = 32f;        // deg: a relaxed ankle points the toes

    public void Hold(Dictionary<string, Transform> bones)
    {
        for (int k = 0; k < 2; k++)
        {
            string s = k == 0 ? "L" : "R"; var f = feet[k];
            if (!bones.TryGetValue("LowerLeg." + s, out f.shin) || !bones.TryGetValue("LowerLeg." + s + "_end", out f.end)
                || !bones.TryGetValue("Foot." + s, out f.foot) || !bones.TryGetValue("Foot." + s + "_end", out f.toe)) { on = false; return; }
            f.rel = Quaternion.Inverse(f.shin.rotation) * f.foot.rotation;
            Vector3 toe = f.toe.position - f.foot.position, down = f.end.position - f.shin.position;
            f.bend = Quaternion.Inverse(f.shin.rotation) * Vector3.Cross(toe, down).normalized;       // turns the toes towards the shin's direction
            f.t = f.lift = 0;
        }
        on = enabled = true;
    }

    void LateUpdate() { if (on) Pose(Time.deltaTime); }

    void Pose(float dt)
    {
        foreach (var f in feet)
        {
            if (f.shin == null || f.foot == null) { on = false; return; }
            f.t = Mathf.Min(1f, f.t + dt / 0.35f);
            float ease = f.t * f.t * (3f - 2f * f.t);
            Vector3 axis = f.shin.rotation * f.bend;
            f.foot.SetPositionAndRotation(f.end.position, Quaternion.AngleAxis(Relax * ease, axis) * f.shin.rotation * f.rel);
            // toes against the ground: the ankle gives
            Vector3 a = f.foot.position, toe = (f.toe.position - a).normalized * 0.2f;
            int n = Physics.RaycastNonAlloc(a + Vector3.up * 0.25f + toe, Vector3.down, hits, 0.6f, ~0, QueryTriggerInteraction.Ignore);
            float gy = float.NegativeInfinity, want = 0;
            for (int i = 0; i < n; i++) if (hits[i].point.y > gy && !hits[i].collider.transform.IsChildOf(transform)) gy = hits[i].point.y;
            if (a.y + toe.y < gy + 0.03f)
                want = Mathf.Clamp((Mathf.Asin(Mathf.Clamp((gy + 0.03f - a.y) / 0.2f, -1f, 0.95f)) - Mathf.Asin(Mathf.Clamp(toe.y / 0.2f, -1f, 1f))) * Mathf.Rad2Deg, 0f, 70f);
            f.lift = Mathf.Lerp(f.lift, want, 1f - Mathf.Exp(-dt * 22f));
            Vector3 side = Vector3.Cross(toe, Vector3.up);
            if (f.lift > 0.1f && side.sqrMagnitude > 1e-6f) f.foot.rotation = Quaternion.AngleAxis(f.lift, side.normalized) * f.foot.rotation;
        }
    }

    /// <summary>The body gets up: the animation has the feet again.</summary>
    public void LetGo() { on = enabled = false; }
}
