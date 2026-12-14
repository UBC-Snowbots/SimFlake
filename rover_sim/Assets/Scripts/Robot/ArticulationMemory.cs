using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Remembers how every joint of an articulation stands and moves, to put it back after a link was taken out of it or put into it
/// (SetActive, SetParent). Unity then makes the whole articulation anew, at once, and the new one starts with every joint at 0: in the next
/// physics step all links jump to where they are at 0 (a bent arm stretches out, the rover's bogies go level), while the motors still hold
/// the old angles. The links' places and drives survive. In the part that was switched off and on, Unity also matches the anchors to the links'
/// places of that moment (matchAnchors), so there 0 would be the bent pose, and the joints' stops would be somewhere else. Use:
///   var was = ArticulationMemory.Of(link);  ... take it out, switch it on again ...;  was.Restore();     // all in the same frame
/// The part that came off is remembered too (its own joints; as a root of its own it has none to the rest any more).
/// The root's solver iterations go back to the project's 6 / 1 when a link is put in (not when one is taken out): they are put back as well.
/// </summary>
public sealed class ArticulationMemory
{
    struct One { public ArticulationBody body; public bool root; public ArticulationReducedSpace q, v; public Vector3 vel, w, at; public Quaternion turn; public int iterations, velocityIterations; }
    readonly List<One> all = new List<One>();

    /// <summary>The root of the articulation this is part of (for a mounted arm: the rover's), or null.</summary>
    public static ArticulationBody Root(Component c)
    {
        ArticulationBody root = null;
        for (var t = c != null ? c.transform : null; t != null; t = t.parent)
            if (t.TryGetComponent(out ArticulationBody b) && b.isActiveAndEnabled) { root = b; if (b.isRoot) break; }
        return root;
    }

    /// <summary>The whole articulation this is in (none: an empty memory).</summary>
    public static ArticulationMemory Of(Component c)
    {
        var m = new ArticulationMemory();
        var root = Root(c);
        if (root == null) return m;
        foreach (var b in root.GetComponentsInChildren<ArticulationBody>())
            if (b.isActiveAndEnabled)
                m.all.Add(new One { body = b, root = b.isRoot, q = b.jointPosition, v = b.jointVelocity, vel = b.velocity, w = b.angularVelocity, at = b.parentAnchorPosition, turn = b.parentAnchorRotation,
                                    iterations = b.solverIterations, velocityIterations = b.solverVelocityIterations });
        return m;
    }

    /// <summary>Put it back on every body that is still there. Not on those that are a root now and weren't: the caller gives those their speed.</summary>
    public void Restore()
    {
        foreach (var o in all)
        {
            var b = o.body;
            if (b == null || !b.isActiveAndEnabled || b.isRoot != o.root) continue;
            if (o.root)
            {
                b.solverIterations = o.iterations; b.solverVelocityIterations = o.velocityIterations;
                if (!b.immovable) { b.velocity = o.vel; b.angularVelocity = o.w; }
            }
            else
            {
                // (with matchAnchors on, Unity would set them back to the links' places at once)
                if ((b.parentAnchorPosition - o.at).sqrMagnitude > 1e-12f || Quaternion.Angle(b.parentAnchorRotation, o.turn) > 0.01f)
                { b.matchAnchors = false; b.parentAnchorPosition = o.at; b.parentAnchorRotation = o.turn; }
                if (o.q.dofCount > 0 && b.dofCount == o.q.dofCount) { b.jointPosition = o.q; b.jointVelocity = o.v; }
            }
        }
    }
}
