using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// An item lying in the world. An actor within <see cref="reach"/> picks it up with E (<see cref="ActorHotbar"/>): the item is
/// added to the actor's hotbar (next free slot) and selected, and the object in the world goes away. The HUD shows
/// "[E] PICK UP ..." while one is in reach (unless <see cref="hidden"/>). With <see cref="needsAim"/> the crosshair (the eye's
/// ray) must also be on it. Made with <see cref="Drop"/>: a model, a box collider round it and a Rigidbody,
/// so it falls and lands like a thing.
/// </summary>
public class ItemPickup : MonoBehaviour
{
    public static readonly List<ItemPickup> All = new List<ItemPickup>();

    public string label = "ITEM";
    public float reach = 2.2f;
    /// <summary>No "[E] PICK UP" prompt on the HUD (an easter egg: you have to know).</summary>
    public bool hidden;
    /// <summary>Only when the crosshair is on it (the eye's ray hits one of its colliders first), not just in reach.</summary>
    public bool needsAim;
    /// <summary>Adds the item under the actor's Items object and returns it.</summary>
    public Func<Transform, ActorItem> make;
    /// <summary>If set, called after the item was given instead of destroying this object (a real thing that is carried,
    /// e.g. the rock pick hammer: the item holds the object itself).</summary>
    public Action<AstronautController> taken;
    /// <summary>Made at run time by <see cref="Drop"/> (not built with the world): multiplayer shares it by id (NetItems).</summary>
    public bool Runtime;
    /// <summary>Network client: the host's id of the thing this is a copy of (E asks the host for it); 0 otherwise.</summary>
    [NonSerialized] public int NetId;
    /// <summary>Who it was dropped for (a player's name), so typing the code again replaces only that one.</summary>
    [NonSerialized] public string DroppedFor;

    /// <summary>A kind of item that can lie in the world and be carried (the shotgun; more weapons later): how to give it to
    /// an actor, its model, its mass. Registered by the item's class; used to drop one where a person dies, to show it on
    /// other players' astronauts, and to make the copies a network client sees.</summary>
    public sealed class Kind { public string Label; public Func<Transform, ActorItem> Make; public Func<GameObject> Model; public float Mass = 2f; }
    public static readonly Dictionary<string, Kind> Kinds = new Dictionary<string, Kind>();
    public static void RegisterKind(string label, Func<Transform, ActorItem> make, Func<GameObject> model, float mass)
        => Kinds[label] = new Kind { Label = label, Make = make, Model = model, Mass = mass };

    /// <summary>Drop an item of a registered kind into the world (a person died holding it); null if it isn't one.</summary>
    public static ItemPickup DropKind(string label, Vector3 position, Quaternion rotation, Vector3 velocity)
    {
        if (string.IsNullOrEmpty(label) || !Kinds.TryGetValue(label, out var k)) return null;
        var model = k.Model();
        if (model == null) return null;
        var p = Drop(model, label, k.Make, position, rotation, k.Mass);
        if (p.TryGetComponent(out Rigidbody rb)) rb.velocity = velocity;
        Debug.Log($"[ItemPickup] {label} dropped at {position:F2}");
        return p;
    }

    void OnEnable() { All.Add(this); }
    void OnDisable() { All.Remove(this); }

    /// <summary>The nearest pickup the actor can reach, or null.</summary>
    public static ItemPickup Nearest(AstronautController a)
    {
        if (a == null) return null;
        Vector3 p = a.transform.position + Vector3.up * 0.6f;
        ItemPickup best = null; float bd = float.PositiveInfinity;
        foreach (var k in All)
        {
            if (k == null || k.make == null) continue;
            float d = Vector3.Distance(p, k.transform.position);
            if (d <= k.reach && d < bd && (!k.needsAim || Aimed(a) == k)) { bd = d; best = k; }
        }
        return best;
    }

    static readonly RaycastHit[] aimBuf = new RaycastHit[16];
    const float AimRange = 3f, AimSlack = 0.05f;
    /// <summary>The pickup under the crosshair, or null. The eye's ray (the actor's own colliders skipped): its first hit if
    /// that is a pickup; else a 5 cm cast finds pickups just beside the ray (a hammer lying flat is 3 cm tall) as long as
    /// they aren't behind what the ray hits (a wall in between).</summary>
    static ItemPickup Aimed(AstronautController a)
    {
        if (a.Look == null) return null;
        var ray = new Ray(a.Look.position, a.Look.forward);
        int n = Physics.RaycastNonAlloc(ray, aimBuf, AimRange, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        Collider first = null; float wall = AimRange;
        for (int i = 0; i < n; i++)
            if (!aimBuf[i].collider.transform.IsChildOf(a.transform) && aimBuf[i].distance < wall) { wall = aimBuf[i].distance; first = aimBuf[i].collider; }
        var direct = first != null ? first.GetComponentInParent<ItemPickup>() : null;
        if (direct != null) return direct;
        n = Physics.SphereCastNonAlloc(ray, AimSlack, aimBuf, AimRange, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        ItemPickup best = null; float bd = float.PositiveInfinity;
        for (int i = 0; i < n; i++)
        {
            var h = aimBuf[i];
            if (h.distance <= 0f || h.distance > wall + AimSlack || h.distance >= bd || h.collider.transform.IsChildOf(a.transform)) continue;
            var k = h.collider.GetComponentInParent<ItemPickup>();
            if (k != null) { bd = h.distance; best = k; }
        }
        return best;
    }

    /// <summary>Give the item to the actor (selected), remove this from the world.</summary>
    public ActorItem PickUp(AstronautController a)
    {
        if (a == null || a.Hotbar == null || make == null) return null;
        if (a.Hotbar.items.Count >= ActorHotbar.Slots) { SimMenu.Notify("HOTBAR FULL"); return null; }
        var items = a.transform.Find("Items");
        if (items == null) { items = new GameObject("Items").transform; items.SetParent(a.transform, false); }
        var it = make(items);
        a.Hotbar.Refresh();
        a.Hotbar.Select(a.Hotbar.items.IndexOf(it));
        a.PickUpFrom(it, transform.position, transform.rotation);   // the hand still has to get there: it stays lying until then
        Debug.Log($"[ItemPickup] {a.displayName} picked up {label}");
        SimMenu.Notify($"PICKED UP {label}");
        make = null;
        if (taken != null) taken(a); else Destroy(gameObject);
        return it;
    }

    /// <summary>Put an item in the world: 'model' becomes a physical object (box collider round its renderers, Rigidbody).</summary>
    public static ItemPickup Drop(GameObject model, string label, Func<Transform, ActorItem> make, Vector3 position, Quaternion rotation, float mass = 2f)
    {
        var go = new GameObject("Pickup: " + label);
        go.transform.SetPositionAndRotation(position, rotation);
        model.transform.SetParent(go.transform, false);
        foreach (var c in model.GetComponentsInChildren<Collider>()) Destroy(c);
        // box round the renderers, in the pickup's frame
        var b = new Bounds(); bool first = true;
        foreach (var r in model.GetComponentsInChildren<Renderer>())
        {
            if (!(r is MeshRenderer) || !r.TryGetComponent(out MeshFilter mf) || mf.sharedMesh == null) continue;
            var mb = mf.sharedMesh.bounds;
            for (int i = 0; i < 8; i++)
            {
                var corner = mb.center + Vector3.Scale(mb.extents, new Vector3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1));
                var p = go.transform.InverseTransformPoint(r.transform.TransformPoint(corner));
                if (first) { b = new Bounds(p, Vector3.zero); first = false; } else b.Encapsulate(p);
            }
        }
        var box = go.AddComponent<BoxCollider>();
        box.center = b.center; box.size = Vector3.Max(b.size, Vector3.one * 0.02f);
        var rb = go.AddComponent<Rigidbody>();
        rb.mass = mass;
        rb.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        var k = go.AddComponent<ItemPickup>();
        k.label = label; k.make = make; k.Runtime = true;
        return k;
    }
}
