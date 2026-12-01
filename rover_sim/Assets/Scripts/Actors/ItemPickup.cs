using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// An item lying in the world. An actor within <see cref="reach"/> picks it up with E (<see cref="ActorHotbar"/>): the item is
/// added to the actor's hotbar (next free slot) and selected, and the object in the world goes away. The HUD shows
/// "[E] PICK UP ..." while one is in reach. Made with <see cref="Drop"/>: a model, a box collider round it and a Rigidbody,
/// so it falls and lands like a thing.
/// </summary>
public class ItemPickup : MonoBehaviour
{
    public static readonly List<ItemPickup> All = new List<ItemPickup>();

    public string label = "ITEM";
    public float reach = 2.2f;
    /// <summary>Adds the item under the actor's Items object and returns it.</summary>
    public Func<Transform, ActorItem> make;
    /// <summary>If set, called after the item was given instead of destroying this object (a real thing that is carried,
    /// e.g. the rock pick hammer: the item holds the object itself).</summary>
    public Action<AstronautController> taken;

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
            if (d <= k.reach && d < bd) { bd = d; best = k; }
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
        k.label = label; k.make = make;
        return k;
    }
}
