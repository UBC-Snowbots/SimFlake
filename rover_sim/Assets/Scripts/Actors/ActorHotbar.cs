using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The items an actor carries, one selected at a time: keys 1-9 or the scroll wheel pick, LMB / RMB use it.
/// Items are <see cref="ActorItem"/> components on the actor's children, in sibling order (the prefab decides the slots).
/// Drawn by SimMenu (actor HUD) in the menu's style.
/// </summary>
[DefaultExecutionOrder(40)]
public class ActorHotbar : MonoBehaviour
{
    public const int Slots = 9;
    public int selected;

    public readonly List<ActorItem> items = new List<ActorItem>();
    public ActorItem Current => selected >= 0 && selected < items.Count ? items[selected] : null;
    /// <summary>Time.time of the last selection change (the hands drop and come back up).</summary>
    public float SwitchedAt { get; private set; } = -10f;

    AstronautController owner;

    void Start()
    {
        owner = GetComponent<AstronautController>();
        Refresh();
    }

    /// <summary>Collect the items again (after adding one at runtime).</summary>
    public void Refresh()
    {
        items.Clear();
        foreach (var it in GetComponentsInChildren<ActorItem>(true))
        {
            if (items.Count >= Slots) break;
            it.Owner = owner;
            items.Add(it);
        }
        selected = Mathf.Clamp(selected, 0, Mathf.Max(0, items.Count - 1));
        for (int i = 0; i < items.Count; i++) items[i].SetSelected(i == selected);
    }

    public void Select(int i)
    {
        if (i < 0 || i >= items.Count || i == selected) return;
        items[selected].SetSelected(false);
        selected = i;
        items[selected].SetSelected(true);
        SwitchedAt = Time.time;
    }

    void Update()
    {
        if (owner == null || !owner.IsControlled || SimMenu.IsOpen || owner.scripted) return;
        for (int i = 0; i < Slots; i++) if (Input.GetKeyDown(KeyCode.Alpha1 + i)) Select(i);
        float s = Input.mouseScrollDelta.y;
        if (s != 0 && items.Count > 1) Select((selected + (s < 0 ? 1 : -1) + items.Count) % items.Count);
        var it = Current;
        if (it == null) return;
        if (Input.GetMouseButtonDown(0)) it.Primary();
        if (Input.GetMouseButtonDown(1)) it.Secondary();
    }
}
