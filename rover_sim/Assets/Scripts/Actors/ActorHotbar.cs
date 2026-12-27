using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// The items an actor carries, one slot selected at a time: keys 1-9 or the scroll wheel pick, LMB / RMB / R use it.
/// Items are <see cref="ActorItem"/> components on the actor's children, in sibling order (the prefab decides the slots);
/// the slots after them are empty, and selecting one leaves the hands empty.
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
        selected = Mathf.Clamp(selected, 0, Slots - 1);
        for (int i = 0; i < items.Count; i++) items[i].SetSelected(i == selected);
    }

    void OnDisable()
    {
        // limp or dead: nothing is held or worn (the hands start again when it is enabled)
        foreach (var it in items) if (it != null && it.WorldModel != null) it.WorldModel.SetActive(false);
    }

    /// <summary>Picks a slot. The choice counts at once (<see cref="Current"/>); the hands take a moment to put the old thing
    /// away and take the new one out (<see cref="AstronautController.ItemInHand"/>).</summary>
    public void Select(int i)
    {
        if (i < 0 || i >= Slots || i == selected) return;
        if (Current != null) Current.SetSelected(false);
        selected = i;
        if (Current != null) Current.SetSelected(true);
        SwitchedAt = Time.time;
    }

    /// <summary>A typed character: goes to the item in hand if it takes typed codes (the command device).</summary>
    public void Typed(char c, float now)
    {
        if (Current is CommandDeviceItem d) d.Typed(c, now);
    }

    void Update()
    {
        if (owner == null) return;
        bool input = owner.IsControlled && !SimMenu.IsOpen && !owner.scripted && !owner.lookLocked;
        if (input)
        {
            for (int i = 0; i < Slots; i++) if (Input.GetKeyDown(KeyCode.Alpha1 + i)) Select(i);
            float s = PropPoke.WheelCaptured ? 0 : Input.mouseScrollDelta.y;
            if (s != 0) Select((selected + (s < 0 ? 1 : -1) + Slots) % Slots);
        }
        if (input && Input.GetKeyDown(KeyCode.E))
        {
            var k = ItemPickup.Nearest(owner);
            // a network client asks the host for the world's things (the hammer): it hands it over if nobody has it
            if (k != null && SimFlake.Net.NetSession.IsClient) SimFlake.Net.NetSession.Instance.RequestPickup(k);
            else k?.PickUp(owner);
        }
        // typed codes: also while the pose wheel has the mouse (T is in the code, and fast typists still hold it on the next key)
        if (owner.IsControlled && !SimMenu.IsOpen && !owner.scripted)
        {
            // arrow keys (no characters of their own) as ↑ ↓ ← →, in the order of CommandDeviceItem.Arrows
            if (Input.GetKeyDown(KeyCode.UpArrow)) Typed('↑', Time.unscaledTime);
            if (Input.GetKeyDown(KeyCode.DownArrow)) Typed('↓', Time.unscaledTime);
            if (Input.GetKeyDown(KeyCode.LeftArrow)) Typed('←', Time.unscaledTime);
            if (Input.GetKeyDown(KeyCode.RightArrow)) Typed('→', Time.unscaledTime);
            foreach (char c in Input.inputString) Typed(c, Time.unscaledTime);
        }
        var it = Current;
        if (it == null) return;
        // used once it is in the hand; a press while it is still coming out is kept until then
        bool ready = owner.HandsReady;
        if (input)
        {
            if (Input.GetMouseButtonDown(0)) Press(1);
            if (Input.GetMouseButtonDown(1)) Press(2);
            if (Input.GetKeyDown(KeyCode.R)) Press(3);
        }
        if (pressed != 0 && (!input || pressedFor != it || Time.time - pressedAt > 0.8f)) pressed = 0;
        if (pressed != 0 && ready)
        {
            int b = pressed; pressed = 0;
            if (b == 1) it.Primary(); else if (b == 2) it.Secondary(); else it.Reload();
        }
        if (!owner.scripted) it.Held(input && ready && Input.GetMouseButton(0), input && ready && Input.GetMouseButton(1));
    }

    int pressed; float pressedAt; ActorItem pressedFor;
    void Press(int b) { pressed = b; pressedAt = Time.time; pressedFor = Current; }
}
