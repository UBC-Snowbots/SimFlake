using System;
using System.Linq;
using UnityEngine;

/// <summary>
/// The item menu: the Konami code (↑ ↑ ↓ ↓ ← → ← → B A) with the command device in hand opens a window of things to carry
/// (the double-barrel, the Mossberg 500, the M1911A1, a rock pick hammer). A click or its number key puts one in the hand; Esc closes.
/// Guns are made right here (a network client too: the host learns from its hotbar like any pickup); a hammer is a world object
/// (<see cref="HammerItem.GiveNew"/>: the multiplayer host makes it and everyone gets a copy).
/// While it is open the astronaut's keys and mouse look are off (it counts as <see cref="IsOpen"/>), the cursor is free.
/// </summary>
public partial class SimMenu
{
    public const string KonamiCode = "↑↑↓↓←→←→ba";

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void RegisterItemCode() => CommandDeviceItem.AddCode(KonamiCode, a => { if (Instance != null) Instance.OpenItemMenu(a); });

    struct MenuEntry { public string label, blurb; public Action<AstronautController> give; }

    static readonly MenuEntry[] ItemEntries =
    {
        new MenuEntry { label = ShotgunItem.Label, blurb = "Sawn-off double-barrel 12 gauge. 2 shells; R breaks it open and reloads.", give = a => GiveGun(a, ShotgunItem.Label) },
        new MenuEntry { label = ShotgunItem.PumpLabel, blurb = "Pump-action 12 gauge, 18.5\" barrel: 5 in the tube + 1. LMB fires, LMB again pumps, R loads shells one at a time.", give = a => GiveGun(a, ShotgunItem.PumpLabel) },
        new MenuEntry { label = PistolItem.Label, blurb = "Colt .45, 7 + 1, cocked and locked. Nothing is automatic: [R] slide (hold)  [Q] mag out  [Z] mag in  [F] slide stop  [G] safety  [H] hammer  [I] press check.", give = a => GiveGun(a, PistolItem.Label) },
        new MenuEntry { label = HammerItem.Label, blurb = "The URC rock pick hammer (KEILEOHO): swing with LMB, throw it, hand it to the rover.", give = HammerItem.GiveNew },
    };

    bool itemMenuOpen;
    AstronautController itemMenuFor;
    public bool ItemMenuOpen => itemMenuOpen;

    /// <summary>Open the item menu for the astronaut <paramref name="a"/> (the Konami code; tests).</summary>
    public void OpenItemMenu(AstronautController a)
    {
        if (a == null || open || a.Dead) return;
        itemMenuOpen = true; itemMenuFor = a;
        Cursor.lockState = CursorLockMode.None; Cursor.visible = true;
        Debug.Log($"[SimMenu] item menu for {a.displayName}");
    }

    public void CloseItemMenu()
    {
        if (!itemMenuOpen) return;
        itemMenuOpen = false; itemMenuFor = null;
        if (Actor.Current != null) { Cursor.lockState = CursorLockMode.Locked; Cursor.visible = false; }
    }

    /// <summary>Put item <paramref name="i"/> of the menu in the astronaut's hand (tests call it too).</summary>
    public void PickMenuItem(int i)
    {
        var a = itemMenuFor;
        CloseItemMenu();
        if (a == null || i < 0 || i >= ItemEntries.Length) return;
        Debug.Log($"[SimMenu] item menu: {ItemEntries[i].label} for {a.displayName}");
        ItemEntries[i].give(a);
    }

    /// <summary>A gun of a registered kind straight into the hand (selected), unless one is carried already (then that is selected).</summary>
    public static void GiveGun(AstronautController a, string label)
    {
        if (a == null || a.Hotbar == null || !ItemPickup.Kinds.TryGetValue(label, out var kind)) return;
        int have = a.Hotbar.items.FindIndex(it => it != null && it.itemName == label);
        if (have >= 0) { a.Hotbar.Select(have); Notify("ALREADY CARRYING THE " + label); return; }
        if (a.Hotbar.items.Count >= ActorHotbar.Slots) { Notify("HOTBAR FULL"); return; }
        var items = a.transform.Find("Items");
        if (items == null) { items = new GameObject("Items").transform; items.SetParent(a.transform, false); }
        var it = kind.Make(items);
        a.Hotbar.Refresh();
        a.Hotbar.Select(a.Hotbar.items.IndexOf(it));
        Notify("GOT THE " + label);
    }

    /// <summary>Update, before the Esc menu's key: Esc closes this instead, number keys pick. True when it had the keys.</summary>
    bool ItemMenuKeys()
    {
        if (!itemMenuOpen) return false;
        if (itemMenuFor == null || itemMenuFor.Dead || Actor.Current != itemMenuFor) { CloseItemMenu(); return false; }
        if (Input.GetKeyDown(menuKey)) { CloseItemMenu(); return true; }
        for (int i = 0; i < ItemEntries.Length; i++) if (Input.GetKeyDown(KeyCode.Alpha1 + i)) { PickMenuItem(i); return true; }
        return true;
    }

    void DrawItemMenu()
    {
        float w = 520, rowH = 64, h = 96 + ItemEntries.Length * (rowH + 6);
        var win = new Rect((viewW - w) / 2, (viewH - h) / 2, w, h);
        GUI.Box(win, GUIContent.none, sPanel);
        var inner = new Rect(win.x + 4, win.y + 4, win.width - 8, win.height - 8);
        GUI.DrawTextureWithTexCoords(inner, texGrid, new Rect(0, 0, inner.width / 32f, inner.height / 32f));
        GUI.Label(new Rect(win.x + 22, win.y + 14, w - 140, 26), "ITEMS", sHead);
        GUI.Label(new Rect(win.x + 22, win.y + 38, w - 44, 18), "CLICK ONE OR PRESS ITS NUMBER   ·   ESC CLOSES", sDim);
        if (GUI.Button(new Rect(win.xMax - 100, win.y + 14, 80, 26), "CLOSE", sSegOff)) { CloseItemMenu(); return; }
        if (sWorldOff == null) BuildTitleStyles();
        var a = itemMenuFor;
        for (int i = 0; i < ItemEntries.Length; i++)
        {
            var e = ItemEntries[i];
            bool carried = a != null && a.Hotbar != null && a.Hotbar.items.Any(it => it != null && (it.itemName == e.label || e.label == HammerItem.Label && it is HammerItem));
            string text = $"<b>{i + 1}   {e.label}</b>{(carried ? "   <color=#7a9499>(carrying)</color>" : "")}\n<size=12><color=#7a9499>{e.blurb}</color></size>";
            if (GUI.Button(new Rect(win.x + 18, win.y + 66 + i * (rowH + 6), w - 36, rowH), text, sWorldOff)) { PickMenuItem(i); return; }
        }
    }
}
