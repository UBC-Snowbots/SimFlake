using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Every body part of the Quaternius modular characters (ThirdParty/Quaternius/UltimateModularMen), one entry per
/// outfit x slot. All outfits share one 62-bone skeleton, so any head goes with any body, legs and feet
/// (<see cref="CharacterLook"/> puts them on an actor's skeleton). Filled by Editor/AstronautSetup.cs;
/// Resources/Actors/CharacterParts.asset. This is what a character creator picks from.
/// </summary>
[CreateAssetMenu(menuName = "SimFlake/Character Parts")]
public class CharacterParts : ScriptableObject
{
    public enum Slot { Head, Body, Legs, Feet, Extra }

    [Serializable]
    public class Part
    {
        public string outfit;          // "Worker", "Casual2", "SpaceSuit", ...
        public Slot slot;
        public Mesh mesh;
        public Material[] materials;
        public string[] bones;         // bone names, in the mesh's bone order
        public string rootBone;
        [Tooltip("Body parts: the materials of the forearm and of the hand (for the first-person hands), -1 = unknown")]
        public int sleeveMaterial = -1, handMaterial = -1;
    }

    public List<Part> parts = new List<Part>();

    public Part Get(Slot slot, string outfit)
    {
        foreach (var p in parts) if (p.slot == slot && string.Equals(p.outfit, outfit, StringComparison.OrdinalIgnoreCase)) return p;
        return null;
    }

    /// <summary>Outfits that have a part in this slot, in library order.</summary>
    public List<string> Outfits(Slot slot)
    {
        var l = new List<string>();
        foreach (var p in parts) if (p.slot == slot && !l.Contains(p.outfit)) l.Add(p.outfit);
        return l;
    }

    static CharacterParts cached;
    public static CharacterParts Load() => cached != null ? cached : cached = Resources.Load<CharacterParts>("Actors/CharacterParts");
}
