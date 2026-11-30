using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Every body part of the Quaternius modular characters, one entry per body type x outfit x slot:
/// "Masculine" = ThirdParty/Quaternius/UltimateModularMen, "Feminine" = ThirdParty/Quaternius/UltimateModularWomen
/// (body types are named for the build, not for who plays them: any look is anyone's).
/// Within a body type all outfits share one skeleton, so any head goes with any body, legs and feet
/// (<see cref="CharacterLook"/> puts them on an actor's skeleton). The two packs' skeletons have the same 62 bone names
/// in the same order but different rest poses (the women's hips sit 11 cm higher, shoulders and hips are narrower,
/// shoulder, leg and thumb bones are rolled up to 90 deg), so parts can't cross body types and each type has its own
/// skeleton and clips (<see cref="Rig"/>). Filled by Editor/AstronautSetup.cs; Resources/Actors/CharacterParts.asset.
/// This is what a character creator picks from.
/// </summary>
[CreateAssetMenu(menuName = "SimFlake/Character Parts")]
public class CharacterParts : ScriptableObject
{
    public enum Slot { Head, Body, Legs, Feet, Extra }

    public const string DefaultBodyType = "Masculine";

    [Serializable]
    public class Part
    {
        [Tooltip("Which pack (skeleton) the part belongs to: Masculine / Feminine")]
        public string bodyType = DefaultBodyType;
        public string outfit;          // "Worker", "Casual", "SpaceSuit", ...
        public Slot slot;
        public Mesh mesh;
        public Material[] materials;
        public string[] bones;         // bone names, in the mesh's bone order
        public string rootBone;
        [Tooltip("Body parts: the materials of the forearm and of the hand (for the first-person hands), -1 = unknown")]
        public int sleeveMaterial = -1, handMaterial = -1;
    }

    /// <summary>A body type's skeleton (an imported model with an Animator) and its locomotion clips.</summary>
    [Serializable]
    public class Rig
    {
        public string bodyType = DefaultBodyType;
        public GameObject model;
        public AnimationClip idle, walk, run, runBack, runLeft, runRight;
        [Tooltip("Ground speed (m/s) at which each clip's feet don't slide: measured from the clips by AstronautSetup")]
        public float walkClipSpeed = 1.3f, runClipSpeed = 3.5f, backClipSpeed = 3f, sideClipSpeed = 3f;
    }

    public List<Part> parts = new List<Part>();
    public List<Rig> rigs = new List<Rig>();

    static bool Is(string a, string b) => string.Equals(string.IsNullOrEmpty(a) ? DefaultBodyType : a, string.IsNullOrEmpty(b) ? DefaultBodyType : b, StringComparison.OrdinalIgnoreCase);

    public Part Get(Slot slot, string outfit, string bodyType = DefaultBodyType)
    {
        foreach (var p in parts)
            if (p.slot == slot && Is(p.bodyType, bodyType) && string.Equals(p.outfit, outfit, StringComparison.OrdinalIgnoreCase)) return p;
        return null;
    }

    /// <summary>Outfits of a body type that have a part in this slot, in library order.</summary>
    public List<string> Outfits(Slot slot, string bodyType = DefaultBodyType)
    {
        var l = new List<string>();
        foreach (var p in parts) if (p.slot == slot && Is(p.bodyType, bodyType) && !l.Contains(p.outfit)) l.Add(p.outfit);
        return l;
    }

    /// <summary>Body types that have parts, in library order.</summary>
    public List<string> BodyTypes()
    {
        var l = new List<string>();
        foreach (var p in parts)
        {
            string b = string.IsNullOrEmpty(p.bodyType) ? DefaultBodyType : p.bodyType;
            if (!l.Exists(x => Is(x, b))) l.Add(b);
        }
        return l;
    }

    public Rig GetRig(string bodyType)
    {
        foreach (var r in rigs) if (Is(r.bodyType, bodyType)) return r;
        return null;
    }

    static CharacterParts cached;
    public static CharacterParts Load() => cached != null ? cached : cached = Resources.Load<CharacterParts>("Actors/CharacterParts");
}
