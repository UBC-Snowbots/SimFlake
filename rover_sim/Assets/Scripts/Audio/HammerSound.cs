using System.Linq;
using SimFlake.Audio;
using UnityEngine;
using static SimAudio;

/// <summary>
/// A <see cref="RockPickHammer"/> (part Props): its head, shank and grip each ring the bending modes that move there (<see cref="RockPickHammer.modes"/>, from a beam FE of its
/// shape). How long the contact lasts decides which of them sound (<see cref="Ring.Time"/>): 0.05-0.1 ms on concrete, steel or rock: a clang; 1 ms and up in soil or on the rubber
/// grip: a thud; what it hits answers too (<see cref="StruckVoices"/>). Scraping: friction power, as the tips of the rough surfaces knocking the head.
/// Levels = energy x efficiency (fields on the hammer, estimates). The source sits at the hammer's centre of mass.
/// </summary>
public class HammerSound : SoundSource
{
    RockPickHammer hammer; ImpactVoices v; bool sliding; Stuff on = Stuff.Concrete; float grain;
    /// <summary>What touches: a corner or edge of the head, the shank's side, the grip's curve, m.</summary>
    static readonly float[] Radius = { 0.004f, 0.006f, 0.015f };

    public void Init(RockPickHammer h)
    {
        hammer = h;
        var m = h.modes != null && h.modes.Length > 0 ? h.modes : RockPickHammer.DefaultModes;
        float[] Of(int part) => HammerVoices.Modes(m.Select(q => (q.hz, q.decayMs, part == 0 ? q.head : part == 1 ? q.shank : q.grip)).ToArray(), part);
        // ringEfficiency: share of the blow's energy that would be radiated if it were infinitely sharp and everything it rings were as good a radiator as a
        // plate; a hammer is a thin bar, about a tenth
        v = new ImpactVoices(synth, (int)Part.Props, h.ringEfficiency * 0.1f, Of(0), Of(1), Of(2));
        v.Efficiency(2, h.ringEfficiency * 0.03f);      // the rubber soaks it up
        transform.localPosition = h.ComputedCentreOfMass;
    }

    public void Impact(RockPickHammer.Impact e)
    {
        on = Surfaces.Of(e.other, e.point, out grain); int p = (int)e.part;
        v.radius = Radius[p];
        v.Hit(p, Mathf.Min(e.joules, 60), hammer.EffectiveMassAt(e.point, Vector3.up), Mathf.Max(e.speed, 0.1f), p == 2 ? Stuff.Rubber : Stuff.Steel, on, grain);
    }

    public void Step()
    {
        if (hammer == null) return;
        float s = hammer.SteelScrapeWatts, g = hammer.GripScrapeWatts;
        if (s + g < 2e-3f) { if (sliding) { v.Slide(0, 0, 0, Stuff.Steel, on); sliding = false; } return; }
        if (!sliding) { sliding = true; if (hammer.OnGround) on = Surfaces.Ground(transform.position, out grain); }
        // scrapeEfficiency's default (2e-3) is ImpactVoices' own
        float k = hammer.scrapeEfficiency / 2e-3f;
        if (s >= g * 0.1f) v.Slide(0, s * k, hammer.SteelSlideSpeed, Stuff.Steel, on); else v.Slide(0, g * k, 0.1f, Stuff.Rubber, on);
    }
}
