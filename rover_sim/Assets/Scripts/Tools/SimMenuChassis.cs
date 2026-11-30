using System.Linq;
using UnityEngine;

// SimMenu: the breakable chassis (ChassisBreakage): a toast when a part comes off, the ROVER AND WORLD tab's CHASSIS section
// (what is off, FIX CHASSIS, the wheel strength dial) and the live loads on ADVANCED > ROVER BODY.
public partial class SimMenu
{
    void OnChassisBroke(ChassisBreakage cb, ChassisBreakage.Joint j)
    {
        Toast($"{j.label} CAME OFF ({j.brokeBecause})  ·  FIX: ESC > ROVER AND WORLD");
    }

    ChassisBreakage CurrentChassis()
    {
        var rover = rovers.Count > 0 && roverIndex < rovers.Count && rovers[roverIndex] != null ? rovers[roverIndex].root : null;
        return rover != null ? rover.GetComponentInChildren<ChassisBreakage>() : null;
    }

    // WORLD tab, after the rover.
    void DrawChassisStatus()
    {
        var cb = CurrentChassis();
        if (cb == null || cb.joints.Count == 0) return;
        Section("CHASSIS");
        var off = cb.joints.Where(j => j.broken).ToArray();
        Row("STATE");
        GUILayout.Label(off.Length == 0 ? (cb.joints.Any(j => j.integrity < 1f) ? "<color=#ffad2e>DAMAGED</color>" : "<color=#5ddcf2>INTACT</color>")
                                        : "<color=#ff6050>OFF</color>  " + string.Join(", ", off.Select(j => j.label)), sLabel, GUILayout.Height(28));
        GUILayout.Space(12);
        if (GUILayout.Button("FIX CHASSIS", sSegOff, GUILayout.Width(140), GUILayout.Height(28))) { cb.Repair(); Toast("CHASSIS FIXED"); }
        EndRow();

        Row("WHEEL STRENGTH");
        float s = ChassisBreakage.WheelStrength;
        float n = GUILayout.HorizontalSlider(s, 0.1f, 4f, sSlider, sThumb, GUILayout.Width(220));
        if (!Mathf.Approximately(n, s)) ChassisBreakage.WheelStrength = Mathf.Round(n * 20f) / 20f;
        var wheel = cb.joints.FirstOrDefault(j => j.part == ChassisBreakage.Part.Wheel);
        GUILayout.Label($"  x{ChassisBreakage.WheelStrength:0.00}" + (wheel != null ? $"   pull-off {wheel.maxForce * ChassisBreakage.WheelStrength:0} N, bending {wheel.maxMoment * ChassisBreakage.WheelStrength:0.0} N·m" : ""),
                        sLabel, GUILayout.Height(28));
        if (!Mathf.Approximately(ChassisBreakage.WheelStrength, 1f))
        {
            GUILayout.Space(8);
            if (GUILayout.Button("RESET", sSegOff, GUILayout.Width(80), GUILayout.Height(28))) ChassisBreakage.WheelStrength = 1f;
        }
        EndRow();
        Hint("Parts come off when the load through them is more than they hold: wheels off their motor shafts first, then the camera " +
             "mast, the bogies, the rockers (strongest). Regular driving stays well below; hard drops and crashes don't. WHEEL STRENGTH " +
             "scales the wheels only (our real wheels come off in testing): lower = they come off sooner. FIX CHASSIS puts every part back.");
    }

    // ADVANCED > ROVER BODY
    void AdvChassisLoads(GameObject rover)
    {
        var cb = rover != null ? rover.GetComponentInChildren<ChassisBreakage>() : null;
        if (cb == null || cb.joints.Count == 0) return;
        Section("BREAKAGE");
        GUILayout.BeginHorizontal();
        if (GUILayout.Button("FIX CHASSIS", sSegOff, GUILayout.Width(140), GUILayout.Height(28))) { cb.Repair(); Toast("CHASSIS FIXED"); }
        GUILayout.Space(8);
        if (GUILayout.Button("RESET PEAKS", sSegOff, GUILayout.Width(140), GUILayout.Height(28))) cb.ResetPeaks();
        GUILayout.FlexibleSpace();
        GUILayout.EndHorizontal();
        Hint($"Load through each part, % of what breaks it (now / peak since the start or RESET PEAKS). Wheels: force along the axle " +
             $"and bending on the motor shaft; pivots: force and bending. Strengths are fixed multiples of the rover's weight ({cb.Weight:0} N); " +
             $"only the wheels have a dial (WHEEL STRENGTH, ROVER AND WORLD > CHASSIS, now x{ChassisBreakage.WheelStrength:0.00}).");
        foreach (var j in cb.joints)
            Readout($"<b>{j.label}</b>   now {j.load * 100,3:0} %   peak {j.peak * 100,3:0} %   " +
                    $"(holds {j.ForceLimit:0} N / {j.MomentLimit:0.0} N·m, peak {j.peakForce:0} N / {j.peakMoment:0.0} N·m)" +
                    (j.broken ? $"   <color=#ff6050>OFF: {j.brokeBecause}</color>" : j.carried ? "   <color=#ff6050>OFF (with the part it is on)</color>"
                     : j.integrity < 1f ? $"   <color=#ffad2e>shot: {j.integrity * 100:0} % strength</color>" : ""));
    }
}
