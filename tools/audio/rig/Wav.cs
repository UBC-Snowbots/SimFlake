using System;
using System.IO;

/// <summary>Rig helpers: write WAVs (0.4 Pa = full scale, as the game), measure level.</summary>
public static class Wav
{
    public const int SR = 48000; public const float FullScalePa = 0.4f;
    public static void Write(string path, float[] l, float[] r = null, float scale = 1f / FullScalePa)
    {
        int ch = r != null ? 2 : 1, n = l.Length;
        using (var w = new BinaryWriter(File.Create(path)))
        {
            w.Write(new[] { 'R', 'I', 'F', 'F' }); w.Write(36 + n * ch * 2); w.Write("WAVEfmt ".ToCharArray()); w.Write(16); w.Write((short)1); w.Write((short)ch);
            w.Write(SR); w.Write(SR * ch * 2); w.Write((short)(ch * 2)); w.Write((short)16); w.Write("data".ToCharArray()); w.Write(n * ch * 2);
            for (int i = 0; i < n; i++) { S(w, l[i] * scale); if (r != null) S(w, r[i] * scale); }
        }
    }
    static void S(BinaryWriter w, float v) => w.Write((short)(Math.Max(-1f, Math.Min(1f, v)) * 32767));
    public static double Rms(float[] x, int a = 0, int b = -1) { if (b < 0) b = x.Length; double s = 0; for (int i = a; i < b; i++) s += (double)x[i] * x[i]; return Math.Sqrt(s / Math.Max(1, b - a)); }
    public static double Spl(double rms) => 20 * Math.Log10(Math.Max(rms, 1e-12) / 2e-5);
}
