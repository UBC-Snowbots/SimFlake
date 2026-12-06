using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// The host's soil (<see cref="SoilField"/>: ruts, prints, stones pressed in) for the clients, tile by tile. A tile is
    /// 64 x 64 cells: deformation as int16 0.1 mm, disturbance as a byte. A tile that changed goes out as the difference from
    /// what was sent last (cells that didn't change are zeros: deflated, a tile under a wheel is a few hundred bytes), at most
    /// every <see cref="Interval"/> s; a player who joins gets every tile as last sent, whole, and the differences after that.
    /// The undisturbed ground is the same on every machine (built from the terrain), so only the changes travel. Both ends
    /// must use the same cell size: the client takes the host's soil quality (<see cref="SoilWorld.PendingQuality"/>).
    /// </summary>
    public sealed class NetSoilHost
    {
        public const float Interval = 0.25f;
        public const int MaxPerFlush = 32;
        const int N = SoilField.TileSize * SoilField.TileSize;
        SoilField hooked;
        readonly HashSet<SoilField.Tile> dirty = new HashSet<SoilField.Tile>();
        readonly List<SoilField.Tile> batch = new List<SoilField.Tile>();
        sealed class Last { public int tx, tz; public readonly short[] d = new short[N]; public readonly byte[] m = new byte[N]; }
        readonly Dictionary<long, Last> last = new Dictionary<long, Last>();
        float nextFlush;
        public int Sent { get; private set; }
        public long BytesSent { get; private set; }

        public void Clear() { Unhook(); dirty.Clear(); last.Clear(); }

        void Unhook() { if (hooked != null) hooked.TileChanged -= OnTile; hooked = null; }
        void OnTile(SoilField.Tile t) { if (t.d != null) dirty.Add(t); }
        static long Key(int tx, int tz) => ((long)tx << 32) ^ (uint)tz;

        /// <summary>Follow the current soil grid (a new one after a quality change). True when it is another one than before.</summary>
        public bool Hook()
        {
            var w = SoilWorld.Instance;
            var f = w != null && w.Active ? w.Field : null;
            if (f == hooked) return false;
            Unhook(); dirty.Clear(); last.Clear();
            hooked = f;
            if (f == null) return true;
            f.TileChanged += OnTile;
            foreach (var t in f.Tiles) if (t.touched && t.d != null) dirty.Add(t);      // changed before we looked
            return true;
        }

        /// <summary>Tiles due now (at most <see cref="MaxPerFlush"/>), or none before the interval is up.</summary>
        public List<SoilField.Tile> Due(float now)
        {
            batch.Clear();
            if (now < nextFlush || dirty.Count == 0) return batch;
            nextFlush = now + Interval;
            foreach (var t in dirty) { batch.Add(t); if (batch.Count >= MaxPerFlush) break; }
            foreach (var t in batch) dirty.Remove(t);
            return batch;
        }

        public int Known => last.Count;
        public float Cell => hooked != null ? hooked.cell : 0;

        static readonly MemoryStream raw = new MemoryStream(), packed = new MemoryStream();

        /// <summary>The change of tile <paramref name="t"/> since it was last sent (everyone ready has that state); false (nothing
        /// written) when it didn't change at the resolution sent: a wheel standing still re-marks its tiles every step.</summary>
        public bool WriteChange(NetWriter w, int worldSeq, SoilField.Tile t)
        {
            long k = Key(t.tx, t.tz);
            if (!last.TryGetValue(k, out var l)) last[k] = l = new Last { tx = t.tx, tz = t.tz };
            raw.SetLength(0);
            bool any = false;
            for (int i = 0; i < N; i++)
            {
                short q = (short)Mathf.Clamp(Mathf.RoundToInt(t.d[i] * 10000f), -32768, 32767);
                int diff = (short)(q - l.d[i]);
                any |= diff != 0;
                l.d[i] = q;
                raw.WriteByte((byte)diff); raw.WriteByte((byte)(diff >> 8));
            }
            for (int i = 0; i < N; i++)
            {
                byte q = (byte)Mathf.Clamp(Mathf.RoundToInt(t.mark[i] * 255f), 0, 255);
                any |= q != l.m[i];
                raw.WriteByte((byte)(q - l.m[i]));
                l.m[i] = q;
            }
            if (!any) { Unchanged++; return false; }
            Pack(w, worldSeq, t.tx, t.tz, false);
            return true;
        }

        /// <summary>Tiles marked changed that hadn't (not sent).</summary>
        public int Unchanged { get; private set; }

        /// <summary>Every tile as last sent, whole: for a player who joins (changes after this come as differences).</summary>
        public IEnumerable<bool> WriteAll(NetWriter w, int worldSeq)
        {
            foreach (var l in last.Values)
            {
                raw.SetLength(0);
                for (int i = 0; i < N; i++) { raw.WriteByte((byte)l.d[i]); raw.WriteByte((byte)(l.d[i] >> 8)); }
                for (int i = 0; i < N; i++) raw.WriteByte(l.m[i]);
                Pack(w, worldSeq, l.tx, l.tz, true);
                yield return true;
            }
        }

        void Pack(NetWriter w, int worldSeq, int tx, int tz, bool whole)
        {
            packed.SetLength(0);
            using (var z = new DeflateStream(packed, System.IO.Compression.CompressionLevel.Fastest, true)) z.Write(raw.GetBuffer(), 0, (int)raw.Length);
            w.Reset();
            w.U8(NetProtocol.SoilTile); w.U16(worldSeq); w.F32(Cell);
            w.I32(tx); w.I32(tz); w.U8((byte)(whole ? 1 : 0));
            w.I32((int)packed.Length);
            var buf = packed.GetBuffer();
            for (int i = 0; i < packed.Length; i++) w.U8(buf[i]);
            Sent++; BytesSent += w.Length;
        }
    }

    /// <summary>Client: the host's tiles. It keeps each tile as the host sent it (its own prints, pressed here at once, are
    /// replaced by the host's copy of them when the tile comes) and writes it into this machine's soil grid.</summary>
    public static class NetSoilClient
    {
        const int N = SoilField.TileSize * SoilField.TileSize;
        sealed class Shadow { public readonly short[] d = new short[N]; public readonly byte[] m = new byte[N]; }
        static readonly Dictionary<long, Shadow> shadows = new Dictionary<long, Shadow>();
        static readonly float[] d = new float[N], mark = new float[N];
        static readonly byte[] rawBuf = new byte[N * 3];
        static bool warnedCell;
        public static int Applied, Dropped;
        public static long Bytes;

        public static void Read(NetReader r)
        {
            float cell = r.F32();
            int tx = r.I32(), tz = r.I32();
            bool whole = r.U8() != 0;
            int len = r.I32();
            var bytes = r.Bytes(Mathf.Max(0, len));
            Bytes += len;
            int got = 0;
            using (var z = new DeflateStream(new MemoryStream(bytes), CompressionMode.Decompress))
                while (got < rawBuf.Length) { int k = z.Read(rawBuf, got, rawBuf.Length - got); if (k <= 0) break; got += k; }
            if (got != rawBuf.Length) { Dropped++; return; }
            long key = ((long)tx << 32) ^ (uint)tz;
            if (!shadows.TryGetValue(key, out var sh)) shadows[key] = sh = new Shadow();
            for (int i = 0; i < N; i++)
            {
                short v = (short)(rawBuf[2 * i] | rawBuf[2 * i + 1] << 8);
                sh.d[i] = whole ? v : (short)(sh.d[i] + v);
            }
            for (int i = 0; i < N; i++) sh.m[i] = whole ? rawBuf[2 * N + i] : (byte)(sh.m[i] + rawBuf[2 * N + i]);
            var w = SoilWorld.Instance;
            if (w == null || !w.Active) { Dropped++; return; }
            if (Mathf.Abs(w.Field.cell - cell) > 1e-6f)
            {
                if (!warnedCell) Debug.LogWarning($"[Net] the host's soil cells are {cell * 100:0.##} cm, ours {w.Field.cell * 100:0.##} cm: its ruts aren't shown");
                warnedCell = true; Dropped++;
                return;
            }
            for (int i = 0; i < N; i++) { d[i] = sh.d[i] / 10000f; mark[i] = sh.m[i] / 255f; }
            if (w.Field.NetSetTile(tx, tz, d, mark)) Applied++; else Dropped++;
        }

        public static void Reset() { warnedCell = false; Applied = Dropped = 0; Bytes = 0; shadows.Clear(); }
    }
}
