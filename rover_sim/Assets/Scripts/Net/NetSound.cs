using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// The host's sounds for the clients. Every sound here is a <see cref="ProcSynth"/> whose voices (tones, noise bands,
    /// resonant rings) the physics sets each step (see claude/sound-model.md), so a client doesn't need the physics: it builds
    /// a synth with the same voices (<see cref="NetProtocol.SoundSpawn"/>: where it is, each voice's fixed settings) and gets
    /// the voices' targets (<see cref="NetProtocol.SoundSnap"/>, half floats, ~15 Hz while they change) and every impulse
    /// ("hit") since the last snapshot. Footsteps are not here: prints travel as events and each machine makes their sound.
    /// </summary>
    public sealed class NetSoundHost
    {
        public const float Hz = 15f;

        public sealed class E
        {
            public int Id; public SoundEmitter Em; public float LastSent = -10;
            public float[] Last = new float[0];
            public int Voices;   // tones + bands + rings when the spawn went out (a voice added since: spawn again)
        }

        readonly Dictionary<SoundEmitter, E> byEm = new Dictionary<SoundEmitter, E>();
        readonly List<E> list = new List<E>();
        int nextId = 1;
        public IReadOnlyList<E> Entries => list;

        public void Clear() { byEm.Clear(); list.Clear(); }

        /// <summary>Sound sources to share: every one but footsteps and the astronauts' own (puppets included).</summary>
        static bool Shared(SoundEmitter em) =>
            em != null && !(em is FootstepSound) && !(em is NetSoundEmitter) && em.isActiveAndEnabled
            && em.GetComponentInParent<Actor>() == null && em.GetComponentInParent<NetPuppetTag>() == null && em.Synth != null;

        public void Refresh(List<E> added, List<int> gone)
        {
            foreach (var em in SoundEmitter.All)
            {
                if (!Shared(em)) continue;
                if (!byEm.TryGetValue(em, out var e)) { e = new E { Id = nextId++ & 0xFFFF, Em = em }; byEm[em] = e; list.Add(e); added.Add(e); }
                else if (VoiceCount(em.Synth) != e.Voices) added.Add(e);
            }
            for (int i = list.Count - 1; i >= 0; i--)
            {
                var e = list[i];
                if (e.Em != null && e.Em.isActiveAndEnabled) continue;
                gone.Add(e.Id); list.RemoveAt(i);
                if (e.Em != null) byEm.Remove(e.Em); else { var k = new List<SoundEmitter>(); foreach (var kv in byEm) if (kv.Value == e) k.Add(kv.Key); foreach (var x in k) byEm.Remove(x); }
            }
        }

        static int VoiceCount(ProcSynth s) { lock (s) return s.tones.Count + s.bands.Count + s.rings.Count; }

        static void Half(NetWriter w, float v) => w.U16(Mathf.FloatToHalf(float.IsNaN(v) || float.IsInfinity(v) ? 0 : v));

        /// <summary>Where the source hangs (under the rover: its path there; else its scene path) and its voices.</summary>
        public static void WriteSpawn(NetWriter w, int worldSeq, E e, Transform rover)
        {
            var em = e.Em; var s = em.Synth; var parent = em.transform.parent;
            w.Reset();
            w.U8(NetProtocol.SoundSpawn); w.U16(worldSeq); w.U16(e.Id);
            bool onRover = rover != null && parent != null && parent.IsChildOf(rover);
            w.U8(onRover ? (byte)0 : (byte)1);
            w.Str(parent == null ? "" : onRover ? NetRover.PathOf(parent, rover) : NetPaths.Of(parent));
            w.Vec3(parent != null ? parent.InverseTransformPoint(em.transform.position) : em.transform.position);
            lock (s)
            {
                w.U8((byte)s.tones.Count);
                foreach (var t in s.tones) { w.U8((byte)t.part); w.F32(t.jitter); w.F32(t.flutter); }
                w.U8((byte)s.bands.Count);
                foreach (var b in s.bands) { w.U8((byte)b.part); w.F32(b.freq); w.F32(b.q); }
                w.U8((byte)s.rings.Count);
                foreach (var r in s.rings)
                {
                    w.U8((byte)r.part); w.F32(r.pulseJitter); w.U8((byte)r.freq.Length);
                    for (int i = 0; i < r.freq.Length; i++) { w.F32(r.freq[i]); w.F32(r.decay[i]); w.F32(r.gain[i]); }
                }
                e.Voices = s.tones.Count + s.bands.Count + s.rings.Count;
            }
            e.Last = new float[0];
        }

        static readonly List<float> vals = new List<float>();
        static readonly List<Vector2> hits = new List<Vector2>();

        /// <summary>The voices' targets now and the hits since last time; false when nothing changed (> 1 %) and it was sent
        /// within the last second.</summary>
        public static bool WriteSnap(NetWriter w, int worldSeq, double t, E e, float now)
        {
            var s = e.Em.Synth;
            vals.Clear(); hits.Clear();
            lock (s)
            {
                foreach (var x in s.tones) { vals.Add(x.freq); vals.Add(x.amp); }
                foreach (var x in s.bands) { vals.Add(x.freq); vals.Add(x.q); vals.Add(x.rms); vals.Add(x.modDepth); vals.Add(x.modRate); vals.Add(x.lowpass); }
                foreach (var x in s.rings) { vals.Add(x.rate); vals.Add(x.grainAmp); vals.Add(x.pulseHz); vals.Add(x.pulseAmp); }
            }
            int ringCount = s.rings.Count;
            bool anyHits = false;
            for (int i = 0; i < ringCount; i++) if (!s.rings[i].NetHits.IsEmpty) { anyHits = true; break; }
            bool changed = vals.Count != e.Last.Length;
            for (int i = 0; !changed && i < vals.Count; i++)
            {
                float a = vals[i], b = e.Last[i];
                if (Mathf.Abs(a - b) > 0.01f * Mathf.Max(Mathf.Abs(a), Mathf.Abs(b)) + 1e-7f) changed = true;
            }
            if (!changed && !anyHits && now - e.LastSent < 1f) return false;
            e.LastSent = now;
            if (e.Last.Length != vals.Count) e.Last = new float[vals.Count];
            vals.CopyTo(e.Last);
            w.Reset();
            w.U8(NetProtocol.SoundSnap); w.U16(worldSeq); w.U16(e.Id); w.F64(t);
            w.U16(vals.Count);
            foreach (var v in vals) Half(w, v);
            w.U8((byte)ringCount);
            for (int i = 0; i < ringCount; i++)
            {
                var q = s.rings[i].NetHits;
                int n = 0; hits.Clear();
                while (n < 32 && q.TryDequeue(out var h)) { hits.Add(h); n++; }
                w.U8((byte)n);
                foreach (var h in hits) { Half(w, h.x); Half(w, h.y); }
            }
            return true;
        }
    }

    /// <summary>Client: the copies of the host's sound sources, fed at the render time (in step with what is shown).</summary>
    public sealed class NetSoundClient
    {
        sealed class Def
        {
            public int Id; public bool OnRover; public string Path; public Vector3 Local;
            public byte[] Voices;                    // the spawn's voice section, kept to build it again (rover swapped here)
            public NetSoundEmitter Em;
            public readonly Queue<(double t, float[] v, List<Vector2>[] hits)> Pending = new Queue<(double, float[], List<Vector2>[])>();
        }

        readonly Dictionary<int, Def> defs = new Dictionary<int, Def>();
        public int Count => defs.Count;
        public int Playing { get { int n = 0; foreach (var d in defs.Values) if (d.Em != null) n++; return n; } }
        public int Audible { get { int n = 0; foreach (var d in defs.Values) if (d.Em != null && d.Em.Synth.Audible()) n++; return n; } }

        public void Clear()
        {
            foreach (var d in defs.Values) if (d.Em != null) Object.Destroy(d.Em.gameObject);
            defs.Clear();
        }

        public void Spawn(NetReader r, Transform rover)
        {
            int id = r.U16();
            var d = defs.TryGetValue(id, out var old) ? old : new Def { Id = id };
            if (d.Em != null) { Object.Destroy(d.Em.gameObject); d.Em = null; }
            d.OnRover = r.U8() == 0; d.Path = r.Str(); d.Local = r.Vec3();
            d.Voices = r.Rest();
            defs[id] = d;
            Build(d, rover);
        }

        public void Despawn(int id)
        {
            if (!defs.TryGetValue(id, out var d)) return;
            if (d.Em != null) Object.Destroy(d.Em.gameObject);
            defs.Remove(id);
        }

        void Build(Def d, Transform rover)
        {
            Transform parent = d.OnRover ? (rover != null ? NetRover.Find(rover, d.Path) : null) : NetPaths.Find(d.Path);
            if (d.OnRover && rover == null) return;
            if (parent == null && d.Path != "") return;              // not here (yet): tried again when the rover is resolved
            var em = SoundEmitter.Create<NetSoundEmitter>(parent, parent != null ? parent.TransformPoint(d.Local) : d.Local, "Sound (from the host)");
            var s = em.Synth;
            var r = new NetReader(d.Voices, d.Voices.Length);
            int nt = r.U8();
            for (int i = 0; i < nt; i++) { var t = s.AddTone(r.U8()); t.jitter = r.F32(); t.flutter = r.F32(); }
            int nb = r.U8();
            for (int i = 0; i < nb; i++) { int part = r.U8(); float f = r.F32(), q = r.F32(); s.AddBand(part, f, q); }
            int nr = r.U8();
            for (int i = 0; i < nr; i++)
            {
                int part = r.U8(); float pj = r.F32(); int m = r.U8();
                var modes = new float[m * 3];
                for (int k = 0; k < modes.Length; k++) modes[k] = r.F32();
                s.AddRing(part, modes).pulseJitter = pj;
            }
            d.Em = em;
        }

        /// <summary>Build the sources that hang from the rover again (it was swapped or resolved anew here).</summary>
        public void Rebuild(Transform rover)
        {
            foreach (var d in defs.Values) if (d.Em == null) Build(d, rover);
        }

        public void Snap(NetReader r, double t)
        {
            int id = r.U16();
            double ht = r.F64();
            int n = r.U16();
            var v = new float[n];
            for (int i = 0; i < n; i++) v[i] = Mathf.HalfToFloat((ushort)r.U16());
            int nr = r.U8();
            var hits = new List<Vector2>[nr];
            for (int i = 0; i < nr; i++)
            {
                int k = r.U8();
                if (k == 0) continue;
                hits[i] = new List<Vector2>(k);
                for (int j = 0; j < k; j++) hits[i].Add(new Vector2(Mathf.HalfToFloat((ushort)r.U16()), Mathf.HalfToFloat((ushort)r.U16())));
            }
            if (!defs.TryGetValue(id, out var d)) return;
            d.Pending.Enqueue((ht, v, hits));
            while (d.Pending.Count > 30) d.Pending.Dequeue();
        }

        public void Apply(double rt)
        {
            foreach (var d in defs.Values)
            {
                float[] latest = null;
                while (d.Pending.Count > 0 && d.Pending.Peek().t <= rt)
                {
                    var (_, v, hits) = d.Pending.Dequeue();
                    latest = v;
                    if (d.Em == null) continue;
                    var rings = d.Em.Synth.rings;
                    for (int i = 0; i < hits.Length && i < rings.Count; i++)
                        if (hits[i] != null) foreach (var h in hits[i]) rings[i].Hit(h.x, h.y);
                }
                if (latest == null || d.Em == null) continue;
                var s = d.Em.Synth;
                int k = 0;
                lock (s)
                {
                    foreach (var x in s.tones) { if (k + 2 > latest.Length) break; x.freq = latest[k++]; x.amp = latest[k++]; }
                    foreach (var x in s.bands) { if (k + 6 > latest.Length) break; x.freq = latest[k++]; x.q = latest[k++]; x.rms = latest[k++]; x.modDepth = latest[k++]; x.modRate = latest[k++]; x.lowpass = latest[k++]; }
                    foreach (var x in s.rings) { if (k + 4 > latest.Length) break; x.rate = latest[k++]; x.grainAmp = latest[k++]; x.pulseHz = latest[k++]; x.pulseAmp = latest[k++]; }
                }
            }
        }
    }
}
