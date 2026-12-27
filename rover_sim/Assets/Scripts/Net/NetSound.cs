using System.Collections.Generic;
using SimFlake.Audio;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// The host's sounds for the clients. Every sound here is a <see cref="Synth"/> whose voices are only numbers (kind, settings,
    /// targets, events: see <see cref="Voice"/>), so a client doesn't need the physics: it builds the same voices
    /// (<see cref="NetProtocol.SoundSpawn"/>) and gets their targets (<see cref="NetProtocol.SoundSnap"/>, half floats, ~15 Hz while
    /// they change) and every event (hit, shower, puff) since the last snapshot. Powers travel as square roots: a half float has
    /// too little range for nanowatts. Sources made on every machine from its own events (<see cref="SoundSource.Local"/>: footsteps,
    /// one-shots) are not here.
    /// </summary>
    public sealed class NetSoundHost
    {
        public const float Hz = 15f;

        public sealed class E
        {
            public int Id; public SoundSource Em; public float LastSent = -10;
            public float[] Last = new float[0];
            public int Voices;   // tones + bands + rings when the spawn went out (a voice added since: spawn again)
        }

        readonly Dictionary<SoundSource, E> byEm = new Dictionary<SoundSource, E>();
        readonly List<E> list = new List<E>();
        int nextId = 1;
        public IReadOnlyList<E> Entries => list;

        public void Clear() { byEm.Clear(); list.Clear(); }

        /// <summary>Sound sources to share: every one but footsteps and the astronauts' own (puppets included).</summary>
        static bool Shared(SoundSource em) =>
            em != null && !em.Local && !(em is NetSoundEmitter) && em.isActiveAndEnabled
            && em.GetComponentInParent<Actor>() == null && em.GetComponentInParent<NetPuppetTag>() == null && em.Synth != null;

        public void Refresh(List<E> added, List<int> gone)
        {
            foreach (var em in SoundSource.All)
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
                if (e.Em != null) byEm.Remove(e.Em); else { var k = new List<SoundSource>(); foreach (var kv in byEm) if (kv.Value == e) k.Add(kv.Key); foreach (var x in k) byEm.Remove(x); }
            }
        }

        static int VoiceCount(Synth s) { lock (s) return s.voices.Count; }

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
                w.U8((byte)s.voices.Count);
                foreach (var v in s.voices)
                {
                    w.U8((byte)v.kind); w.U8((byte)v.part); w.F32(v.glide); w.U8((byte)(v.into + 1)); w.F32(v.wet); w.U16(v.cfg.Length);
                    foreach (var x in v.cfg) w.F32(x);
                }
                e.Voices = s.voices.Count;
            }
            e.Last = new float[0];
        }

        static readonly List<float> vals = new List<float>();
        static readonly List<Ev> evs = new List<Ev>();
        const float RootScale = 100f;
        internal static float Pack(float w) => Mathf.Sqrt(Mathf.Max(w, 0)) * RootScale;
        internal static float Unpack(float r) => r * r / (RootScale * RootScale);

        /// <summary>The voices' targets now and the hits since last time; false when nothing changed (> 1 %) and it was sent
        /// within the last second.</summary>
        public static bool WriteSnap(NetWriter w, int worldSeq, double t, E e, float now)
        {
            var s = e.Em.Synth;
            vals.Clear();
            bool anyHits = false; int voices;
            lock (s)
            {
                voices = s.voices.Count;
                foreach (var v in s.voices)
                {
                    for (int i = 0; i < v.p.Length; i++) vals.Add(i == v.WattsAt ? Pack(v.p[i]) : v.p[i]);
                    if (!v.netEvents.IsEmpty) anyHits = true;
                }
            }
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
            w.U8((byte)voices);
            for (int i = 0; i < voices; i++)
            {
                var q = s.voices[i].netEvents; evs.Clear();
                while (evs.Count < 32 && q.TryDequeue(out var h)) evs.Add(h);
                w.U8((byte)evs.Count);
                foreach (var h in evs) { Half(w, h.delay); Half(w, Pack(h.a)); Half(w, h.b); Half(w, h.c); Half(w, h.d); Half(w, h.e); }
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
            public readonly Queue<(double t, float[] v, List<Ev>[] hits)> Pending = new Queue<(double, float[], List<Ev>[])>();
        }

        readonly Dictionary<int, Def> defs = new Dictionary<int, Def>();
        public int Count => defs.Count;
        public int Playing { get { int n = 0; foreach (var d in defs.Values) if (d.Em != null) n++; return n; } }
        public int Audible { get { int n = 0; foreach (var d in defs.Values) if (d.Em != null && d.Em.isActiveAndEnabled && d.Em.Synth.Loudness(out _) > 1e-6f) n++; return n; } }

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
            var em = SoundSource.Create<NetSoundEmitter>(parent, parent != null ? parent.TransformPoint(d.Local) : d.Local, "Sound (from the host)");
            var s = em.Synth;
            var r = new NetReader(d.Voices, d.Voices.Length);
            int nv = r.U8();
            for (int i = 0; i < nv; i++)
            {
                var kind = (Voice.Kind)r.U8(); int part = r.U8(); float glide = r.F32(); int into = r.U8() - 1; float wet = r.F32();
                var cfg = new float[r.U16()]; for (int k = 0; k < cfg.Length; k++) cfg[k] = r.F32();
                var v = s.Add(kind, part, cfg); v.glide = Mathf.Max(glide, 0.03f); v.into = into; v.wet = wet;     // targets come at 15 Hz: glide longer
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
            var hits = new List<Ev>[nr];
            for (int i = 0; i < nr; i++)
            {
                int k = r.U8();
                if (k == 0) continue;
                hits[i] = new List<Ev>(k);
                float H() => Mathf.HalfToFloat((ushort)r.U16());
                for (int j = 0; j < k; j++) { var e = new Ev { delay = H() }; e.a = NetSoundHost.Unpack(H()); e.b = H(); e.c = H(); e.d = H(); e.e = H(); hits[i].Add(e); }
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
                    var voices = d.Em.Synth.voices;
                    for (int i = 0; i < hits.Length && i < voices.Count; i++)
                        if (hits[i] != null) foreach (var h in hits[i]) voices[i].PostRaw(h);
                }
                if (latest == null || d.Em == null) continue;
                var s = d.Em.Synth;
                int k = 0;
                lock (s)
                {
                    foreach (var x in s.voices)
                    {
                        if (k + x.p.Length > latest.Length) break;
                        for (int i = 0; i < x.p.Length; i++, k++) x.p[i] = i == x.WattsAt ? NetSoundHost.Unpack(latest[k]) : latest[k];
                    }
                }
            }
        }
    }
}
