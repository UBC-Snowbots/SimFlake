using System.Collections.Generic;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// Link diagnostics: why a player lost the connection. Per connected peer: round trip, packet loss each way, and silences
    /// (nothing at all from the peer: no data, acks or pings). The transport drops a peer after 8 s of silence, so a link that
    /// keeps going silent for seconds, or loses a large share of its packets, is a network problem (a relayed ZeroTier path,
    /// Wi-Fi power saving, a firewall), not the game.
    ///
    /// Loss: every second each side sends <see cref="NetProtocol.LinkReport"/> with the number of unreliable messages it sent
    /// before it; the receiver compares that with how many it got (over the last <see cref="LossWindow"/> s) and sends its
    /// result back in its own report, so both sides know both directions. A silence is measured on the transport's own
    /// threads (they answer pings even when the game's main thread stalls), so it is the network's, not a slow frame's.
    /// Written to the log ("[Net] link ..." every <see cref="LinkLogEvery"/> s, at each silence over
    /// <see cref="SilenceWarn"/> s and when a link ends) and shown in Esc > NETWORK.
    /// </summary>
    public partial class NetSession
    {
        public sealed class NetLink
        {
            public int Peer;
            /// <summary>Percent of the peer's unreliable messages that didn't reach us / of ours that didn't reach it, over the last
            /// few seconds; -1 = not known yet (too few messages, or an older build on the other end).</summary>
            public float LossIn = -1, LossOut = -1;
            public int Rtt = -1;
            /// <summary>Seconds since anything came from the peer (sampled each frame).</summary>
            public float SilenceNow;
            /// <summary>Longest silence (s) since the last log line / since connecting; worst loss either way (percent).</summary>
            public float GapMax, GapWorst, LossWorst;
            public float Since;
            internal long LastSent = -1, LastGot, ResentLogged;
            internal bool Silent;
            internal float SilentPeak;
            internal readonly Queue<(float t, long sent, long got)> Window = new Queue<(float, long, long)>();
        }

        const float LinkReportEvery = 1f, LinkLogEvery = 15f, LossWindow = 5f, SilenceWarn = 1.5f;     // pings and reports each come about once a second
        /// <summary>Fewer messages than this in the window: the loss isn't shown (one lost report would read as 20 %).</summary>
        const int LossMinMessages = 20;
        readonly Dictionary<int, NetLink> links = new Dictionary<int, NetLink>();
        float nextLinkReport, nextLinkLog;

        /// <summary>Client: the link to the host, or null.</summary>
        public NetLink HostLink => role == Role.Client && hostPeer >= 0 ? LinkOf(hostPeer) : null;
        /// <summary>Host: the link to a client (by peer id, as in <see cref="Clients"/>), or null.</summary>
        public NetLink LinkOf(int peer) => links.TryGetValue(peer, out var l) ? l : null;

        string LinkName(int peer)
        {
            if (role == Role.Host) return peers.TryGetValue(peer, out var p) ? p.Name : $"peer {peer}";
            return string.IsNullOrEmpty(HostName) ? HostAddress : HostName;
        }

        static string Pct(float v) => v < 0 ? "?" : $"{v:0.#} %";

        /// <summary>One line for the NETWORK tab (rich text): round trip, loss from / to the peer, or how long it has been silent.</summary>
        public static string LinkText(NetLink l, string them = "")
        {
            if (l == null) return "";
            if (l.SilenceNow >= SilenceWarn) return $"<color=#ff5a4a>NOTHING FOR {l.SilenceNow:0.0} s</color>";
            float worst = Mathf.Max(l.LossIn, l.LossOut);
            string col = worst >= 5f || l.GapMax >= SilenceWarn ? "#ffa040" : "#7a9499";
            return $"<color={col}>{l.Rtt} ms   loss {Pct(l.LossIn)} in / {Pct(l.LossOut)} out" +
                   (l.GapWorst >= SilenceWarn ? $"   silent up to {l.GapWorst:0.0} s" : "") + "</color>";
        }

        void LinkOpen(int peer) => links[peer] = new NetLink { Peer = peer, Since = Time.unscaledTime };

        /// <summary>Log the link's last state and forget it; returns it (null if there was none).</summary>
        NetLink LinkClose(int peer, string reason)
        {
            if (!links.TryGetValue(peer, out var l)) return null;
            links.Remove(peer);
            string name = LinkName(peer);
            string sum = $"rtt {l.Rtt} ms, loss {Pct(l.LossIn)} from {name} / {Pct(l.LossOut)} to {name} (worst {l.LossWorst:0.#} %), " +
                         $"longest silence {l.GapWorst:0.0} s, last packet {l.SilenceNow:0.0} s ago, connected {(Time.unscaledTime - l.Since) / 60f:0.0} min";
            Debug.Log($"[Net] link {name} ended ({reason}): {sum}");
            return l;
        }

        void LinkCloseAll(string reason)
        {
            foreach (var id in new List<int>(links.Keys)) LinkClose(id, reason);
        }

        /// <summary>Every frame: sample each link, warn about silences, send reports, log now and then.</summary>
        void LinkUpdate()
        {
            float now = Time.unscaledTime;
            bool report = now >= nextLinkReport, log = now >= nextLinkLog;
            if (report) nextLinkReport = now + LinkReportEvery;
            if (log) nextLinkLog = now + LinkLogEvery;
            foreach (var l in links.Values)
            {
                if (!transport.Link(l.Peer, out var info)) continue;
                l.Rtt = info.RttMs;
                l.SilenceNow = info.SilenceMs / 1000f;
                l.GapMax = Mathf.Max(l.GapMax, l.SilenceNow);
                l.GapWorst = Mathf.Max(l.GapWorst, l.SilenceNow);
                if (l.SilenceNow >= SilenceWarn)
                {
                    l.SilentPeak = Mathf.Max(l.SilentPeak, l.SilenceNow);
                    if (!l.Silent)
                    {
                        l.Silent = true;
                        Debug.LogWarning($"[Net] link {LinkName(l.Peer)}: nothing received for {l.SilenceNow:0.0} s " +
                                         $"(rtt {l.Rtt} ms, loss {Pct(l.LossIn)} in / {Pct(l.LossOut)} out before it)");
                        if (role == Role.Client) SimMenu.NetToast("NOTHING FROM THE HOST: CONNECTION STALLED");
                    }
                }
                else if (l.Silent && l.SilenceNow < 0.5f)
                {
                    l.Silent = false;
                    Debug.LogWarning($"[Net] link {LinkName(l.Peer)}: back after {l.SilentPeak:0.0} s of silence");
                    if (role == Role.Client) SimMenu.NetToast($"HOST BACK AFTER {l.SilentPeak:0.0} S");
                    l.SilentPeak = 0;
                }
                if (report)
                {
                    w.Reset(); w.U8(NetProtocol.LinkReport); w.U32((uint)info.UnreliableSent);
                    w.U8(l.LossIn < 0 ? (byte)255 : (byte)Mathf.Clamp(Mathf.RoundToInt(l.LossIn * 2f), 0, 200));
                    transport.Send(l.Peer, w.Data, w.Length, NetDelivery.Unreliable);
                }
                if (log)
                {
                    Debug.Log($"[Net] link {LinkName(l.Peer)}: rtt {l.Rtt} ms, loss {Pct(l.LossIn)} in / {Pct(l.LossOut)} out, " +
                              $"longest silence {l.GapMax:0.00} s, reliable resends {info.Resent - l.ResentLogged}");
                    l.GapMax = 0; l.ResentLogged = info.Resent;
                }
            }
        }

        /// <summary>A <see cref="NetProtocol.LinkReport"/> from <paramref name="peer"/> (the reader is past the id).</summary>
        void LinkReceive(int peer)
        {
            if (!links.TryGetValue(peer, out var l) || !transport.Link(peer, out var info)) return;
            long sent = r.U32(); int theirs = r.U8();
            long got = info.UnreliableReceived - 1;                 // not counting this report
            float now = Time.unscaledTime;
            l.LossOut = theirs > 200 ? -1 : theirs / 2f;
            if (l.LastSent >= 0 && sent >= l.LastSent) l.Window.Enqueue((now, sent - l.LastSent, got - l.LastGot));
            l.LastSent = sent; l.LastGot = got;
            while (l.Window.Count > 0 && now - l.Window.Peek().t > LossWindow) l.Window.Dequeue();
            long s = 0, g = 0;
            foreach (var e in l.Window) { s += e.sent; g += e.got; }
            if (s >= LossMinMessages) l.LossIn = Mathf.Clamp(100f * (1f - (float)g / s), 0f, 100f);
            l.LossWorst = Mathf.Max(l.LossWorst, Mathf.Max(l.LossIn, l.LossOut));
        }
    }
}
