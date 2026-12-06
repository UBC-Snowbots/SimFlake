using System;
using System.Collections.Generic;
using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// Phase 4, the lobby (see <c>claude/multiplayer.md</c>): chat (Enter in a world, or the chat box of the NETWORK tab / title
    /// page), the host removing a player (KICK), notices of who joined and left in everyone's chat, the host serving its build
    /// (<see cref="NetDownloads"/>), and LAN hosts that answer on several of our networks shown once.
    /// </summary>
    public partial class NetSession
    {
        // ------------------------------------------------------------ chat

        public sealed class ChatEntry { public string Name, Text; public bool Notice; public float Time; }
        public readonly List<ChatEntry> Chat = new List<ChatEntry>();
        const int ChatKeep = 60;
        /// <summary>A line was added (tests; the overlay reads <see cref="Chat"/>).</summary>
        public static event Action<ChatEntry> ChatAdded;

        sealed partial class Peer
        {
            public float ChatBudget = 5, ChatAt;
            public bool Kicked;
        }

        void AddChat(string name, string text, bool notice, bool history = false)
        {
            // history (said before we joined) goes in the list but not over the world
            var e = new ChatEntry { Name = name, Text = text, Notice = notice, Time = history ? -1000f : Time.unscaledTime };
            Chat.Add(e);
            while (Chat.Count > ChatKeep) Chat.RemoveAt(0);
            Debug.Log(notice ? $"[Net] chat: * {text}" : $"[Net] chat: <{name}> {text}");
            ChatAdded?.Invoke(e);
        }

        static string CleanChat(string text)
        {
            if (string.IsNullOrEmpty(text)) return "";
            var sb = new System.Text.StringBuilder(text.Length);
            foreach (char c in text) if (!char.IsControl(c)) sb.Append(c);
            var t = sb.ToString().Trim();
            return t.Length > NetProtocol.ChatMax ? t.Substring(0, NetProtocol.ChatMax) : t;
        }

        /// <summary>Say something to everyone in the session.</summary>
        public void Say(string text)
        {
            text = CleanChat(text);
            if (text == "" || transport == null) return;
            if (role == Role.Host) Broadcast(0, PlayerName, text);
            else if (role == Role.Client && hostPeer >= 0)
            {
                w.Reset(); w.U8(NetProtocol.Chat); w.Str(text);
                transport.Send(hostPeer, w.Data, w.Length, NetDelivery.Reliable);
            }
        }

        /// <summary>Host: a line for everyone (clients in the lobby too), and here.</summary>
        void Broadcast(int kind, string name, string text)
        {
            AddChat(name, text, kind == 1);
            w.Reset(); w.U8(NetProtocol.ChatLine); w.U8((byte)kind); w.Str(name ?? ""); w.Str(text);
            foreach (var p in peers.Values) transport.Send(p.Id, w.Data, w.Length, NetDelivery.Reliable);
        }

        /// <summary>Host: the last lines to a player who just joined (kind + 2: said before they came).</summary>
        void SendChatHistory(int peer)
        {
            for (int i = Mathf.Max(0, Chat.Count - 20); i < Chat.Count; i++)
            {
                var e = Chat[i];
                w.Reset(); w.U8(NetProtocol.ChatLine); w.U8((byte)((e.Notice ? 1 : 0) | 2)); w.Str(e.Name ?? ""); w.Str(e.Text);
                transport.Send(peer, w.Data, w.Length, NetDelivery.Reliable);
            }
        }

        /// <summary>Host: a notice in everyone's chat (joined, left, removed, driving allowed).</summary>
        public void Notice(string text) { if (role == Role.Host && transport != null) Broadcast(1, "", text); }

        /// <summary>Host: messages of the lobby, whatever world state the peer is in. True when handled.</summary>
        bool HostLobbyReceive(Peer p, byte id)
        {
            if (id != NetProtocol.Chat) return false;
            string text = CleanChat(r.Str());
            // at most 5 lines in a burst, one more a second after that
            float now = Time.unscaledTime;
            p.ChatBudget = Mathf.Min(5, p.ChatBudget + (now - p.ChatAt)); p.ChatAt = now;
            if (text == "" || p.ChatBudget < 1) return true;
            p.ChatBudget -= 1;
            Broadcast(0, p.Name, text);
            return true;
        }

        bool ClientLobbyReceive(byte id)
        {
            if (id != NetProtocol.ChatLine) return false;
            int kind = r.U8(); string name = r.Str(), text = r.Str();
            AddChat(name, CleanChat(text), (kind & 1) != 0, (kind & 2) != 0);
            return true;
        }

        // ------------------------------------------------------------ kick

        /// <summary>Host: everyone connected, by peer id (the PLAYERS list's KICK buttons).</summary>
        public IEnumerable<(int id, string name, int rtt)> Clients
        {
            get { foreach (var p in peers.Values) yield return (p.Id, p.Name, transport != null ? transport.RoundTripMs(p.Id) : -1); }
        }

        public const string KickReason = "the host removed you from the session";

        /// <summary>Host: remove a player (they go back to their title page with a message; they may join again).</summary>
        public void Kick(int peer)
        {
            if (role != Role.Host || !peers.TryGetValue(peer, out var p) || p.Kicked) return;
            p.Kicked = true;
            Debug.Log($"[Net] removing {p.Name}");
            Notice($"{p.Name} was removed by the host");
            transport.Disconnect(peer, KickReason);
        }

        // ------------------------------------------------------------ downloads

        /// <summary>Serve this build to newcomers while hosting (Esc > NETWORK, <c>--net-no-downloads</c>).</summary>
        public static bool ServeDownloads = Array.IndexOf(Environment.GetCommandLineArgs(), "--net-no-downloads") < 0;
        NetDownloads downloads;
        public NetDownloads Downloads => downloads;
        /// <summary>Client: the host's download page after it refused us for another version (title / NETWORK show a button).</summary>
        public static string LastDownloadUrl;

        void StartDownloads()
        {
            StopDownloads();
            if (!ServeDownloads || role != Role.Host) return;
            var d = new NetDownloads(PlayerName);
            if (d.Start(Port)) downloads = d; else d.Dispose();
        }

        void StopDownloads() { downloads?.Dispose(); downloads = null; }

        /// <summary>Turn serving on / off while hosting.</summary>
        public void SetServeDownloads(bool on)
        {
            ServeDownloads = on;
            if (role != Role.Host) return;
            if (on && downloads == null) StartDownloads();
            else if (!on) StopDownloads();
        }

        /// <summary>The host's refusal for another version, with where to get the host's version.</summary>
        string VersionRefusal(int protocol) =>
            $"the host runs network protocol v{NetProtocol.Version}, you v{protocol}: use the same SimFlake version" +
            (downloads != null ? $"\ndownload:{downloads.Port}" : "");

        /// <summary>Client: a refusal may end with "download:port" (the host serves its build there): keep the link, show the text.</summary>
        string ClientRefusal(string reason)
        {
            LastDownloadUrl = null;
            int i = reason.IndexOf("\ndownload:", StringComparison.Ordinal);
            if (i < 0) return reason;
            if (int.TryParse(reason.Substring(i + 10), out int port))
            {
                SplitAddress(HostAddress, out string host, out _);
                if (host.Contains(":")) host = "[" + host + "]";
                LastDownloadUrl = $"http://{host}:{port}/";
            }
            return reason.Substring(0, i) + (LastDownloadUrl != null ? $" (the host's version: {LastDownloadUrl})" : "");
        }

        // ------------------------------------------------------------ LAN list: one row per host

        /// <summary>A random id per hosting session, in the discovery answer: a host that answers on the LAN, ZeroTier and IPv6
        /// shows up once, joined by the best address.</summary>
        uint sessionId;

        /// <summary>How good an address of a found host is to join by (lower is better): this machine, the LAN, ZeroTier, other
        /// IPv4, IPv6.</summary>
        static int AddressRank(IPAddress a, out string kind)
        {
            if (IPAddress.IsLoopback(a)) { kind = "this computer"; return 0; }
            if (a.AddressFamily == AddressFamily.InterNetworkV6) { kind = "IPv6"; return 4; }
            foreach (var (net, mask, zt) in LocalNets())
            {
                if (!SameNet(a, net, mask)) continue;
                kind = zt ? "ZeroTier" : "LAN";
                return zt ? 2 : 1;
            }
            kind = "IPv4"; return 3;
        }

        static List<(IPAddress net, IPAddress mask, bool zt)> localNets;
        static float localNetsAt = -100;
        static List<(IPAddress, IPAddress, bool)> LocalNets()
        {
            if (localNets != null && Time.unscaledTime - localNetsAt < 10f) return localNets;
            localNets = new List<(IPAddress, IPAddress, bool)>(); localNetsAt = Time.unscaledTime;
            try
            {
                foreach (var nic in NetworkInterface.GetAllNetworkInterfaces())
                {
                    if (nic.OperationalStatus == OperationalStatus.Down) continue;
                    // ZeroTier: interfaces zt* on Linux / macOS (feth* on newer macOS), "ZeroTier One [...]" on Windows
                    bool zt = (nic.Name ?? "").StartsWith("zt") || (nic.Name ?? "").StartsWith("feth") || (nic.Description ?? "").Contains("ZeroTier");
                    foreach (var ua in nic.GetIPProperties().UnicastAddresses)
                        if (ua.Address.AddressFamily == AddressFamily.InterNetwork && ua.IPv4Mask != null && ua.IPv4Mask.GetAddressBytes()[0] != 0)
                            localNets.Add((ua.Address, ua.IPv4Mask, zt));
                }
            }
            catch (Exception) { }
            return localNets;
        }

        static bool SameNet(IPAddress a, IPAddress b, IPAddress mask)
        {
            byte[] x = a.GetAddressBytes(), y = b.GetAddressBytes(), m = mask.GetAddressBytes();
            if (x.Length != 4 || y.Length != 4) return false;
            for (int i = 0; i < 4; i++) if ((x[i] & m[i]) != (y[i] & m[i])) return false;
            return true;
        }

        /// <summary>Merge an answer into <see cref="Discovered"/>: one row per host session (old hosts: per address).</summary>
        void AddFound(Found f, IPAddress from)
        {
            if (from.IsIPv4MappedToIPv6) from = from.MapToIPv4();
            int rank = AddressRank(from, out string kind);
            string addr = from.AddressFamily == AddressFamily.InterNetworkV6 ? $"[{from}]" : from.ToString();
            int i = f.Session != 0 ? Discovered.FindIndex(x => x.Session == f.Session) : Discovered.FindIndex(x => x.Session == 0 && x.Address == addr && x.Port == f.Port);
            if (i >= 0) f.Via = Discovered[i].Via;
            f.Via.RemoveAll(v => v.addr == addr || Time.unscaledTime - v.seen > 6f);
            f.Via.Add((addr, kind, rank, Time.unscaledTime));
            var best = f.Via[0];
            foreach (var v in f.Via) if (v.rank < best.rank) best = v;
            f.Address = best.addr; f.Kind = best.kind;
            if (i >= 0) Discovered[i] = f; else Discovered.Add(f);
        }
    }
}
