using System;
using System.Collections.Generic;
using System.Net;
using System.Net.NetworkInformation;
using System.Net.Sockets;
using System.Text;
using System.Diagnostics;
using LiteNetLib;
using LiteNetLib.Layers;
using LiteNetLib.Utils;

namespace SimFlake.Net
{
    /// <summary>
    /// <see cref="INetTransport"/> on LiteNetLib (vendored in <c>ThirdParty/LiteNetLib</c>): reliable-ordered and unreliable
    /// UDP, one channel. The only file that knows about LiteNetLib: to change libraries, write another implementation.
    /// LAN discovery: a client broadcasts <see cref="Query"/> to 255.255.255.255 and to every local network's own broadcast
    /// address (so ZeroTier networks are asked too), hosts answer with <see cref="DiscoveryAnswer"/>.
    /// </summary>
    public sealed class LiteNetTransport : INetTransport, ILiteNetEventListener
    {
        static readonly byte[] Query = Encoding.ASCII.GetBytes("SFQ1");
        static readonly byte[] AnswerTag = Encoding.ASCII.GetBytes("SFA1");

        readonly LiteNetManager manager;
        readonly Dictionary<int, LiteNetPeer> peers = new Dictionary<int, LiteNetPeer>();
        readonly Dictionary<int, byte[]> helloByPeer = new Dictionary<int, byte[]>();
        /// <summary>Per peer: unreliable messages sent [0] and received [1] (the link diagnostics' loss counts).</summary>
        readonly Dictionary<int, long[]> unreliableCount = new Dictionary<int, long[]>();
        bool host;

        /// <summary>Tests only (<c>--net-sim-loss pct</c>, <c>--net-sim-outage start:seconds</c>): drop that share of every packet
        /// that comes in, and everything during the outage (seconds after this transport was made). Set before constructing.</summary>
        public static float SimLossPercent;
        public static float SimOutageStart = -1, SimOutageSeconds;

        public LiteNetTransport()
        {
            PacketLayerBase layer = SimLossPercent > 0 || SimOutageSeconds > 0 ? new DropLayer(SimLossPercent, SimOutageStart, SimOutageSeconds) : null;
            manager = new LiteNetManager(this, layer)
            {
                UnconnectedMessagesEnabled = true,
                AutoRecycle = true,
                DisconnectTimeout = 8000,     // a host loading a world can stall for a few seconds
                UpdateTime = 10,
                EnableStatistics = true,
            };
        }

        public Func<IPEndPoint, byte[], string> ConnectRequest { get; set; }
        public Func<byte[]> DiscoveryAnswer { get; set; }
        public event Action<int, byte[]> Connected;
        public event Action<int, string> Disconnected;
        public event Action<int, byte[], int> Received;
        public event Action<IPEndPoint, byte[]> Discovered;

        public long BytesSent { get; private set; }
        public long BytesReceived { get; private set; }
        public NetTraffic Traffic { get; } = new NetTraffic();
        public long WireBytesSent => manager.Statistics.BytesSent;
        public long WireBytesReceived => manager.Statistics.BytesReceived;
        public long WirePacketsSent => manager.Statistics.PacketsSent;
        public long WirePacketsReceived => manager.Statistics.PacketsReceived;

        public int MaxUnreliable
        {
            get
            {
                int max = int.MaxValue;
                foreach (var p in peers.Values) max = Math.Min(max, p.GetMaxSinglePacketSize(DeliveryMethod.Unreliable));
                return max == int.MaxValue ? 1100 : max;
            }
        }

        public bool StartHost(int port)
        {
            host = true;
            manager.BroadcastReceiveEnabled = true;
            return manager.Start(port);
        }

        public bool StartClient(string address, int port, byte[] hello)
        {
            host = false;
            if (!manager.IsRunning && !manager.Start()) return false;
            var w = new NetDataWriter();
            w.Put(hello);
            return manager.Connect(address, port, w) != null;
        }

        public void Stop()
        {
            if (manager.IsRunning) manager.Stop(true);
            peers.Clear();
            helloByPeer.Clear();
            unreliableCount.Clear();
        }

        public void Dispose() => Stop();

        public void Poll() { if (manager.IsRunning) manager.PollEvents(); }

        public void Send(int peer, byte[] data, int length, NetDelivery delivery)
        {
            if (!peers.TryGetValue(peer, out var p)) return;
            p.Send(data, 0, length, delivery == NetDelivery.Reliable ? DeliveryMethod.ReliableOrdered : DeliveryMethod.Unreliable);
            if (delivery == NetDelivery.Unreliable && unreliableCount.TryGetValue(peer, out var c)) c[0]++;
            BytesSent += length;
            if (length > 0) Traffic.Sent(data[0], length);
        }

        public void Disconnect(int peer, string reason)
        {
            if (!peers.TryGetValue(peer, out var p)) return;
            if (string.IsNullOrEmpty(reason)) p.Disconnect();
            else p.Disconnect(Encoding.UTF8.GetBytes(reason));
        }

        public int RoundTripMs(int peer) => peers.TryGetValue(peer, out var p) ? p.RoundTripTime : -1;

        public bool Link(int peer, out NetLinkInfo info)
        {
            info = default;
            if (!peers.TryGetValue(peer, out var p)) return false;
            unreliableCount.TryGetValue(peer, out var c);
            info.RttMs = p.RoundTripTime;
            info.SilenceMs = p.TimeSinceLastPacket;
            info.UnreliableSent = c != null ? c[0] : 0;
            info.UnreliableReceived = c != null ? c[1] : 0;
            info.Resent = p.Statistics.PacketLoss;
            return true;
        }

        public void Discover(int port)
        {
            if (!manager.IsRunning && !manager.Start()) return;
            manager.SendBroadcast(Query, port);
            foreach (var b in DirectedBroadcasts())
                manager.SendUnconnectedMessage(Query, new IPEndPoint(b, port));
        }

        /// <summary>The broadcast address of every IPv4 network this machine is on (192.168.1.255, a ZeroTier /24's .255, ...).</summary>
        static List<IPAddress> DirectedBroadcasts()
        {
            var list = new List<IPAddress>();
            try
            {
                foreach (var nic in NetworkInterface.GetAllNetworkInterfaces())
                {
                    if (nic.OperationalStatus == OperationalStatus.Down || nic.NetworkInterfaceType == NetworkInterfaceType.Loopback) continue;
                    foreach (var ua in nic.GetIPProperties().UnicastAddresses)
                    {
                        if (ua.Address.AddressFamily != AddressFamily.InterNetwork || ua.IPv4Mask == null) continue;
                        byte[] a = ua.Address.GetAddressBytes(), m = ua.IPv4Mask.GetAddressBytes();
                        if (m[0] == 0) continue;                                  // no mask reported
                        var b = new byte[4];
                        for (int i = 0; i < 4; i++) b[i] = (byte)(a[i] | ~m[i]);
                        var addr = new IPAddress(b);
                        if (!list.Contains(addr)) list.Add(addr);
                    }
                }
            }
            catch (Exception) { }     // NetworkInformation can be patchy on some Mono platforms: the plain broadcast still goes out
            return list;
        }

        // ------------------------------------------------------------ LiteNetLib events

        void ILiteNetEventListener.OnConnectionRequest(LiteConnectionRequest request)
        {
            if (!host) { request.Reject(); return; }
            byte[] hello = request.Data.GetRemainingBytes();
            string refuse = ConnectRequest?.Invoke(request.RemoteEndPoint, hello);
            if (refuse != null) { request.Reject(Encoding.UTF8.GetBytes(refuse)); return; }
            var peer = request.Accept();
            if (peer != null) helloByPeer[peer.Id] = hello;
        }

        void ILiteNetEventListener.OnPeerConnected(LiteNetPeer peer)
        {
            peers[peer.Id] = peer;
            unreliableCount[peer.Id] = new long[2];
            helloByPeer.TryGetValue(peer.Id, out var hello);
            helloByPeer.Remove(peer.Id);
            Connected?.Invoke(peer.Id, hello ?? Array.Empty<byte>());
        }

        void ILiteNetEventListener.OnPeerDisconnected(LiteNetPeer peer, DisconnectInfo info)
        {
            peers.Remove(peer.Id);
            unreliableCount.Remove(peer.Id);
            string reason = info.Reason.ToString();
            if (info.AdditionalData != null && info.AdditionalData.AvailableBytes > 0)
                reason = Encoding.UTF8.GetString(info.AdditionalData.GetRemainingBytes());
            Disconnected?.Invoke(peer.Id, reason);
        }

        void ILiteNetEventListener.OnNetworkReceive(LiteNetPeer peer, NetPacketReader reader, DeliveryMethod deliveryMethod)
        {
            int n = reader.AvailableBytes;
            BytesReceived += n;
            // copy out: the reader's buffer is recycled when this returns
            var buf = new byte[n];
            Buffer.BlockCopy(reader.RawData, reader.Position, buf, 0, n);
            if (n > 0) Traffic.Received(buf[0], n);
            if (deliveryMethod == DeliveryMethod.Unreliable && unreliableCount.TryGetValue(peer.Id, out var c)) c[1]++;
            Received?.Invoke(peer.Id, buf, n);
        }

        void ILiteNetEventListener.OnNetworkReceiveUnconnected(IPEndPoint remote, NetPacketReader reader, UnconnectedMessageType type)
        {
            byte[] data = reader.GetRemainingBytes();
            if (host)
            {
                if (!StartsWith(data, Query)) return;
                var answer = DiscoveryAnswer?.Invoke();
                if (answer == null) return;
                var msg = new byte[AnswerTag.Length + answer.Length];
                Buffer.BlockCopy(AnswerTag, 0, msg, 0, AnswerTag.Length);
                Buffer.BlockCopy(answer, 0, msg, AnswerTag.Length, answer.Length);
                manager.SendUnconnectedMessage(msg, remote);
            }
            else if (StartsWith(data, AnswerTag))
            {
                var body = new byte[data.Length - AnswerTag.Length];
                Buffer.BlockCopy(data, AnswerTag.Length, body, 0, body.Length);
                Discovered?.Invoke(remote, body);
            }
        }

        /// <summary>Test layer: loses incoming packets (all kinds: data, acks, pings) at random and during one outage.</summary>
        sealed class DropLayer : PacketLayerBase
        {
            readonly float percent, outStart, outSeconds;
            readonly Stopwatch clock = Stopwatch.StartNew();
            readonly Random rng = new Random();
            public DropLayer(float percent, float outStart, float outSeconds) : base(0) { this.percent = percent; this.outStart = outStart; this.outSeconds = outSeconds; }

            public override void ProcessInboundPacket(ref IPEndPoint endPoint, ref byte[] data, ref int length)
            {
                double t = clock.Elapsed.TotalSeconds;
                if (outSeconds > 0 && t >= outStart && t < outStart + outSeconds) { length = 0; return; }
                if (percent > 0) lock (rng) if (rng.NextDouble() * 100 < percent) length = 0;      // receive threads (v4, v6)
            }

            public override void ProcessOutBoundPacket(ref IPEndPoint endPoint, ref byte[] data, ref int offset, ref int length) { }
        }

        static bool StartsWith(byte[] data, byte[] tag)
        {
            if (data == null || data.Length < tag.Length) return false;
            for (int i = 0; i < tag.Length; i++) if (data[i] != tag[i]) return false;
            return true;
        }
    }
}
