using System;
using System.Net;

namespace SimFlake.Net
{
    /// <summary>How a message travels. Reliable messages arrive once, in order, however big (the transport splits them).
    /// Unreliable ones may be lost or arrive out of order and must fit one packet (<see cref="INetTransport.MaxUnreliable"/>).</summary>
    public enum NetDelivery { Reliable, Unreliable }

    /// <summary>Health of one connection, read by <see cref="NetSession"/>'s link diagnostics (see <c>NetSessionLink.cs</c>).</summary>
    public struct NetLinkInfo
    {
        /// <summary>Round trip, ms (the library's average).</summary>
        public int RttMs;
        /// <summary>Time since anything (data, ack, ping) last came from the peer, ms. The library drops the peer past its timeout.</summary>
        public float SilenceMs;
        /// <summary>Unreliable messages we sent to / got from this peer since it connected (loss is measured on these).</summary>
        public long UnreliableSent, UnreliableReceived;
        /// <summary>Reliable packets we had to send again (each one was lost on the way, or its ack was).</summary>
        public long Resent;
    }

    /// <summary>
    /// What the multiplayer code needs from a network library, and nothing more. Everything above this (NetSession, the sync
    /// code) only sees peer ids and byte arrays, so the library underneath (LiteNetLib today, see
    /// <see cref="LiteNetTransport"/>) can be replaced by writing one new class. Not thread-safe: call everything, including
    /// <see cref="Poll"/>, from the main thread; the events fire from inside <see cref="Poll"/>.
    /// </summary>
    public interface INetTransport : IDisposable
    {
        /// <summary>Listen for clients on <paramref name="port"/> (and answer LAN discovery there).</summary>
        bool StartHost(int port);
        /// <summary>Connect to a host. <paramref name="hello"/> goes with the request; the host's <see cref="ConnectRequest"/> decides.</summary>
        bool StartClient(string host, int port, byte[] hello);
        void Stop();
        /// <summary>Deliver queued network events (call every frame).</summary>
        void Poll();

        void Send(int peer, byte[] data, int length, NetDelivery delivery);
        void Disconnect(int peer, string reason);

        /// <summary>Largest unreliable message, in bytes.</summary>
        int MaxUnreliable { get; }
        /// <summary>Round trip time to a peer in ms, or -1.</summary>
        int RoundTripMs(int peer);
        /// <summary>The link to a connected peer; false if there is none.</summary>
        bool Link(int peer, out NetLinkInfo info);
        long BytesSent { get; }
        long BytesReceived { get; }
        /// <summary>Payload bytes and messages by message id (what our code sent and got).</summary>
        NetTraffic Traffic { get; }
        /// <summary>What went into / came out of UDP datagrams, the library's headers, acks, resends and pings included (not IP/UDP headers).</summary>
        long WireBytesSent { get; }
        long WireBytesReceived { get; }
        long WirePacketsSent { get; }
        long WirePacketsReceived { get; }

        /// <summary>Host side: (endpoint, hello bytes) of a client asking to join; return null to accept or a reason to refuse.</summary>
        Func<IPEndPoint, byte[], string> ConnectRequest { get; set; }
        /// <summary>(peer, hello bytes): on the host, a client was accepted (its hello); on a client, the host accepted us (empty).</summary>
        event Action<int, byte[]> Connected;
        /// <summary>(peer, reason). On a client, the reason the host gave when it refused or kicked us, if any.</summary>
        event Action<int, string> Disconnected;
        event Action<int, byte[], int> Received;

        // ---- LAN discovery: a client broadcasts a query, hosts answer with a short description of themselves.
        /// <summary>Host side: the answer to a discovery query (null = stay quiet).</summary>
        Func<byte[]> DiscoveryAnswer { get; set; }
        /// <summary>Client side: ask every host on the local networks listening on <paramref name="port"/>.</summary>
        void Discover(int port);
        /// <summary>(host address, port, answer bytes)</summary>
        event Action<IPEndPoint, byte[]> Discovered;
    }
}
