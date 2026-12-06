using System.Collections.Generic;
using System.Reflection;
using System.Text;

namespace SimFlake.Net
{
    /// <summary>
    /// Bytes and messages by message id (the first byte, <see cref="NetProtocol"/>), sent and received, as our code hands them to
    /// the transport (payload only). The transport adds its own headers, acks and pings; <see cref="INetTransport.WireBytesSent"/>
    /// and friends count what actually went into UDP datagrams (IP + UDP headers, 28 B a packet, come on top; a ZeroTier
    /// tunnel adds its own, roughly another 50-60 B a packet).
    /// </summary>
    public sealed class NetTraffic
    {
        public readonly long[] SentBytes = new long[256], SentCount = new long[256], RecvBytes = new long[256], RecvCount = new long[256];

        public void Sent(byte id, int n) { SentBytes[id] += n; SentCount[id]++; }
        public void Received(byte id, int n) { RecvBytes[id] += n; RecvCount[id]++; }

        public NetTraffic Copy()
        {
            var c = new NetTraffic();
            SentBytes.CopyTo(c.SentBytes, 0); SentCount.CopyTo(c.SentCount, 0);
            RecvBytes.CopyTo(c.RecvBytes, 0); RecvCount.CopyTo(c.RecvCount, 0);
            return c;
        }

        static Dictionary<int, string> names;
        /// <summary>The <see cref="NetProtocol"/> constant's name for a message id.</summary>
        public static string Name(int id)
        {
            if (names == null)
            {
                names = new Dictionary<int, string>();
                foreach (var f in typeof(NetProtocol).GetFields(BindingFlags.Public | BindingFlags.Static))
                    if (f.IsLiteral && f.FieldType == typeof(byte)) names[(byte)f.GetRawConstantValue()] = f.Name;
            }
            return names.TryGetValue(id, out var n) ? n : "#" + id;
        }

        /// <summary>One line per message id with traffic since <paramref name="before"/>, in B/s over <paramref name="seconds"/>.</summary>
        public string Report(NetTraffic before, float seconds)
        {
            var sb = new StringBuilder();
            long ts = 0, tr = 0;
            for (int i = 0; i < 256; i++)
            {
                long s = SentBytes[i] - (before != null ? before.SentBytes[i] : 0), r = RecvBytes[i] - (before != null ? before.RecvBytes[i] : 0);
                long sc = SentCount[i] - (before != null ? before.SentCount[i] : 0), rc = RecvCount[i] - (before != null ? before.RecvCount[i] : 0);
                if (s == 0 && r == 0) continue;
                ts += s; tr += r;
                sb.Append($"  {Name(i),-14} sent {s / seconds,9:0} B/s ({sc / seconds,6:0.0}/s)   received {r / seconds,9:0} B/s ({rc / seconds,6:0.0}/s)\n");
            }
            sb.Append($"  {"payload total",-14} sent {ts / seconds,9:0} B/s                received {tr / seconds,9:0} B/s\n");
            return sb.ToString();
        }
    }
}
