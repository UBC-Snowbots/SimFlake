// Shared by the game (rover_sim/Assets/Scripts/Tools/ZipReader.cs) and the launcher (launcher/Assets/Scripts/ZipReader.cs):
// keep the two files identical (tools/release.sh checks).
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Security.Cryptography;
using System.Text;

/// <summary>
/// A plain zip reader for the release zips (see <c>claude/players.md</c>): central directory, stored or deflated entries, zip64
/// (what Info-ZIP writes past 4 GB or 65535 files). Unix modes (executables to chmod) and symlinks (macOS app bundles) come back
/// as lists for the caller to apply; paths that leave the target folder are refused.
/// </summary>
public static class ZipReader
{
    public sealed class Result
    {
        public readonly List<string> Executable = new List<string>();
        public readonly List<(string link, string target)> Symlinks = new List<(string, string)>();
        public readonly HashSet<string> TopLevel = new HashSet<string>();
        public int Files;
    }

    static int U16(byte[] b, int o) => b[o] | b[o + 1] << 8;
    static uint U32(byte[] b, int o) => (uint)(b[o] | b[o + 1] << 8 | b[o + 2] << 16 | b[o + 3] << 24);
    static long U64(byte[] b, int o) => (long)U32(b, o) | (long)U32(b, o + 4) << 32;

    public static Result Extract(string zip, string dest, Action<float> progress)
    {
        var res = new Result();
        using (var f = new FileStream(zip, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16))
        {
            // end of central directory: in the last 64 KB + 22
            int tail = (int)Math.Min(f.Length, 65557);
            var t = new byte[tail];
            f.Position = f.Length - tail; ReadAll(f, t, tail);
            int eocd = -1;
            for (int i = tail - 22; i >= 0; i--) if (U32(t, i) == 0x06054b50) { eocd = i; break; }
            if (eocd < 0) throw new Exception("not a zip");
            long count = U16(t, eocd + 10), cdSize = U32(t, eocd + 12), cdOff = U32(t, eocd + 16);
            if (count == 0xFFFF || cdSize == 0xFFFFFFFF || cdOff == 0xFFFFFFFF)
            {
                // zip64: a locator just before the end record points at the zip64 end record
                if (eocd < 20 || U32(t, eocd - 20) != 0x07064b50) throw new Exception("zip64 locator missing");
                long rec = U64(t, eocd - 20 + 8);
                var z = new byte[56];
                f.Position = rec; ReadAll(f, z, 56);
                if (U32(z, 0) != 0x06064b50) throw new Exception("bad zip64 end record");
                count = U64(z, 32); cdSize = U64(z, 40); cdOff = U64(z, 48);
            }
            if (cdSize > int.MaxValue) throw new Exception("central directory too big");
            var cd = new byte[cdSize];
            f.Position = cdOff; ReadAll(f, cd, (int)cdSize);
            string full = Path.GetFullPath(dest).TrimEnd(Path.DirectorySeparatorChar) + Path.DirectorySeparatorChar;
            Directory.CreateDirectory(full);
            var buf = new byte[1 << 16];
            int p = 0;
            for (long k = 0; k < count; k++)
            {
                if (U32(cd, p) != 0x02014b50) throw new Exception("bad central directory");
                int madeBy = U16(cd, p + 4) >> 8, method = U16(cd, p + 10);
                long csize = U32(cd, p + 20), usize = U32(cd, p + 24);
                int nlen = U16(cd, p + 28), xlen = U16(cd, p + 30), clen = U16(cd, p + 32);
                uint ext = U32(cd, p + 38); long loc = U32(cd, p + 42);
                string name = Encoding.UTF8.GetString(cd, p + 46, nlen).Replace('\\', '/');
                // zip64 extra field (id 1): the 64-bit values of the fields that are 0xFFFFFFFF, in this order
                for (int x = p + 46 + nlen, xend = x + xlen; x + 4 <= xend;)
                {
                    int id = U16(cd, x), len = U16(cd, x + 2), q = x + 4;
                    if (id == 1)
                    {
                        if (usize == 0xFFFFFFFF) { usize = U64(cd, q); q += 8; }
                        if (csize == 0xFFFFFFFF) { csize = U64(cd, q); q += 8; }
                        if (loc == 0xFFFFFFFF) { loc = U64(cd, q); }
                    }
                    x += 4 + len;
                }
                p += 46 + nlen + xlen + clen;
                if (name.StartsWith("./")) name = name.Substring(2);
                if (name.Length == 0 || name.StartsWith("/") || name.Contains("../") || name == "..") throw new Exception("unsafe path in zip: " + name);
                string target = Path.GetFullPath(Path.Combine(full, name));
                if (!target.StartsWith(full)) throw new Exception("unsafe path in zip: " + name);
                res.TopLevel.Add(name.Split('/')[0]);
                uint mode = madeBy == 3 ? ext >> 16 : 0;
                if (name.EndsWith("/")) { Directory.CreateDirectory(target); continue; }
                Directory.CreateDirectory(Path.GetDirectoryName(target));
                // local header: its own name / extra lengths
                var lh = new byte[30];
                f.Position = loc; ReadAll(f, lh, 30);
                if (U32(lh, 0) != 0x04034b50) throw new Exception("bad local header: " + name);
                f.Position = loc + 30 + U16(lh, 26) + U16(lh, 28);
                var data = new SubStream(f, csize);
                if ((mode & 0xF000) == 0xA000)
                {
                    // a symlink: its data is the target path; the caller makes it
                    var ms = new MemoryStream();
                    using (var src = method == 8 ? (Stream)new DeflateStream(data, CompressionMode.Decompress, true) : data) src.CopyTo(ms);
                    res.Symlinks.Add((name, Encoding.UTF8.GetString(ms.ToArray())));
                    continue;
                }
                using (var o = new FileStream(target, FileMode.Create, FileAccess.Write, FileShare.None, 1 << 16))
                using (var src = method == 8 ? (Stream)new DeflateStream(data, CompressionMode.Decompress, true) : method == 0 ? data : throw new Exception($"zip method {method} isn't supported"))
                {
                    int n;
                    while ((n = src.Read(buf, 0, buf.Length)) > 0) o.Write(buf, 0, n);
                    if (o.Length != usize) throw new Exception("size mismatch: " + name);
                }
                if ((mode & 0x49) != 0) res.Executable.Add(name);       // any x bit
                res.Files++;
                progress?.Invoke((float)(k + 1) / count);
            }
        }
        return res;
    }

    /// <summary>"sha256:&lt;hex&gt;" of a file (GitHub lists each release asset's digest this way).</summary>
    public static string Sha256(string file)
    {
        using (var s = new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16))
        using (var h = SHA256.Create())
        {
            var sb = new StringBuilder("sha256:");
            foreach (var b in h.ComputeHash(s)) sb.Append(b.ToString("x2"));
            return sb.ToString();
        }
    }

    static void ReadAll(Stream s, byte[] b, int n)
    {
        int got = 0;
        while (got < n) { int k = s.Read(b, got, n - got); if (k <= 0) throw new Exception("zip cut short"); got += k; }
    }

    /// <summary>The next <c>length</c> bytes of a stream.</summary>
    sealed class SubStream : Stream
    {
        readonly Stream s; long left;
        public SubStream(Stream s, long length) { this.s = s; left = length; }
        public override int Read(byte[] b, int o, int c)
        {
            if (left <= 0) return 0;
            int n = s.Read(b, o, (int)Math.Min(c, left));
            left -= n;
            return n;
        }
        public override bool CanRead => true; public override bool CanSeek => false; public override bool CanWrite => false;
        public override long Length => throw new NotSupportedException();
        public override long Position { get => throw new NotSupportedException(); set => throw new NotSupportedException(); }
        public override void Flush() { }
        public override long Seek(long o, SeekOrigin r) => throw new NotSupportedException();
        public override void SetLength(long v) => throw new NotSupportedException();
        public override void Write(byte[] b, int o, int c) => throw new NotSupportedException();
    }
}
