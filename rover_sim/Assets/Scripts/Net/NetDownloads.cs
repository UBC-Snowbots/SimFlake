using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Compression;
using System.Net;
using System.Net.Sockets;
using System.Text;
using System.Threading;
using UnityEngine;

namespace SimFlake.Net
{
    /// <summary>
    /// The host hands out SimFlake itself (see <c>claude/multiplayer.md</c>, phase 4): a small HTTP server on the host's port
    /// (TCP, same number as the game's UDP port) with a page listing what can be downloaded. A newcomer opens
    /// <c>http://host:9400/</c> in a browser; a player with another version gets the link with the refusal.
    /// Offered: this host's own player, zipped from its install folder the first time someone asks (cached per build in
    /// <see cref="Application.temporaryCachePath"/>), and every <c>SimFlake-*.zip</c> in the folder <c>downloads</c> next to the
    /// player or in <c>--net-downloads dir</c> (e.g. <c>Builds/Players</c>: the other platforms' zips from
    /// <c>tools/build_players.sh</c>). Only those exact file names are served (no paths from requests touch the disk).
    /// Everything runs on its own threads; Unity is only asked for paths at start.
    /// </summary>
    public sealed class NetDownloads : IDisposable
    {
        public int Port { get; private set; }
        public string HostName;
        readonly string buildId, platform, installRoot, cacheDir, exeName;
        readonly bool editor;
        readonly List<string> extraDirs = new List<string>();
        TcpListener listener;
        Thread acceptThread, packThread;
        volatile bool stopping;
        int active;
        const int MaxActive = 6;

        // own player zip: packed once on demand
        readonly object packLock = new object();
        string ownZip;                 // finished zip, or null
        volatile float packProgress = -1;   // 0..1 while packing
        string packError;
        public long Served, BytesServed;

        public NetDownloads(string hostName)
        {
            HostName = hostName;
            buildId = Application.buildGUID ?? "";
            editor = Application.isEditor;
            switch (Application.platform)
            {
                case RuntimePlatform.WindowsPlayer: platform = "windows"; break;
                case RuntimePlatform.OSXPlayer: platform = "macos"; break;
                case RuntimePlatform.LinuxPlayer: platform = "linux"; break;
                default: platform = null; break;
            }
            // Linux / Windows: <root>/<name>_Data ; macOS: <root>/<name>.app/Contents
            var data = new DirectoryInfo(Application.dataPath);
            if (Application.platform == RuntimePlatform.OSXPlayer) { installRoot = data.Parent?.Parent?.Parent?.FullName; exeName = data.Parent?.Name; }
            else
            {
                installRoot = data.Parent?.FullName;
                exeName = data.Name.EndsWith("_Data") ? data.Name.Substring(0, data.Name.Length - 5) : null;
            }
            cacheDir = Application.temporaryCachePath;
            if (installRoot != null) extraDirs.Add(Path.Combine(installRoot, "downloads"));
            var a = Environment.GetCommandLineArgs();
            int i = Array.IndexOf(a, "--net-downloads");
            if (i >= 0 && i + 1 < a.Length) extraDirs.Add(Path.GetFullPath(a[i + 1]));
            // a zip from an earlier session of this build
            string cached = CachedZipPath;
            if (cached != null && File.Exists(cached)) ownZip = cached;
        }

        string OwnZipName => platform == null ? null : $"SimFlake-{(buildId.Length >= 8 ? buildId.Substring(0, 8) : "dev")}-{platform}.zip";
        string CachedZipPath => OwnZipName == null || cacheDir == null ? null : Path.Combine(cacheDir, OwnZipName);
        /// <summary>Can this host offer its own player (a built player, not the editor)?</summary>
        public bool CanPackOwn => !editor && platform != null && installRoot != null && exeName != null;
        public string OwnState => !CanPackOwn ? "not offered (running in the editor)" : ownZip != null ? "ready" :
            packProgress >= 0 ? $"packing {packProgress * 100:0} %" : packError != null ? "failed: " + packError : "packed when first asked for";

        public bool Start(int port)
        {
            try
            {
                listener = new TcpListener(IPAddress.Any, port);
                listener.Start();
            }
            catch (Exception e)
            {
                Debug.LogWarning($"[Net] can't serve downloads on TCP port {port}: {e.Message}");
                listener = null;
                return false;
            }
            Port = port;
            acceptThread = new Thread(AcceptLoop) { IsBackground = true, Name = "SimFlake downloads" };
            acceptThread.Start();
            Debug.Log($"[Net] serving downloads on http://*:{port}/ ({(CanPackOwn ? "this player: " + OwnState : "no own player")}, {Extras().Count} more zip(s))");
            return true;
        }

        public void Dispose()
        {
            stopping = true;
            try { listener?.Stop(); } catch (Exception) { }
            listener = null;
        }

        /// <summary>The extra zips offered: name -> full path (first folder wins).</summary>
        Dictionary<string, string> Extras()
        {
            var d = new Dictionary<string, string>();
            foreach (var dir in extraDirs)
            {
                try
                {
                    if (!Directory.Exists(dir)) continue;
                    foreach (var f in Directory.GetFiles(dir, "SimFlake-*.zip"))
                    {
                        var n = Path.GetFileName(f);
                        if (!d.ContainsKey(n)) d[n] = f;
                    }
                }
                catch (Exception) { }
            }
            return d;
        }

        // ------------------------------------------------------------ HTTP

        void AcceptLoop()
        {
            while (!stopping)
            {
                TcpClient c;
                try { c = listener.AcceptTcpClient(); }
                catch (Exception) { if (stopping) return; Thread.Sleep(100); continue; }
                if (Interlocked.Increment(ref active) > MaxActive)
                {
                    Interlocked.Decrement(ref active);
                    try { using (c) Respond(c.GetStream(), 503, "text/plain", Encoding.UTF8.GetBytes("busy: too many downloads at once, try again in a minute\n"), false); } catch (Exception) { }
                    continue;
                }
                new Thread(() => { try { Handle(c); } catch (Exception) { } finally { c.Close(); Interlocked.Decrement(ref active); } })
                    { IsBackground = true, Name = "SimFlake download" }.Start();
            }
        }

        void Handle(TcpClient c)
        {
            c.ReceiveTimeout = 10000; c.SendTimeout = 60000;
            var s = c.GetStream();
            // the request head (we only need its first line)
            var head = new StringBuilder();
            var buf = new byte[1];
            while (head.Length < 8192)
            {
                if (s.Read(buf, 0, 1) <= 0) return;
                head.Append((char)buf[0]);
                if (head.Length >= 4 && head[head.Length - 1] == '\n' && head.ToString().EndsWith("\r\n\r\n")) break;
            }
            var first = head.ToString().Split('\n')[0].Trim().Split(' ');
            if (first.Length < 2) return;
            bool headOnly = first[0] == "HEAD";
            if (first[0] != "GET" && !headOnly) { Respond(s, 405, "text/plain", Encoding.UTF8.GetBytes("GET only\n"), false); return; }
            string path = Uri.UnescapeDataString(first[1].Split('?')[0]);
            if (path == "/" || path == "/index.html") { Respond(s, 200, "text/html; charset=utf-8", Encoding.UTF8.GetBytes(Page()), headOnly); return; }
            string name = path.TrimStart('/');
            if (name == OwnZipName && CanPackOwn)
            {
                string z;
                lock (packLock) z = ownZip;
                if (z == null)
                {
                    StartPacking();
                    Respond(s, 503, "text/html; charset=utf-8", Encoding.UTF8.GetBytes(Html("Packing...",
                        $"<p>{Esc(HostName)}'s SimFlake is being zipped for you ({OwnState}). This page reloads by itself.</p>", 3)), headOnly);
                    return;
                }
                SendFile(s, z, name, headOnly);
                return;
            }
            if (Extras().TryGetValue(name, out var file)) { SendFile(s, file, name, headOnly); return; }
            Respond(s, 404, "text/plain", Encoding.UTF8.GetBytes("not here\n"), headOnly);
        }

        static void Respond(Stream s, int code, string type, byte[] body, bool headOnly)
        {
            string status = code == 200 ? "OK" : code == 404 ? "Not Found" : code == 503 ? "Service Unavailable" : "Error";
            var h = Encoding.ASCII.GetBytes($"HTTP/1.1 {code} {status}\r\nContent-Type: {type}\r\nContent-Length: {body.Length}\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n");
            s.Write(h, 0, h.Length);
            if (!headOnly) s.Write(body, 0, body.Length);
        }

        void SendFile(Stream s, string file, string name, bool headOnly)
        {
            using (var f = new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16))
            {
                var h = Encoding.ASCII.GetBytes($"HTTP/1.1 200 OK\r\nContent-Type: application/zip\r\nContent-Length: {f.Length}\r\n" +
                                                $"Content-Disposition: attachment; filename=\"{name}\"\r\nConnection: close\r\n\r\n");
                s.Write(h, 0, h.Length);
                if (headOnly) return;
                Interlocked.Increment(ref Served);
                var b = new byte[1 << 16];
                int n;
                while ((n = f.Read(b, 0, b.Length)) > 0 && !stopping) { s.Write(b, 0, n); Interlocked.Add(ref BytesServed, n); }
            }
        }

        static string Esc(string t) => WebUtility.HtmlEncode(t ?? "");

        static string Html(string title, string body, int refresh = 0) =>
            "<!DOCTYPE html><html><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width\">" +
            (refresh > 0 ? $"<meta http-equiv=\"refresh\" content=\"{refresh}\">" : "") +
            $"<title>{Esc(title)}</title><style>body{{font-family:sans-serif;background:#0b1418;color:#dfe9ec;max-width:46em;margin:2em auto;padding:0 1em}}" +
            "a{color:#5ddcf2}code{background:#16242a;padding:1px 4px}li{margin:.4em 0}.dim{color:#7a9499}</style></head><body>" + body + "</body></html>";

        string Page()
        {
            var sb = new StringBuilder();
            sb.Append($"<h1>SimFlake from {Esc(HostName)}</h1>");
            sb.Append("<p>The UBC Snowbots rover simulator. Download the zip for your computer, unzip it and run it, then on its title page " +
                      "go to <b>MULTIPLAYER</b> and join this host (it shows up in the list on the same network or ZeroTier, or type its address).</p><ul>");
            int n = 0;
            if (CanPackOwn)
            {
                n++;
                string size = ownZip != null && File.Exists(ownZip) ? $" ({new FileInfo(ownZip).Length / (1 << 20)} MB)" : "";
                sb.Append($"<li><a href=\"/{Esc(OwnZipName)}\">{Esc(OwnZipName)}</a>{size}: <b>{Esc(Pretty(platform))}</b>, exactly the version " +
                          $"{Esc(HostName)} runs <span class=\"dim\">({Esc(OwnState)})</span></li>");
            }
            foreach (var kv in Extras())
            {
                if (kv.Key == OwnZipName) continue;
                n++;
                long mb = 0; try { mb = new FileInfo(kv.Value).Length / (1 << 20); } catch (Exception) { }
                sb.Append($"<li><a href=\"/{Esc(kv.Key)}\">{Esc(kv.Key)}</a> ({mb} MB)</li>");
            }
            sb.Append("</ul>");
            if (n == 0) sb.Append("<p>Nothing to download here (the host runs SimFlake in the Unity editor and has no zips in a <code>downloads</code> folder).</p>");
            sb.Append("<p class=\"dim\">Linux: <code>unzip</code> it and run <code>./rover_sim.x86_64</code> (or the file named like the zip's player). " +
                      "Windows: unzip, run <code>SimFlake.exe</code> (SmartScreen: More info &gt; Run anyway). macOS: unzip, " +
                      "<code>xattr -cr SimFlake.app</code>, then open it. Other platforms' zips appear here when the host puts them in its " +
                      "<code>downloads</code> folder (<code>tools/build_players.sh</code> makes them).</p>");
            return Html("SimFlake from " + HostName, sb.ToString());
        }

        static string Pretty(string p) => p == "linux" ? "Linux" : p == "windows" ? "Windows" : p == "macos" ? "macOS" : p;

        // ------------------------------------------------------------ packing this host's own player

        public void StartPacking()
        {
            lock (packLock)
            {
                if (ownZip != null || packThread != null || !CanPackOwn) return;
                packProgress = 0; packError = null;
                packThread = new Thread(Pack) { IsBackground = true, Name = "SimFlake pack", Priority = System.Threading.ThreadPriority.BelowNormal };
                packThread.Start();
            }
        }

        /// <summary>The files of this player (not everything next to it: the folder may be ~/Downloads): the executable, its
        /// _Data folder and Unity's runtime files; on macOS the whole .app.</summary>
        List<(string full, string rel)> PlayerFiles()
        {
            var list = new List<(string, string)>();
            var root = new DirectoryInfo(installRoot);
            void AddDir(DirectoryInfo d, string rel)
            {
                list.Add((null, rel + "/"));
                foreach (var f in d.GetFiles()) list.Add((f.FullName, rel + "/" + f.Name));
                foreach (var sub in d.GetDirectories())
                {
                    if (sub.Name.Contains("_DoNotShip") || sub.Name.Contains("_ButDontShipItWithYourGame")) continue;
                    AddDir(sub, rel + "/" + sub.Name);
                }
            }
            if (Application.platform == RuntimePlatform.OSXPlayer) { AddDir(new DirectoryInfo(Path.Combine(installRoot, exeName)), exeName); return list; }
            foreach (var d in root.GetDirectories())
                if (d.Name == exeName + "_Data" || d.Name == "MonoBleedingEdge" || d.Name == "D3D12") AddDir(d, d.Name);
            foreach (var f in root.GetFiles())
            {
                string n = f.Name;
                if (n == exeName || n.StartsWith(exeName + ".") || n.StartsWith("UnityPlayer") || n.StartsWith("UnityCrashHandler") ||
                    (Application.platform == RuntimePlatform.WindowsPlayer && n.EndsWith(".dll")))
                    list.Add((f.FullName, n));
            }
            return list;
        }

        void Pack()
        {
            string dest = CachedZipPath, part = dest + ".part";
            try
            {
                Directory.CreateDirectory(Path.GetDirectoryName(dest));
                var files = PlayerFiles();
                long total = 0, done = 0;
                foreach (var (full, _) in files) if (full != null) total += new FileInfo(full).Length;
                using (var outFile = new FileStream(part, FileMode.Create, FileAccess.ReadWrite, FileShare.None, 1 << 16))
                {
                    var zip = new ZipWriter(outFile);
                    foreach (var (full, rel) in files)
                    {
                        if (stopping) throw new OperationCanceledException("host stopped");
                        if (full == null) { zip.AddDirectory(rel); continue; }
                        zip.AddFile(rel, full, Executable(rel));
                        done += new FileInfo(full).Length;
                        packProgress = total > 0 ? (float)done / total : 1;
                    }
                    zip.Finish();
                }
                if (File.Exists(dest)) File.Delete(dest);
                File.Move(part, dest);
                lock (packLock) { ownZip = dest; packThread = null; }
                packProgress = -1;
                Debug.Log($"[Net] packed this player for download: {dest} ({new FileInfo(dest).Length / (1 << 20)} MB, {files.Count} entries)");
            }
            catch (Exception e)
            {
                try { if (File.Exists(part)) File.Delete(part); } catch (Exception) { }
                lock (packLock) { packError = e.Message; packThread = null; }
                packProgress = -1;
                Debug.LogWarning("[Net] couldn't pack this player for download: " + e.Message);
            }
        }

        /// <summary>Unix mode for an entry: the player, shared libraries and the macOS executables need their x bit.</summary>
        bool Executable(string rel)
        {
            string n = Path.GetFileName(rel);
            return n == exeName || n.EndsWith(".x86_64") || n.EndsWith(".so") || n.EndsWith(".dylib") || n.EndsWith(".sh") ||
                   rel.Contains("/Contents/MacOS/") || n == "crashpad_handler";
        }

        /// <summary>
        /// A plain zip writer (deflate, Unix permissions, UTF-8 names; no zip64, so under 4 GB and 65535 entries: a player is
        /// ~0.4 GB and a few hundred files). Written here rather than System.IO.Compression.ZipArchive because Unity's profile
        /// doesn't reference that assembly by default and its Unix mode support varies.
        /// </summary>
        sealed class ZipWriter
        {
            readonly Stream s;
            readonly MemoryStream central = new MemoryStream();
            int count;
            readonly ushort dosTime, dosDate;
            static readonly uint[] crcTable = MakeCrcTable();

            public ZipWriter(Stream s)
            {
                this.s = s;
                var t = DateTime.Now;
                dosTime = (ushort)((t.Hour << 11) | (t.Minute << 5) | (t.Second / 2));
                dosDate = (ushort)(((t.Year - 1980) << 9) | (t.Month << 5) | t.Day);
            }

            static uint[] MakeCrcTable()
            {
                var t = new uint[256];
                for (uint i = 0; i < 256; i++) { uint c = i; for (int k = 0; k < 8; k++) c = (c & 1) != 0 ? 0xEDB88320u ^ (c >> 1) : c >> 1; t[i] = c; }
                return t;
            }

            static void U16(Stream o, int v) { o.WriteByte((byte)v); o.WriteByte((byte)(v >> 8)); }
            static void U32(Stream o, uint v) { o.WriteByte((byte)v); o.WriteByte((byte)(v >> 8)); o.WriteByte((byte)(v >> 16)); o.WriteByte((byte)(v >> 24)); }

            void Local(byte[] name, int method, uint crc, uint csize, uint usize)
            {
                U32(s, 0x04034b50); U16(s, 20); U16(s, 0x0800); U16(s, method); U16(s, dosTime); U16(s, dosDate);
                U32(s, crc); U32(s, csize); U32(s, usize); U16(s, name.Length); U16(s, 0);
                s.Write(name, 0, name.Length);
            }

            void Central(byte[] name, int method, uint crc, uint csize, uint usize, uint mode, uint dosAttr, uint offset)
            {
                var c = central;
                U32(c, 0x02014b50); U16(c, (3 << 8) | 20); U16(c, 20); U16(c, 0x0800); U16(c, method); U16(c, dosTime); U16(c, dosDate);
                U32(c, crc); U32(c, csize); U32(c, usize); U16(c, name.Length); U16(c, 0); U16(c, 0); U16(c, 0); U16(c, 0);
                U32(c, (mode << 16) | dosAttr); U32(c, offset);
                c.Write(name, 0, name.Length);
                if (++count > 65535) throw new InvalidOperationException("too many files for a plain zip");
            }

            public void AddDirectory(string rel)
            {
                var name = Encoding.UTF8.GetBytes(rel);
                uint offset = (uint)s.Position;
                Local(name, 0, 0, 0, 0);
                Central(name, 0, 0, 0, 0, 0x41EDu /* dir 0755 */, 0x10, offset);
            }

            public void AddFile(string rel, string path, bool exec)
            {
                var name = Encoding.UTF8.GetBytes(rel);
                long offset = s.Position;
                if (offset > uint.MaxValue) throw new InvalidOperationException("over 4 GB");
                Local(name, 8, 0, 0, 0);
                long dataStart = s.Position;
                uint crc = 0xFFFFFFFFu; long usize = 0;
                var buf = new byte[1 << 16];
                using (var f = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 1 << 16))
                using (var z = new DeflateStream(s, System.IO.Compression.CompressionLevel.Fastest, true))
                {
                    int n;
                    while ((n = f.Read(buf, 0, buf.Length)) > 0)
                    {
                        for (int i = 0; i < n; i++) crc = crcTable[(crc ^ buf[i]) & 0xFF] ^ (crc >> 8);
                        z.Write(buf, 0, n);
                        usize += n;
                    }
                }
                crc ^= 0xFFFFFFFFu;
                long end = s.Position, csize = end - dataStart;
                if (usize > uint.MaxValue || csize > uint.MaxValue) throw new InvalidOperationException(rel + " is over 4 GB");
                s.Position = offset + 14;                                   // crc, sizes in the local header
                U32(s, crc); U32(s, (uint)csize); U32(s, (uint)usize);
                s.Position = end;
                Central(name, 8, crc, (uint)csize, (uint)usize, exec ? 0x81EDu /* file 0755 */ : 0x81A4u /* file 0644 */, 0, (uint)offset);
            }

            public void Finish()
            {
                long cdStart = s.Position;
                central.Position = 0;
                central.CopyTo(s);
                long cdSize = s.Position - cdStart;
                U32(s, 0x06054b50); U16(s, 0); U16(s, 0); U16(s, count); U16(s, count);
                U32(s, (uint)cdSize); U32(s, (uint)cdStart); U16(s, 0);
            }
        }
    }
}
