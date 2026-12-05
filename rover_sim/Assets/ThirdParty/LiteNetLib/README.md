# LiteNetLib 2.1.5 (vendored)

Reliable UDP networking library used by SimFlake's multiplayer transport (`Scripts/Net/LiteNetTransport.cs`, see
`claude/multiplayer.md`). Only that one file talks to LiteNetLib; everything else uses `INetTransport`.

- Source: https://github.com/RevenantX/LiteNetLib, tag `2.1.5` (commit aa6d03e), MIT licence (`LICENSE.txt`).
- Tarball sha256: `cb62278106fc88ab04324223024bcc70f467deb405a394498a8cf182a7d52247`.
- Copied unchanged: the `LiteNetLib/` folder's `*.cs`, `Layers/`, `Utils/` and `LiteNetLib.asmdef` (its own assembly,
  auto-referenced). Left out: the `.csproj`, `package.json`, samples, tests, docs.
- Pure C#. `NetManager.UseNativeSockets` (P/Invoke into the OS socket library) stays off.

To upgrade: replace the files with a newer tag's, update this README, recompile, run the net test (`claude/multiplayer.md`).
