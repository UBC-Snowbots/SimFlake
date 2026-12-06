SimFlake launcher (UBC Snowbots rover simulator)
================================================

Start SimFlake from here. The launcher downloads the latest SimFlake from GitHub, keeps it up to date and starts it.
You never need to download anything again: when a new version is out, the launcher (or UPDATE on SimFlake's title page)
installs it.

  Linux    double-click SimFlake.x86_64, or run ./SimFlake.x86_64 in a terminal (anything after it is passed to SimFlake,
           e.g. ./SimFlake.x86_64 --rosbridge-url ws://127.0.0.1:9090). ROS: see the SimFlake README.
  Windows  double-click SimFlake.exe. Windows may say "Windows protected your PC": More info > Run anyway (once).
  macOS    the app isn't notarized. Once, in Terminal:  xattr -cr SimFlake.app   then open it (or System Settings >
           Privacy & Security > Open Anyway).

Where things go: the game is installed in the "game" folder next to the launcher (macOS: ~/Library/Application Support/SimFlake).
The version before the current one is kept, so if a release is broken, PLAY <version> (previous) still works.
Delete the folder to uninstall. More: https://github.com/UBC-Snowbots/SimFlake
