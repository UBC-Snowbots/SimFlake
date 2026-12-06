#!/usr/bin/env python3
"""Key presses for UI tests (chat, menus): XKEYS_WINDOW=<window id> DISPLAY=:99 tools/xkeys.py Return 'text:hi there' Tab sleep:0.5 ...
Sends X test-extension key events to the window. On a nested X server (DISPLAY :99, Xephyr: see claude/testing.md) it gives
the window the focus itself; on any other display it stops as soon as the focused window isn't XKEYS_WINDOW, so keys never
land in someone's other apps. Window id: `xwininfo -root -tree | grep rover_sim` (nested) or `wmctrl -l`."""
import ctypes, sys, time
x = ctypes.CDLL("libX11.so.6"); t = ctypes.CDLL("libXtst.so.6")
x.XOpenDisplay.restype = ctypes.c_void_p
x.XStringToKeysym.restype = ctypes.c_ulong
d = x.XOpenDisplay(None)
import os, subprocess
TARGET = int(os.environ["XKEYS_WINDOW"], 16)
NESTED = os.environ.get("DISPLAY") == ":99"     # our own nested X server: no window manager, give the window the focus ourselves
def guard():
    if NESTED:
        x.XSetInputFocus(ctypes.c_void_p(d), ctypes.c_ulong(TARGET), 2, 0); x.XFlush(ctypes.c_void_p(d)); return
    out = subprocess.run(["xprop", "-root", "_NET_ACTIVE_WINDOW"], capture_output=True, text=True).stdout
    if int(out.strip().split()[-1], 16) != TARGET: sys.exit("focus is not on the sim window: stopped")
def key(name, shift=False):
    guard()
    ks = x.XStringToKeysym(name.encode()); kc = x.XKeysymToKeycode(ctypes.c_void_p(d), ctypes.c_ulong(ks))
    sh = x.XKeysymToKeycode(ctypes.c_void_p(d), ctypes.c_ulong(x.XStringToKeysym(b"Shift_L")))
    if shift: t.XTestFakeKeyEvent(ctypes.c_void_p(d), sh, 1, 0)
    t.XTestFakeKeyEvent(ctypes.c_void_p(d), kc, 1, 0); x.XFlush(ctypes.c_void_p(d)); time.sleep(0.06)
    t.XTestFakeKeyEvent(ctypes.c_void_p(d), kc, 0, 0)
    if shift: t.XTestFakeKeyEvent(ctypes.c_void_p(d), sh, 0, 0)
    x.XFlush(ctypes.c_void_p(d)); time.sleep(0.08)
names = {' ': 'space', ',': 'comma', '.': 'period', '!': 'exclam'}
for a in sys.argv[1:]:
    if a.startswith("sleep:"): time.sleep(float(a[6:]))
    elif a.startswith("text:"):
        for c in a[5:]: key(names.get(c, c), c.isupper() or c == '!')
    else: key(a)
