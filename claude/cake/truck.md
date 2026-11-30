# Truck certification (title screen easter egg)

Moved here from `claude/title-screen.md` (2026-11-30). The title screen and its pickup are in `claude/title-screen.md`.

- The pickup's hitch receiver has a small hitch accessory: hold the mouse on the hitch receiver ~1 s and a "CERTIFY TRUCK?" tooltip
  slowly fades in by the cursor, a click hangs the truck nuts on (`TitleScreen.Certify`, `PickupTruck.AddHitchToy`).
- Jiggle physics: a damped pendulum on the pin nudged by a breeze, each lobe a soft body on a spring shaken by the swing, squash and
  stretch. A click on them once certified pokes them (`TitleScreen.Poke`/`Jiggle`).
- Stays for the session (`TitleScreen.TruckCertified`); `hitchAccessory` = on from the start. Visual only, no colliders (like the rest of the truck).
- Test: `--title-shots <dir>` includes a poke of the certified accessory (`title_jiggle.png`, log `[TitleShots] jiggle: ...` peak swing /
  lobe wobble), between the time-of-day pictures and START.
