# Props: interactable course objects (keyboard so far) and the Warehouse world

The URC course objects being recreated (list: `claude/urc-interactables.md`). Each prop builds its meshes and textures in code at run
time; the prefab only holds settings. Physics is real: keys and (later) buttons are rigid bodies a gripper pushes, and their sound comes
from the same events. Written 2026-11-30, when the keyboard was built.

## Files

| File | What |
|---|---|
| `Scripts/Props/IPressable.cs` | Interface for anything a finger presses (`Press(force, fingerMass)` every step, `ReleasePress()`). Keys now; lander buttons and switches later |
| `Scripts/Props/ArucoTag.cs` | A printed 4x4_50 tag (white square incl. border, lit matte paper, faces local +y, image top = +z). `size` = whole printed square |
| `Scripts/Props/Keyboard/KeyboardProp.cs` | The keyboard: builds case, plate, switch housings, keycaps, logo panel, lock lights, cable; typed text; events |
| `Scripts/Props/Keyboard/KeyboardKey.cs` | One key: Rigidbody + ConfigurableJoint + the switch's force curve; switch events |
| `Scripts/Props/Keyboard/KeySwitchSpec.cs` | ScriptableObject: force curve, travel points, masses, acoustics. Defaults = Outemu Blue |
| `Scripts/Props/Keyboard/KeyboardLayout.cs` | K552 layout (87-key ANSI TKL): positions, legends, Fn legends, typed characters |
| `Scripts/Props/Keyboard/KeyLegends.cs` | Blocky stroke font + legend atlas rasteriser (albedo + backlight emission maps) |
| `Scripts/Props/Keyboard/KeyboardMeshes.cs` | Procedural meshes: OEM keycap, switch housing, stabiliser, case, box, tube |
| `Scripts/Props/Keyboard/KeyboardRos.cs` | Optional sim-only topics (below) |
| `Scripts/Audio/KeyboardSound.cs` | The keyboard's sound (part PROPS) |
| `Scripts/Tools/PropPoke.cs` | LMB presses keys (mouse / astronaut hand) |
| `Scripts/Tools/KeyboardTestRunner.cs` | `--keyboard-test` |
| `Scripts/Editor/PropsSetup.cs` | Spec asset (created once, never overwritten), material templates, `Prefabs/Props/Keyboard/Keyboard_K552.prefab` |
| `Scripts/Editor/WarehouseBuilder.cs` | `Scenes/Warehouse.unity` + `Worlds/Warehouse/` |

## The keyboard (Redragon K552 KUMARA, rule 1.d.ii)

**What it is, and where each number came from:**
- **Model:** the rules link Amazon ASIN B016MAK38U. Its URL slug ends "Mechanical-Keyboard-Equivalent", the K552 listing titled "...Cherry MX Blue
  Equivalent Switches". So: **Outemu Blue** (clicky), single-colour **red** backlight. The rules' photo shows red lit legends. Amazon blocks bots, so
  the listing itself wasn't read. Other K552 variants exist (Outemu Red, RGB). Swap the spec for those.
- **Size and mass:** 354 x 123 x 37 mm, 0.88 kg (TechPowerUp review, via search snippets). The case wedge (plate 12 mm high at the front,
  19 mm at the back) is an **estimate** that makes 37 mm overall with an F-row cap.
- **Look**, from the rules' photo (decoded and cropped, `urc-interactables.md`):
  - floating black ABS keycaps over a dark metal plate, with red shine-through legends in a blocky font;
  - printed white Fn legends: media icons in boxes on F1-F12, arrows under W A S D, W A S D beside the arrow keys;
  - the REDRAGON panel with the Caps / Scroll lock lights above the arrow keys;
  - the spacebar's short red bar.
  The font is our own stroke font, close to the K552's but not a copy.
- **Keycaps:** OEM profile. Row heights and tilts are **estimates** (`KeyboardMeshes.Rows`). The skirt is 18.2 mm (19.05 pitch - 0.85 gap),
  the top about 12.3 x 14.4 mm, with a cylindrical dish of 0.45 mm on 1u and a flat top on the spacebar. The skirt sits 6.3 mm above the plate,
  showing the switch housings (floating keys).
- **Switch force curve:** **RTINGS' measured Outemu Blue**: 34 gf at rest, 57 gf tactile peak, actuation 39 gf at 1.9 mm, bottom-out 61 gf
  at 3.7 mm (the spec sheet says 50 gf / 4 mm). **Estimates:**
  - peak position 1.45 mm, reset 1.5 mm, jacket reset 1.1 mm;
  - friction 3 gf;
  - the curve shape between the measured points;
  - masses: stem 0.45 g, 1u cap 1.9 g (wider caps scale with width), stabiliser 1.2 g.

**Physics** (`KeyboardKey`):
- **Joint:** each keycap is a Rigidbody on a ConfigurableJoint. It slides only along the switch axis, and the limit is the top and bottom
  stops (anchor at mid-travel, because the limit is symmetric).
- **Contact distance:** the joint limit's `contactDistance` is half the travel. With a small one, a fast key ran ~0.3 mm through the bottom
  stop in a step.
- **Forces every step:**
  - the switch curve for the jacket state (armed / snapped);
  - a finger's force (`Press`; the finger's mass rides on the key while it presses);
  - **Coulomb friction**: the force that would stop the stem this step, clamped to ±friction, so it sticks or slides. A tanh-of-speed
    friction read 3-5 gf low on a slow sweep, and its stiffness was unstable at 5 ms.
- **Reaction:** the board gets the reaction (a loose keyboard is pushed down by its springs).
- **Events:**
  - Click when the jacket snaps (travel ≥ the peak);
  - UpClick when it is dragged back (≤ the jacket reset);
  - contact down/up at actuation / reset;
  - BottomOut / TopOut at the stops.
- **Impact energy = energy balance from the last step:** kinetic energy then, plus the work of switch, finger, gravity and friction over the rest
  of the way, plus ½ m v² of whatever pushes the key (the touching body's mass, capped at `maxPusherMass` 0.03 kg, a contact patch's worth).
  **Why:** a released key returns at ~1 m/s, i.e. its whole travel within one 5 ms step, so "speed before the stop" missed 10 of 16 top-outs.
- **Typed text:** `KeyboardProp.Typed` acts like a text box (Shift, Caps Lock with its light, Backspace; Scroll Lock toggles its light).
  `KeyEvent` and `TypedChanged` report changes.
- **Mounting:** `mounted` = kinematic board (on a panel / lander). Otherwise a loose 0.88 kg object.
- Keys don't collide with their own case. Neighbouring keycap hulls have ~1.5 mm between them.

**Sound** (`KeyboardSound`, part PROPS): event energy x efficiency (spec fields, **estimates**), through resonances (also spec / per size class):
- **Click:** the leaf's stored energy (area between the armed and snapped curves up to the peak, ~1.4e-4 J) x 4e-5. Modes 4.2 / 7.4 / 2.3 kHz,
  under 1 ms.
- **UpClick:** 0.3 of a click.
- **Bottom-out / top-out:** x 6e-6, through:
  - the stem-on-housing modes (2.7 / 5.2 kHz);
  - the keycap cavity (1u 1.65 kHz, 2u 1.15 kHz, spacebar 560 Hz);
  - the case (~400 Hz);
  - spring ping (6.3 kHz, 4 %);
  - stabiliser rattle on 2u+ keys (35 %).
- **Variation:** ±25 % random per stroke.
- **Measured before sound round 1** (`--keyboard-test`, mic 0.5 m; now see "Not done / next"): clicks 73 dB peak (75 max), bottom-outs 68-69, top-outs 69, upclicks 69; spectral centroid of
  typing 2.5 kHz, 75 % of the energy between 1 and 8 kHz. Each stroke dies in ~60 ms.
- **Not calibrated:** record the real K552 at 0.5 m (the same "Hello URC" typing) and tune the efficiencies and modes.

**Using it:**
- **LMB** on a key presses it (free / follow camera: under the mouse; astronaut with empty hands: centre of view within 1.2 m). Hold = hold it
  down. The finger's force ramps to 1 N over 30 ms, its mass is 12 g, and a click is at least 90 ms (`PropPoke` constants).
- **From code:**
  - `kb.Key("A").Press(forceN, fingerMassKg)` every physics step, then `ReleasePress()`;
  - `kb.Typed`, `kb.ClearTyped()`, `kb.KeyEvent`, `kb.SwitchEvents`;
  - `KeyboardKey.TravelMm / Down / Snapped`.
- **Sim-only ROS** (`KeyboardRos`, on the panel keyboard in the Warehouse; the real keyboard talks to the judges' computer, so nothing here is
  on the real rover):
  - `/sim/keyboard/key` String "<id> down|up";
  - `/sim/keyboard/typed` String;
  - `/sim/keyboard/clear` (sub) = empty the text, like the judges resetting the display.
  - For rewards and scoring while developing typing autonomy.

**Test:** `<player> -batchmode --world Warehouse --rosbridge-url ws://192.0.2.1:9 --keyboard-test <dir>`.
- Add `-nographics` to skip the pictures. Builds with only Warehouse.unity work too.
- For every keyboard it types "Hello URC" + "xx" + Backspace through physics (checks `Typed`, and that a loose board doesn't move), a firm
  gripper-like spacebar push, and a quasi-static force sweep on J (`force_curve_<n>.csv`).
- **Checks:** the tactile peak within 15 % of the spec, bottoms out at the spec travel, contact reopens.
- **Writes:** `keyboard_<n>.wav` (0.5 m mic), `events.csv`, pictures (front, close, side, arrows, backlight off, wide).
- **Results 2026-11-30, PASS:**
  - panel keyboard: click at 57.4 gf;
  - bench keyboard: 52.7 gf (the cap's and finger's weight help: right);
  - 3.70 mm at full force.
- **ArUco check:** OpenCV detects all four panel tags (ids 1-4) in the straight-on picture, 33-36 px tags at 0.5 m. None at 1.3 m.

### Shotgun bug: KEEP IT (happy accident)

Shoot a keyboard with the astronaut's shotgun and it **freaks out, then rebuilds itself**. The team found it 2026-11-30 and wants it kept,
just for fun. **Don't fix it**, and check it still happens after changing anything below.

**Probable cause** (not investigated; a guess from the numbers):
- **Huge kick:** each pellet hands over 1.2 N·s (`ShotgunItem.pelletImpulse`). That's ~460 m/s for a 2.6 g keycap, against a joint that
  allows 3.7 mm of travel and locks everything else.
- **Snapping back:** the joint's projection (`PositionAndRotation`, 0.2 mm) and the half-travel limit contact distance yank each key back
  into its slot.
- **Slow reassembly:** keys knocked into each other or into the case are pushed out at no more than `maxDepenetrationVelocity` 0.05 m/s,
  which looks like the keyboard putting itself back together.

**Settings that probably make it happen** (change with care; if one of them changes, shoot a keyboard to check):
- `KeyboardKey.Init`: the key mass, solver iterations, projection, `maxDepenetrationVelocity`, the limit's `contactDistance`;
- `ShotgunItem.pelletImpulse`.

## Warehouse world (`Scenes/Warehouse.unity`)

**Layout:** steel portal-frame warehouse, 40 x 28 m, 9 m to the eaves:
- **Shell:** concrete slab floor (generated 4 m slab texture with saw-cut joints; Asphalt PhysicMaterial for the tyres), corrugated cladding,
  skylights.
- **Lights:** six high-bay lamps (spot lights; shadows from the two over the props), trilight ambient, a realtime reflection probe on awake
  (no sky indoors).
- **Rest of the room:** pallet racking with a placard per future prop (lander parts, cache, toolboxes, delivery objects, locks/hose, hammer),
  pallets, a tool chest, roll-up doors.

**Props:**
- **Workbench:** a loose K552.
- **Keyboard panel** from the rules' figure: K552 mounted vertically, centre 0.8 m, facing south, with 2 cm 4x4_50 tags ids 1 (top-left),
  2 (bottom-left), 3 (bottom-right), 4 (top-right) diagonally off its corners.
  - **Tag size:** in the figure the tags are white squares as big as ~2 cm at the keyboard's scale, with the same 1-cell border as the AR
    posts, so 2 cm = the whole printed square.
  - **Placement:** the panel itself is our guess at a lander mounting.
- **Rover:** chassis_2026 parked 3.4 m in front of the panel, inside a yellow ROVER TEST AREA. Mount the arm with ROVER AND WORLD >
  CONFIGURATION > ARM.
- **Astronaut** by the bench (Tab).
- **Camera:** spectator camera (FreeFlyCamera).

**Building it:** `SimFlake > World Generation > Build Warehouse` or `-executeMethod SimFlake.EditorTools.WarehouseBuilder.BuildFromCommandLine`
(~20 s). It runs `PropsSetup.EnsureKeyboard` and sets Build Settings (Warehouse is in `TitleScreenBuilder.Worlds`, after SoilYard).
Positions are the constants at the top.

## Not done / next

- The **e-paper display** (4.3", 800x600, linked with the keyboard; judges reset it). Typed text is already in `KeyboardProp.Typed`.
- No lander yet: the panel is a stand-in.
- Keys are pressed by contact or `Press`. Nobody has tried the arm on them yet: whether the gripper can press one 19 mm key without its
  neighbours is untested (a pointer tool on the end effector may be needed).
- Keycaps can't be pulled off. There are no switch LEDs glowing on the plate, and no per-key RGB.
- Each keyboard has ~87 awake rigid bodies (sleeping doesn't happen while the springs push). Fine for two keyboards; watch F7 if there are many.
- Sound efficiencies are uncalibrated; spring ping and stabiliser rattle are guesses.
- Sound round 1 (team, 2026-11-30): "blues would be more clacky".
  - Bottom-out efficiency 6e-6 -> 2e-5, top-out 6e-6 -> 2.5e-5.
  - Stem modes 2.7 / 5.2 kHz (1.2 / 0.6 ms) -> 2.4 / 4.8 kHz (1.8 / 0.9 ms).
  - Keycap cavity gain 0.7 -> 0.9, decays +1 ms.
  - Measured (`--keyboard-test`, mic 0.5 m):
    - bottom-outs 68-69 -> 73 dB peak;
    - top-outs 69 -> 73-74 dB;
    - clicks unchanged (73-74 dB);
    - typing centroid 2.5 -> 2.05 kHz; share of energy at 1-2 kHz 24 -> 37 %.
  - Now the clacks are as loud as the clicks.
