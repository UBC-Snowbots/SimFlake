# Props: interactable course objects (keyboard, e-paper display, rock pick hammer) and the Warehouse world

The URC course objects being recreated (list: `claude/urc-interactables.md`). Each prop builds its meshes and textures in code at run
time; the prefab only holds settings. Physics is real: keys and (later) buttons are rigid bodies a gripper pushes, and their sound comes
from the same events. Written 2026-11-30, when the keyboard was built; the rock pick hammer and the e-paper display were added the same day.

## Files

| File | What |
|---|---|
| `Scripts/Props/IPressable.cs` | Interface for anything a finger presses (`Press(force, fingerMass)` every step, `ReleasePress()`). Keys now; lander buttons and switches later |
| `Scripts/Props/ArucoTag.cs` | A printed 4x4_50 tag (white square incl. border, lit matte paper, faces local +y, image top = +z). `size` = whole printed square |
| `Scripts/Props/Keyboard/KeyboardProp.cs` | The keyboard: builds case, plate, switch housings, keycaps, logo panel, lock lights, cable; typed text; events |
| `Scripts/Props/Keyboard/KeyboardKey.cs` | One key: Rigidbody + ConfigurableJoint + the switch's force curve; switch events |
| `Scripts/Props/Keyboard/KeySwitchSpec.cs` | ScriptableObject: force curve, travel points, masses, acoustics. Defaults = Outemu Blue |
| `Scripts/Props/Keyboard/KeyboardLayout.cs` | K552 layout (87-key ANSI TKL): positions, legends, Fn legends, typed characters |
| `Scripts/Props/Keyboard/KeyLegends.cs` | Blocky stroke font (lowercase too, for displays) + legend atlas rasteriser (albedo + backlight emission maps); `RasterText` for pixel buffers |
| `Scripts/Props/Keyboard/KeyboardMeshes.cs` | Procedural meshes: OEM keycap, switch housing, stabiliser, case, box, tube |
| `Scripts/Props/Keyboard/KeyboardRos.cs` | Optional sim-only topics (below) |
| `Scripts/Audio/KeyboardSound.cs` | The keyboard's sound (part PROPS) |
| `Scripts/Tools/PropPoke.cs` | LMB presses keys (mouse / astronaut hand) |
| `Scripts/Tools/KeyboardTestRunner.cs` | `--keyboard-test` (also checks a display linked to a keyboard) |
| `Scripts/Props/EPaper/EPaperSpec.cs` | ScriptableObject: one display module's panel geometry, optics, refresh timings. Defaults = Waveshare 4.2" |
| `Scripts/Props/EPaper/EPaperDisplay.cs` | The display: builds board, glass, film, pixels, IC, flex cable; shows a keyboard's typed text; refresh phases, ghosting; touches |
| `Scripts/Props/PropGeometry.cs` | Shared: lofted superellipse solids (`Loft`), exact mass / centre of mass / inertia of closed meshes (`MassProps`, `Apply` to a Rigidbody) |
| `Scripts/Props/Hammer/RockPickHammer.cs` | The rock pick hammer: shape tables, meshes, hulls, mass from the shape, contacts (impacts, scraping, `Lifted`), modes |
| `Scripts/Props/Hammer/HammerRos.cs` | Optional sim-only topics `/sim/hammer/pose`, `/sim/hammer/lifted` |
| `Scripts/Audio/HammerSound.cs` | The hammer's sound (part PROPS) |
| `Scripts/Tools/HammerTestRunner.cs` | `--hammer-test` |
| `tools/props/hammer_modes.py` | Mass check and vibration modes (beam FE) of the hammer's shape; prints the `DefaultModes` table |
| `Scripts/Editor/PropsSetup.cs` | Spec assets (created once, never overwritten), material templates, `Prefabs/Props/Keyboard/Keyboard_K552.prefab`, `Prefabs/Props/EPaper/EPaper_Waveshare42.prefab` (+ `.asset` spec), `Prefabs/Props/Hammer/RockPick_KEILEOHO.prefab` |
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

## The launch-key e-paper display (Waveshare 4.2", rule 1.d.ii)

**Which display, and how sure we are** (details and sources: `urc-interactables.md` E7):
- The rules link Amazon ASIN B074NR1SW2 with no name. Every Amazon marketplace listing for it in search results is the **Waveshare 4.2inch
  e-Paper Module** (400x300, black/white, SPI). amazon.com itself returned 503 to us.
- **Not settled:** the Q&A says "the same 4.3\" e-paper display (linked in rules)". The user is asking on the team Discord (2026-11-30).
  Another display = a new `EPaperSpec` asset (and maybe a board layout), not new code.
- **Numbers from the Waveshare 4.2" specification PDF** (rev. 2020; mechanical table, drawing p.5, optics §9) and the product page / wiki:
  - glass 91.0 x 77.0 x 1.18 mm; active area 84.8 x 63.6 (0.212 mm pixels), 3.1 mm from three edges, 10.3 mm from the driver-IC edge
    where the flex cable leaves; e-ink film 86.8 x 69.0; driver board 103.0 x 78.5;
  - white reflectance 35 % typ. (30 min), contrast ratio ≥ 8 (we use 10: **estimate**), antiglare hard-coated front;
  - full refresh 5 s, fast 1.5 s (V2 boards only; off), partial 0.4 s (footnote: ~0.3 s). Waveshare and Good Display both say to do a full
    refresh after several partial ones (ghosting).
- **Estimates:** board thickness 1.6 mm and colour (dark), glass centred on the board, mounting holes 3 mm in from the corners, 5 mm standoffs,
  IC / RTV / flex sizes, the number of flashes in a full refresh (2 black/white pairs), ghosting (5 % of the range per partial change),
  smoothness 0.3.
- **Unknown, so guessed:** what the judges' software draws (font, size, layout), how it refreshes, where the display is mounted. The sim draws
  the typed text 1-bit in our stroke font, cap height 36 px (7.6 mm), from the top-left, wrapping and scrolling; all fields on the component.

**How it works** (`EPaperDisplay`):
- **Pixels:** a 400x300 state buffer (0 = dark, 1 = white) shown through a texture. Reflectance maps to sRGB albedo, so it looks grey like real
  e-paper next to white paper.
- **What it shows:** `keyboard`'s `Typed` (event `TypedChanged`). `KeyboardProp.ClearTyped()` (and `/sim/keyboard/clear`, the judges' reset)
  fires the new `Cleared` event: a **full refresh** to blank. Typing uses `typingRefresh` (Partial). `Show(text)` / `ResetDisplay()` drive it
  without a keyboard.
- **The controller is busy while it refreshes** (`Busy`): newer text waits and the latest wins (fast typing skips frames). `fullEvery` = force
  a full refresh after n partial ones (0 = never; what the judges do is unknown).
- **Refresh phases:** full = inverted old image, (black, white) x 2, new image; fast = inverted old, new; partial = only the changed pixels, to
  the new image less the ghost. Pixels approach each phase's target exponentially (98 % by its end), so a camera catches the flash.
  `RefreshDone` (mode, text, seconds), `ShownText`, `Refreshes`, `DarkPixels`, `MeanState()`.
- **Touches** ("Please don't touch the screen: It is delicate and rovers are not!", Q&A Equip Q2): one box collider over the module; any
  rigid body or articulation touching it counts (`Touches`, `LastToucher`, `Touched` event, a warning in the log). The impulse is often 0
  (CCD contacts report a step early). Nothing breaks.

**Test** (part of `--keyboard-test`, for a keyboard with a linked display). Results 2026-11-30, PASS:
- typed "Hello URCx" reaches the panel (a 5.0 s full refresh from the test's reset, then one 0.41 s partial: the controller was busy for the
  rest), 3139 dark pixels;
- reset: full refresh 5.19 s measured (spec 5), flashes (panel mean 0..1), blank and ghost-free after;
- partial 'A': 0.42 s; back to blank leaves a ghost (mean 0.99981);
- a 50 g ball thrown at it: 1 touch.
- Pictures `epaper_*.jpg`: close, oblique, mid-flash, and 640x480 / 42° vertical views from 0.5 m (legible) and 3.4 m (the rover's parking
  spot: not legible).

## The rock pick hammer (KEILEOHO 32 oz, rules 1.e.viii Fetch / 1.e.x Give)

**What it is, and where each number came from:**
- **Model:** the rules link Amazon B08C5D2FHD. Search results name it the **KEILEOHO 32 oz Rock Pick Hammer**: one-piece drop-forged
  steel, 11.8 in (300 mm) long, 6.7 x 0.98 in (170 x 25 mm) head, ~0.91 kg, square flat face and a pointed pick, shock-reduction grip.
  Amazon.de shows the same ASIN as YeVhear with a rubber handle. Amazon blocks bots, so the listing wasn't read. It's a rock pick, **not a
  claw hammer** (the user asked for "claw hammer"; checked and built the rules' one).
- **Shape (estimates that match those numbers):** tables of superellipse sections in `RockPickHammer` (mm):
  - head along x through the eye: face at -55 (26 x 23 mm, chamfered), eye 27 x 23, the pick tapering and dropping 8.5 mm to a point at +115;
  - shank 17 x 10 mm from the grip to 235, the neck flaring into the head from 235 to 272.5;
  - TPR grip 0-135 mm (34 x 25 at the flared butt), over a steel tang.
  `tools/props/hammer_modes.py` has a copy of the tables: change both.
- **Mass from the shape** (`PropGeometry.MassProps`, steel 7850, TPR 1150 kg/m³): **0.885 kg** (listing 0.907, -2.4 %). Centre of mass
  230 mm up the handle (2.8 mm toward the pick). Principal inertia 64 / 7.4 / 71 kg cm². The Rigidbody gets these, not Unity's from colliders.
- **Look:** brushed steel (metallic 0.9, smoothness 0.62); grip black with a yellow band. **The grip colours aren't confirmed**:
  generic 32 oz picks come black/yellow or blue/black. They're fields on the prefab.

**Physics:**
- **Colliders:** six convex hulls (head face, head pick, shank, neck, grip butt, grip top), steel 0.5 / 0.4 friction and 0.2 bounce,
  grip 0.9 / 0.8 and 0.3 (handbook ranges, estimates). `ContinuousDynamic`, max angular velocity 100 rad/s (project default 7).
- **Hulls are kept to ≤ 32 vertices** (8 points round a section, ≤ 4 sections each). **Why:** PhysX finds a bigger hull's support point
  by hill climbing, which stalls on near-coplanar points. With 12 x 8 points the contacts met the head up to 12 mm short of its end
  and the grip's butt sank 6.2 mm into the floor (ComputePenetration and ClosestPoint agreed; raycasts saw the full hull, so it
  looked fine in the editor). Contacts still round sharp edges by ~3 mm (the contact margin).
- **Shank and neck are separate hulls.** One hull over both made the shank ~6 mm fatter a side, so a gripper closed on air.
- **Impacts** (`RockPickHammer.Impacts`): a contact pair's impulse jumping above 3 x the weight's impulse per step and to twice the step before.
  It isn't `OnCollisionEnter`: with speculative / CCD contacts that fires a step before the touch, with no impulse.
  - Energy = what the impact takes out: normal impulse Jn = m_eff v (1 + e), loss ½ m_eff v² (1 - e²), where e is PhysX's averaged
    bounciness above the 2 m/s bounce threshold and m_eff = 1 / (1/m + (r x n)·I⁻¹(r x n)).
  - Clamped to the kinetic energy it had: landing on the head while the grip already pivots on the ground, the free-body m_eff is too small.
- **Scraping:** sliding contacts give friction power μ N v (μ averaged like PhysX).
- **Lifted** (Fetch's criterion): touching only rover / arm parts (any ArticulationBody) for 0.25 s. `OnGround`, `TouchingRover` too.
  A sleeping body reports no contacts, so it keeps the last ones.
- **Built under one child** (`Generated (RockPickHammer)`), so `Instantiate` of a built hammer rebuilds instead of doubling.

**Sound** (`HammerSound`, part PROPS):
- **Modes:** the hammer's own free-free bending modes, from a beam FE of the shape (`tools/props/hammer_modes.py`: planar frame for
  in-plane modes, grillage with Saint-Venant torsion for out-of-plane).
  - Handle modes 309-3520 Hz damped fast by the grip; head modes 1497 Hz (50 ms) and 4.4-4.6 kHz.
  - Decays come from loss factors: steel 2e-4, ground contact 4e-3, grip 0.06 x the mode's kinetic energy in the grip. **Estimates.**
- **Which modes ring:** the mode's motion where it was hit (head / shank / grip) x the spectrum of a half-sine force pulse of the
  **Hertz contact time** x radiation efficiency (ka)²/(1+(ka)²).
  - Contact times: steel on concrete/rock 0.35 ms (it clangs at 1.5 kHz); steel on soil 4.2 ms and the grip 4.6 ms (they only thud).
  - Plus the floor's / ground's own thud (260 Hz / 120 Hz).
- **Efficiencies** (fields, estimates): ring 0.01, thud 1e-4, scrape 2e-3. A head striking concrete radiates ~2.3e-4 of the impact.
  The ISO tapping machine radiates ~1.5-5e-4 in all.
- **Measured** (`--hammer-test`, scaled to 1 m), 1 m drops:
  - Warehouse concrete: 109-112 dB peak. Energy in 0.6-2 kHz, centroid ~1.5 kHz, -20 dB in 60-75 ms.
  - URC soil: ~100 dB (thud).
  - The grip landing: ~96 dB. Dragging at 0.3 m/s: ~1.1 W of friction.
- **Not calibrated:** drop the real hammer from 1 m onto concrete with a phone 1 m away and compare the level and the ring (1.5 kHz?).

**Ground truth (sim only)** (`HammerRos`, on the Warehouse floor hammer and the URC site one, so one per scene):
- `/sim/hammer/pose`: geometry_msgs/PoseStamped at 10 Hz, frame `sim_world` (ENU, scene origin, 1 m units). Position = the centre of mass;
  orientation x = handle toward the head, y = toward the pick, z = out of the side.
- `/sim/hammer/lifted`: std_msgs/Bool, on every change and at 1 Hz.
- Checked against a real rosbridge (domain 199): 9.8 Hz, the pose matched where it lies.

**Test:** `<player> -batchmode --world Warehouse --rosbridge-url ws://192.0.2.1:9 --hammer-test <dir>`. `--world UrcAutonomySite` works too:
on terrain it tests 2 m east of the site's hammer. Add `-nographics` to skip the pictures.
- **Checks:**
  - mass within 5 % of the listing, centre of mass 200-260 mm;
  - contacts see every hull (≤ 3.5 mm at sharp edges);
  - every placed hammer rests, not lifted; a copy rebuilds once;
  - lying: sinks < 2 mm;
  - drops from 1 m (flat, head first, tumbling): rest within 3 s, < 5 mm into the ground under them, first impact ≤ m g h;
  - drag: break-away and sliding μ between steel's and grip's average with the ground's material;
  - Lifted on an immovable ArticulationBody tray and not after it's gone;
  - pinch: two 40 N pads (friction 1.0) on the straight shank, their top edge at the centre of mass, lift it 20 cm (on a flat slab).
- **Writes:** `hammer.wav` (full scale 10 Pa = 114 dB), `impacts.csv` (with each impact's wav sample), pictures.
- **Results 2026-11-30, PASS in both worlds:**
  - Warehouse: rests 2° from flat; drops ≤ 0.7 mm deep; μ 0.64 break-away / 0.58 sliding; pinch slip 1.8 mm, pivot 3.5°.
  - URC site: ≤ 1.3 mm into the terrain; μ 0.63 / 0.52 on CustomDirt; pinch slip 0.06 mm.
- **Grasp finding:** pads over the neck's flare (just above the centre of mass) wedge on it and the hammer pivots ~30° about the pinch.
  On the straight shank below the centre of mass it holds level.

## Warehouse world (`Scenes/Warehouse.unity`)

**Layout:** steel portal-frame warehouse, 40 x 28 m, 9 m to the eaves:
- **Shell:** concrete slab floor (generated 4 m slab texture with saw-cut joints; Asphalt PhysicMaterial for the tyres), corrugated cladding,
  skylights.
- **Lights:** six high-bay lamps (spot lights; shadows from the two over the props), trilight ambient, a realtime reflection probe on awake
  (no sky indoors).
- **Rest of the room:** pallet racking with a placard per future prop (lander parts, cache, toolboxes, delivery objects, locks/hose; the
  hammer's bay has one on its lower shelf),
  pallets, a tool chest, roll-up doors.

**Props:**
- **Workbench:** a loose K552.
- **Keyboard panel** from the rules' figure: K552 mounted vertically, centre 0.8 m, facing south, with 2 cm 4x4_50 tags ids 1 (top-left),
  2 (bottom-left), 3 (bottom-right), 4 (top-right) diagonally off its corners.
  - **Tag size:** in the figure the tags are white squares as big as ~2 cm at the keyboard's scale, with the same 1-cell border as the AR
    posts, so 2 cm = the whole printed square.
  - **Placement:** the panel itself is our guess at a lander mounting.
- **Launch-key display:** the Waveshare 4.2" e-paper (landscape) 2 cm above the top tags, linked to the panel keyboard. The panel is now
  0.32 m tall (0.115 below the keyboard's centre, 0.205 above). The layout is our guess.
- **Rover:** chassis_2026 parked 3.4 m in front of the panel, inside a yellow ROVER TEST AREA. Mount the arm with ROVER AND WORLD >
  CONFIGURATION > ARM.
- **Rock pick hammer** lying on the floor of the rover test area at (1.4, 4.8), handle at 35°, with a floor label and `/sim/hammer/*`
  (`HammerAt`, `HammerYaw`). It's about 2 m ahead-left of the rover, clear of the panel.
- **Astronaut** by the bench (Tab).
- **Camera:** spectator camera (FreeFlyCamera).

**Building it:** `SimFlake > World Generation > Build Warehouse` or `-executeMethod SimFlake.EditorTools.WarehouseBuilder.BuildFromCommandLine`
(~20 s). It runs `PropsSetup.EnsureKeyboard` and sets Build Settings (Warehouse is in `TitleScreenBuilder.Worlds`, after SoilYard).
Positions are the constants at the top.

## Not done / next

- **Hammer:**
  - **The arm has never picked it up.** `arm.md` measured the fingers closing to ~57 mm (EE at +122°). The shank is 17-19 mm wide and
    the head 23 mm, so if that's the gripper's limit it can't pinch the hammer. The URDF's finger joints have 93.5 mm of travel each:
    check how far they really close (`tools/arm_test.sh`) before designing the Fetch grasp. Otherwise scoop or hook it.
  - The astronaut can pick it up with E (`Actors/HammerItem.cs`; what it does and its test, `--hammer-item-shots`, are in the code).
  - The URC site hammer only sits on PhysX terrain: it doesn't sink into the soil model or leave a print.
  - The sound is uncalibrated (see above).
  - The grip colour isn't confirmed.

- **E-paper display:**
  - Model to confirm (4.2" link vs "4.3"" in the Q&A; the user is asking the team). Its layout, font and refresh policy are guesses.
  - No glass breakage, no temperature effect on refresh times (the panel is rated 0-50 °C; Utah sun could exceed that).
  - **Existing Warehouse bug seen in its pictures:** the builder's TextMesh labels (rack placards) draw through solid geometry (the built-in font
    material), so they show up over the panel in camera images. Worth fixing before using Warehouse images for vision work.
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
