# URC 2027 interactables: what the rules ask the rover to touch, read or find

To-do list for recreating the URC 2027 course objects in the sim. Every object, sign, marker or fixture the rover (or drone) has
to interact with is listed by mission. For each one: what the rules and the Q&A actually say, how much detail that is, and
what the sim has today. Built so far: the keyboard (E6), the e-paper display (E7), the rock pick hammer (A3), the locks and key (E8),
and placeholders for the lander (E1), the valve (E10) and the buttons, switches and knobs (E11).

How the rules themselves are summarised (scoring, astronaut tasks, what UrcAutonomySite models): `claude/urc-rules.md`.

## Sources (read 2026-11-30)

- **Rules PDF**: "University Rover Challenge Rules 2027", same file as the one read on 2026-11-27 (sha256 `356549544e86…678d`,
  where to download it: `urc-rules.md`). Rule numbers below are the PDF's.
- **Figures in the PDF**: decoded with OpenCV `DICT_4X4_50`. The tag IDs given below come from that decoding; the rule text
  doesn't state them.
- **URC 2027 Q&A**: <https://urc.marssociety.org/home/requirements-guidelines/qa>. The PDF preamble says it counts as rules.
  The last update logged on the page is 2026-11-12 (Autonomy Q33). Below, "Q&A Equip Q2" means the Equipment section, question 2.
  The Q&A entries are paraphrased here; read the page for the exact wording.
- **Product links in the PDF** (keyboard, display, hammer, hose; the display was later identified by its ASIN too, see E7): Amazon returned 503 and Lowe's returned 403 to automated
  fetches, so their specs are **not confirmed** (the hammer was later identified by its ASIN in search results, see A3). Someone needs to open them in a browser. Where the product is identified below,
  that comes from the model number or from the Q&A.

**Detail levels** used in the tables:
- **Exact**: a specific product, dimensions or tag IDs. It can be modelled to match.
- **Partial**: some numbers or a clear mechanism, but no shape or size. It needs reasonable guesses.
- **Vague**: only a category ("buttons", "signs"). It has to be invented; the sim should offer variety.

## Equipment Servicing (1.d): the lander

The lander is up to **100 m** away across relatively flat terrain. Everything to interact with is between the **ground and 1.5 m**
high. The mission lasts 30 minutes and the tasks can be done in any order (1.d.i-ii). The Q&A adds:
- Every task is designed to be doable by **an astronaut with one gloved hand** (Equip Q1). This is the only design criterion
  given, and it's useful for sizing handles, knobs and switches.
- No drone is allowed in this mission (Rover Q9).
- In manual control, touching the keyboard is penalised. The **screen must never be touched**. The lander's metal frame around
  them may be touched (Equip Q2).
- For tasks with poor visual feedback, teams may ask the judge to confirm that a task is done, but not for its score. Which tasks
  qualify is decided just before the competition (Equip Q5).

| # | Interactable | Rule | What we're told | Detail | In the sim |
|---|---|---|---|---|---|
| E1 | **Mock lander** (the structure everything mounts on) | 1.d.i | A "mock-up lander". Interaction height is 0-1.5 m. It has a drawer, a hinged panel, a vertically mounted keyboard, locks, a hose inlet, a valve, buttons, switches and knobs. There are no dimensions, layout or photos in the rules; a photo of the 2025 one is described in `claude/servicing.md`. | Vague | **Placeholder** (2026-11-30): `LanderBuilder`, a 1.2 x 0.6 x 1.5 m extrusion frame with a front sheet in the Warehouse carrying the keyboard panel, the locks, the valve and the controls; our layout (`claude/props.md`); since 2026-12-07 also out on the SERVICING course, 90 m south of the autonomy C2 (`claude/servicing.md`) |
| E2 | **Sample tube** | 1.d.ii | "Test tube sized". Pick it up, insert it into the cache container, close the lid and turn the lock. | Partial (size only by comparison) | **Built** (2026-12-12): `SampleTube`, 16 x 100 mm (`claude/servicing.md`) |
| E3 | **Cache container** (lid + lock + handle) | 1.d.ii | Handle **≥10 cm long and ≤5 cm in diameter**, mass **<5 kg**. It has a lid and a lock that turns. Carry it to the lander. | Partial (handle and mass given, body not) | **Built, PLACEHOLDER shape** (2026-12-12): `CacheContainer`, lid, quarter-turn lock, rules' handle (`claude/servicing.md`) |
| E4 | **Drawer** on the lander | 1.d.ii | Open it, put the cache into a **tight-fitting** space, close it. | Vague (no size, slide direction or handle) | **Built** (2026-12-12): `LanderDrawer`, sized from a photo of the 2025 lander, with a nest for the cache (`claude/servicing.md`) |
| E5 | **Latched hinged panel** | 1.d.ii | Undo the latch and open the panel. The latch type isn't given. | Vague | **Built** (2026-12-12): `LatchedPanel`, L-handle quarter-turn latch as in the photo (`claude/servicing.md`) |
| E6 | **Keyboard** (autonomous typing) | 1.d.ii, Q&A Equip Q2, Q3, Q6 | **Redragon K552** (87-key tenkeyless, linked in the PDF), **mounted vertically**. **2 x 2 cm ArUco 4x4_50** tags by the corners. From the figure: **id 1 top-left, 2 bottom-left, 3 bottom-right, 4 top-right**. The launch key is 3-6 letters, given before the mission. Backspace may be used for corrections. Keys don't auto-repeat when held, but do repeat if released and pressed again. Score = the best attempt, with no penalty for aborting. Same keyboard as in earlier years. | **Exact** (product and tags) | **Built** (2026-11-30): `KeyboardProp`, physical keys with the Outemu Blue curve and sound; the panel with tags 1-4 in the Warehouse (`claude/props.md`) |
| E7 | **Launch-key display** | 1.d.ii, Q&A Equip Q2, Q3 | The PDF links Amazon ASIN **B074NR1SW2** (bare link, no name). Every Amazon marketplace listing for that ASIN in search results (2026-11-30; amazon.com itself returned 503) names it the **Waveshare 4.2" e-Paper Module**: 400x300, black/white (4 grey), SPI, no backlight. Waveshare product page: outline 103.0 x 78.5 mm, active area 84.8 x 63.6 mm, full refresh 5 s, fast refresh 1.5 s (V2 only), partial ~0.3-0.4 s, >170° viewing angle. **Conflict:** the Q&A (Equip Q3, and the 2025/2026 Q&A) says "the same 4.3\" e-paper display (linked in rules)"; Waveshare's 4.3" is a different, UART 800x600 module, so 4.3 is probably a slip for 4.2. Not given anywhere: what it shows (font, size, layout), its orientation or mounting, the board revision. Judges reset it between attempts. It must not be touched ("It is delicate and rovers are not!"). The rules' figure shows only the keyboard, not the display. | Exact-ish (product from the ASIN; content and mounting unknown) | **Built** (2026-11-30): `EPaperDisplay` with the Waveshare 4.2" spec, above the panel keyboard in the Warehouse, showing what's typed (`claude/props.md`). Model still to confirm with the team |
| E8 | **Tubular pin tumbler locks (2) + key** | 1.d.ii | Take the key out of one panel-mounted lock, insert it into the other, turn it. **1 x 1 cm ArUco** tags on the key and by the corners of the keyhole, "similar to" the figure. In the figure, the keyhole corners use **ids 1-4** in the same layout as the keyboard, and the key carries **ids 5 and 6**: the figure looks like one key from both sides (the second image is the first mirrored, nib on top in both), so we put 5 on one face and 6 on the other (to confirm). | Partial (tags given, the lock and panel geometry not) | **Built** (2026-11-30): `TubularLock` x2 + `TubularKey` on the placeholder lander (`claude/props.md`): standard 7-pin key (9.53 mm barrel), tags 1-4 per lock, 5 / 6 on the key's two faces; pins, capture, 90° turn. Lock face, depth, forces are estimates |
| E9 | **Fuel hose with cam-lock fitting** | 1.d.ii | Connect a hose from a **fuel tank** to the lander. **1.5" cam-lock** fitting, push-on, with the internal gasket cut to half thickness. "A hose" links to a DEWALT polyester hose at Lowe's (page blocked): kit DXWP69646, 1-1/2 in x 25 ft, white lay-flat, black polypropylene type C / E / F fittings. The cam-lock type (A/B/C/D…), the tank and where the hose starts aren't given. | Partial | **Built** (2026-12-12): the link is the DEWALT DXWP69646 kit; `FuelHose`, `CamLock` (type C coupler), `FuelInlet` (`claude/servicing.md`) |
| E10 | **¼-turn lever valve** | 1.d.ii | "Turn a ¼-turn lever valve handle." There's no size, orientation or torque. | Vague (mechanism only) | **Placeholder** (2026-11-30): `RotaryControl` (Lever) on a 3/4 in pipe, breakaway 2.5 N m (estimate) |
| E11 | **Buttons, switches, knobs** | 1.d.ii | "Push buttons, flip switches, turn knobs." Nothing more. | Vague | **Placeholders** (2026-11-30): 3 `PushButton` (22 mm industrial), 3 `ToggleSwitch`, a 3-position selector and a 300° knob (`RotaryControl`) |

What the arm already offers for these: `ArmController` (stepper model, gripper squeeze, breakage) and the arm camera, see
`claude/arm.md`. The typing and key tasks also need ArUco textures at 1-2 cm, so check that the camera resolution can resolve them.

## Delivery (1.c): objects, boxes, signs

This is a staged course, up to **1 km** from the start gate, over sand, gravel, boulders, drops and steep loose slopes. Later tasks
are beyond radio line of sight. Total time is 30-60 minutes, and teams must reach a minimum score in Stage 1 before Stage 2.
A drone may help; a mini-rover may not. **A script describing the stages and tasks will be published before the competition**
(1.c.i). It isn't out yet, and it's the source to wait for. Pickup and delivery points come as approximate GNSS coordinates (1.c.iv).
The Q&A adds nothing about the objects themselves (Delivery Q1 only says to expect terrain up to vertical faces and to watch videos
of earlier years).

| # | Interactable | Rule | What we're told | Detail | In the sim |
|---|---|---|---|---|---|
| D1 | **Boxes with hinged lids** ("such as toolboxes") | 1.c.iii | Open them. Nothing on the size, latch or what's inside. | Vague | Nothing |
| D2 | **Objects to pick up and deliver** | 1.c.iii | Various sizes, shapes and weights: **small hand tools or instruments, rocks, supply containers**. **≤5 kg, smaller than 40 x 40 x 40 cm**, each with a **graspable feature ≤7.5 cm in diameter**, ranging "from a handle to natural features". Not all of them suit a <5 kg drone (2.b.i). | Partial (envelope given, objects not) | The rock hammer (A3) is one example of the kind |
| D3 | **Signs carried by astronauts** | 1.c.iii-iv | The rover (or drone) reads them. They may say which object to deliver ("a small sign held by an astronaut"). The content and format aren't given. | Vague | `SignItem` (an ArUco board the playable astronaut can hold, `actors.md`) |
| D4 | **Signs placed in the field** | 1.c.iii | The same, but standing on the course. | Vague | Nothing |
| D5 | **Equipment in a large search area** | 1.c.iii | "Find a piece of equipment in a large search area." | Vague | Nothing |
| D6 | **Objects in an area with poor radio reception** | 1.c.iii | "Readily identifiable." | Vague | Nothing (the sim has no radio model either) |
| D7 | **Astronauts at delivery points** (recipients) | 1.c.i, iv | The rover delivers objects to astronauts in the field, and an astronaut there may show which object is wanted. | Vague | Playable astronaut (one per scene now) |

## Autonomy (1.e): astronaut assistance and route finding

The total time is 40 minutes. The Q&A for this mission is the most detailed (Autonomy Q1-33). A collision with the astronaut or the
AR posts costs nothing, but avoiding them is recommended (Auto Q1).

| # | Interactable | Rule | What we're told | Detail | In the sim |
|---|---|---|---|---|---|
| A1 | **AR posts** (route-finding targets) | 1.e.xii, Q&A Auto Q16, Q29 | **3 faces of 20 x 20 cm**, **0.5-1.5 m** off the ground, ArUco **4x4_50**, the same tag on all three faces, a 1-cell white border, **2.5 cm cells** (8 cells = 20 cm). From the figure: **Start = id 0, Post 1 = id 1, Post 2 = id 2**. The tags' GNSS coordinates are exact. The **1 m** stop distance is measured from the post to the **closest point of the rover**. One post is on a hill that can only be climbed from some directions; the other is behind the hill, out of the C2's radio line of sight. | **Exact** | `ArucoMarker_75cm` prefab (`TripleAruco`) with ids 1 and 2 at T1/T2. **To check:** face size and height against 20 cm / 0.5-1.5 m (the prefab name suggests 75 cm). The figure shows a **Start post with id 0**; the sim marks the mission start with a blue flag only. |
| A2 | **Astronaut** (a team member in an EVA suit) | 1.e.iv-xi, Q&A Auto Q5-15, Q24-28, Q33 | The suit covers **up to the neck, with long sleeves and long trousers** (Q12). Any helmet must come off easily. It has a **camera and microphone** monitored at C2; two-way links are allowed (Q5). The astronaut may wear electronics, including a commercial phone or tablet used with a **stylus, not a bare finger** (Q26, Q33), and may **not deploy anything** in the field (Q26). Commands come in the order **Follow, Stay, Fetch, Come, Give** (Q13), and each command may use a different method (Q7). Fetch and Come are given from **≥20 m** away (Q7). The astronaut stays in reasonable line of sight of C2 (Q28). | **Exact** (behaviour) | Playable astronaut (`actors.md`): suit camera, command device item, sign item. No microphone, no scripted walk. |
| A3 | **Rock pick hammer** | 1.e.viii, x, Q&A Auto Q8, Q31 | Linked on Amazon (ASIN B08C5D2FHD). Search results (2026-11-30) name it the **KEILEOHO 32 oz Rock Pick Hammer**: one-piece forged steel, 11.8 in (300 mm), 6.7 x 0.98 in head, ~0.91 kg, square face + pointed pick, shock-reduction grip (listing not read: Amazon blocks bots). It lies **on the ground** in the immediate area (Q8). **Fetch = lifted off the ground**, after which it may be dragged or pushed. **Give = detached from the rover** (Q31). | Exact-ish (product identified, shape estimated to its numbers; grip colour unknown) | **Done 2026-11-30**: the `RockPick_KEILEOHO` prop (`claude/props.md`) at the URC site and in the Warehouse, with `/sim/hammer/pose` and `/sim/hammer/lifted`. Never picked up by the arm yet. |
| A4 | **Command methods** for Follow | 1.e.vi, Q&A Auto Q11, Q15, Q24, Q27 | A **device** carried by the astronaut (5 pts), a **sign** with any image (5 pts), a **spoken word**, picked up by microphone or sent over radio (10 pts, Q27), or a silent **beckoning gesture** (15 pts). Gestures are **arm, leg and torso only, no finger or facial gestures** (Q11). Quiet is needed only for the gesture (Q15). Any camera or cameras may be used to recognise the gesture (Q24). | **Exact** | Device and sign exist as hotbar items. The device isn't published on ROS. No voice, no gesture animation (the model has a Wave clip). |
| A5 | **Mission start point** | 1.e.xii | Flat, easy terrain; the GNSS position is given; teleoperation is allowed up to it. If the first attempt is aborted, the rover returns to the start area in front of the C2 (Q4). | Partial | Blue flag, `MissionStart` |
| A6 | **Drone landing pad** | 1.e.xiv, 2.b.iv | A designated pad. The drone starts there and must be back on it before the rover leaves the mission start for the targets. No size is given. | Vague | A 1.5 m orange disc |
| A7 | **Follow destination** | 1.e.vi, Q&A Auto Q14 | Given to the astronaut during set-up (judges show approximate locations). The rover must stop **within 3 m** of the astronaut. | Partial | Orange flag at `FollowTo` |

## Rover-side items the course or judges interact with

These aren't course objects, but the rules make the world (judges, runners, scoring) react to them, so a scoring sim needs them.

| # | Item | Rule | What we're told | Detail | In the sim |
|---|---|---|---|---|---|
| R1 | **LED indicator** on the back of the rover | 1.e.ii, Q&A Auto Q3, Q9, Q18 | Red = autonomous, blue = teleoperated, **flashing** green = arrived at a target. It must be visible in bright daylight; no spec is given and a sunshade is suggested (Q3). Flashing green is optional for Fetch, Stay and Give (Q9). For the target out of line of sight, the LED alone is enough (Q18). | Partial (behaviour exact, hardware free) | Nothing; there is no topic for it yet |
| R2 | **Red push-button e-stop** | 2.a.v | Readily visible and reachable on the outside of the rover. It must be a push button, and it cuts all power. | Partial | Nothing |
| R3 | **Science sample cache** (the team's own) | 1.b.vii | Sealed, doesn't spill when laid on its side or upside down, removable within 5 minutes, and judges must be able to open it. | Partial | Nothing |
| R4 | **Deployables**: radio repeaters, cameras, tools | 1.a.iii, 2.a.i, Q&A Auto Q19, Rover Q17 | Allowed (except a mini-rover in Delivery). They count toward mass and budget. Fibre tethers to deployed items are allowed; they must be collected within 10 minutes. | Vague | Nothing |

## Astrobiology (1.b): mostly ground, few objects

There are no placed objects. The rover picks sites itself within **0.5 km of the C2** and has 20-30 minutes on the course. The sim's
astrobiology task (its C2, the staked boundary, places worth a look, the NRCS soils): `claude/astrobiology.md`.

| # | Interactable | Rule | What we're told | Detail | In the sim |
|---|---|---|---|---|---|
| S1 | **Ground at the sample sites** | 1.b.ii, vi, Q&A Astro Q5, Q6, Q10 | Sites aren't marked; the soil is in situ, not on trays (Q5). Soil difficulty varies; there's **no caliche crust**, and the NRCS soil profile for the MDRS area is suggested (Q6). The sample is **≥5 g from ≥10 cm deep**: a rock, loose soil or anything in between. Samples may be taken at several depths, but the one tested for life must come from ≥10 cm (Q10). | Partial (depth and mass given) | Bekker soil with ruts and sinkage (`soil.md`); no digging, no layers, no sample to take out |
| S2 | **Site documentation targets** | 1.b.iii | Not objects, but the sim would need them for scoring: a panorama with cardinal directions and scale, a close-up with scale, and GNSS with elevation and accuracy. | Partial | Cameras and `/gps/fix` exist |

## Where more detail could come from

- **Delivery stage script** (1.c.i): published before the competition, not out yet. It's the only source that will name the
  actual Delivery objects.
- **Earlier years:** the Q&A says the keyboard and display are the same as in earlier years (Equip Q3), and tells teams to watch
  videos of earlier competitions (Delivery Q1). Photos and videos from URC 2023-2026, and other teams' write-ups, are the
  practical source for what the lander, the boxes and the delivery objects look like.
- **The four product links** in the PDF: open them by hand for exact dimensions (keyboard, display, hammer, hose).
- **The Q&A page** keeps being updated ("throughout the year"). Recheck it before building, especially for the lander.
