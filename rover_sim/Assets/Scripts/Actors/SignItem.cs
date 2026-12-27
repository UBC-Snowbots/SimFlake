using UnityEngine;
using TMPro;

/// <summary>
/// A sign on a handle (rule 1.e.vi, second way: "visual recognition of a sign carried by the astronaut", 5 points; signs
/// also appear in the Delivery Mission). Shows an ArUco 4x4_50 tag (the same textures as the AR posts,
/// Resources/Textures/Aruco). LMB raises / lowers it, RMB changes the tag id.
/// Lowered it hangs from the right fist at the side (the arm swings with the walk) and swings there like the pendulum it is. Raising
/// swings it forward and up (a little past upright, then settles); raised, the right fist holds the handle close under the board and
/// the left hand steadies the board's lower edge from below (these arms are too short for both fists on the handle in front of
/// the belly), board upright at chest height facing where the astronaut faces. It gives and sways with the steps, the wind of a turn and its own weight.
/// The tags are sheets on the board like a flip chart: changing the id pushes the front sheet up and over the top with the left hand, into a pocket on the back (a lowered sign
/// comes up for it). The hands never go through the board (checked by --item-shots).
/// </summary>
public class SignItem : ActorItem
{
    [Range(0, 49)] public int tagId = 0;
    [Tooltip("Board edge, m")]
    public float boardSize = 0.42f;
    [Tooltip("Tag edge including its one-cell white border, m (6 cells: 5 cm cells at 0.3 m)")]
    public float tagSize = 0.3f;

    public bool raised;

    Material tagMat;
    TextMeshPro backId;
    Transform worldBoard;
    static Texture2D icon;

    public override Texture2D Icon => icon != null ? icon : icon = MakeIcon((u, v) =>
    {
        bool handle = u > 0.46f && u < 0.54f && v < 0.35f;
        bool board = u > 0.14f && u < 0.86f && v > 0.3f && v < 0.95f;
        if (board)
        {
            // a little 4x4 pattern with a border
            float x = (u - 0.14f) / 0.72f, y = (v - 0.3f) / 0.65f;
            if (x < 0.12f || x > 0.88f || y < 0.12f || y > 0.88f) return new Color(0.95f, 0.95f, 0.95f);
            int cx = Mathf.Clamp((int)((x - 0.12f) / 0.76f * 6), 0, 5), cy = Mathf.Clamp((int)((y - 0.12f) / 0.76f * 6), 0, 5);
            bool edge = cx == 0 || cy == 0 || cx == 5 || cy == 5;
            bool bit = ((cx * 7 + cy * 3 + cx * cy) % 3) == 0;
            return edge || !bit ? new Color(0.05f, 0.05f, 0.05f) : new Color(0.95f, 0.95f, 0.95f);
        }
        if (handle) return new Color(0.55f, 0.4f, 0.25f);
        return Color.clear;
    });

    public override string Status => $"SIGN: <b>ARUCO 4x4_50 #{tagId}</b>  {(raised ? "<color=#7dff9e>RAISED</color>" : "LOWERED")}   [LMB] RAISE / LOWER   [RMB] NEXT ID";

    public override void Primary()
    {
        raised = !raised; showUntil = -1f;
        if (raised) swingVel -= 1.3f;       // wind-up: it goes back a little before it comes up
    }

    /// <summary>The tag id (the rover's cameras must read the same tag on every machine).</summary>
    public override int NetState { get => tagId; set { if (value != tagId) { tagId = Mathf.Clamp(value, 0, 49); StartFlip(0f); } } }
    public override void Secondary()
    {
        tagId = (tagId + 1) % 50;
        if (!raised) showUntil = Time.time + 1.75f;
        if (flipAt < 0) StartFlip(raised && swing > 0.8f ? 0.3f : 0.62f);      // the hand has to get to the corner first
    }

    protected override void OnSelectedChanged(bool s) { if (!s) { raised = false; showUntil = -1f; if (flipAt >= 0) EndFlip(); } }

    // ------------------------------------------------------------------ changing the tag: the front sheet goes over the top into the pocket on the back

    float showUntil = -1f;               // lowered: held up until then to change the sheet
    float flipAt = -1f; int shownTag = -1;
    const float FlipTime = 0.55f, LetGo = 0.6f;   // the hand goes along for the first part, then it runs on by itself
    void StartFlip(float wait) { flipAt = Time.time + wait; }

    /// <summary>0 = the old sheet still lies in front .. 1 = it is in the pocket.</summary>
    float FlipT => flipAt < 0 ? 0f : Mathf.Clamp01((Time.time - flipAt) / FlipTime);

    void EndFlip()
    {
        flipAt = -1f;
        shownTag = tagId;
        if (tagMat != null) ApplyTag(tagMat, shownTag);
        if (backId != null) backId.text = $"#{shownTag}";
        if (sheet != null) sheet.SetActive(false);
    }

    void UpdateFlip()
    {
        if (flipAt < 0 || sheet == null) return;
        if (Time.time < flipAt) return;
        if (!sheet.activeSelf)
        {
            ApplyTag(sheetMat, shownTag);        // the old one flies, the new one is under it
            shownTag = tagId; ApplyTag(tagMat, shownTag);
            sheet.SetActive(true);
        }
        float x = FlipT;
        if (x > 0.5f && backId != null) backId.text = $"#{shownTag}";
        BendSheet(x);
        if (x >= 1f) { if (shownTag != tagId) { StartFlip(0.05f); sheet.SetActive(false); } else EndFlip(); }
    }

    // The sheet lies on the front from the board's top edge down to the tag's lower edge; it is pushed up and over the edge and slides down the back
    // into the pocket there. Thin card: it hugs the edge, its free end stands off the board a little.
    const int SheetRows = 17;
    const float EdgeRound = 0.009f, Pocket = 0.085f;   // half the board and a bit; the pocket's upper edge below the board's
    GameObject sheet; Mesh sheetMesh; Material sheetMat; Vector3[] sheetV;
    float SheetLength => boardSize / 2 + tagSize / 2;
    float Travel(float x) => (SheetLength + Mathf.PI * EdgeRound + Pocket) * Mathf.SmoothStep(0, 1, Mathf.Pow(x, 0.85f));
    /// <summary>A point of the sheet d below the board's top edge (negative = already over it), in the board's frame.</summary>
    Vector3 OnSheet(float d, float off)
    {
        float top = boardSize / 2, over = Mathf.PI * EdgeRound;
        if (d > 0) return new Vector3(0, top - d, 0.0072f + off);
        if (d > -over) { float a = -d / EdgeRound; return new Vector3(0, top + Mathf.Sin(a) * EdgeRound, Mathf.Cos(a) * EdgeRound - 0.0015f + off); }
        return new Vector3(0, top - Mathf.Min(-d - over, Pocket), -0.0105f);
    }
    void BendSheet(float x)
    {
        float go = Travel(x), lift = 0.035f * Mathf.Sin(Mathf.PI * Mathf.Clamp01(x * 1.15f));
        for (int i = 0; i < SheetRows; i++)
        {
            float f = i / (SheetRows - 1f); Vector3 p = OnSheet(SheetLength * f - go, lift * f * f);
            for (int k = 0; k < 2; k++) sheetV[i * 2 + k] = sheetV[SheetRows * 2 + i * 2 + k] = p + Vector3.right * (k == 0 ? -tagSize / 2 : tagSize / 2);
        }
        sheetMesh.vertices = sheetV; sheetMesh.RecalculateNormals(); sheetMesh.RecalculateBounds();
    }

    void BuildSheet(Transform board)
    {
        sheet = new GameObject("sheet"); sheet.transform.SetParent(board, false);
        sheetMesh = new Mesh { name = "Sign sheet" }; sheetMesh.MarkDynamic();
        int n = SheetRows * 2; sheetV = new Vector3[n * 2]; var uv = new Vector2[n * 2]; var front = new int[(SheetRows - 1) * 6]; var back = new int[(SheetRows - 1) * 6];
        for (int i = 0; i < SheetRows; i++)
            for (int k = 0; k < 2; k++)
            {
                float down = SheetLength * i / (SheetRows - 1) - (boardSize - tagSize) / 2;       // below the tag's upper edge
                // the reader looks at +z: the picture's left is at +x (as the tag quad, turned round); above the tag only its white border
                uv[i * 2 + k] = uv[n + i * 2 + k] = new Vector2(k == 0 ? 0.998f : 0.002f, Mathf.Clamp(1f - down / tagSize, 0.002f, 0.998f));
            }
        for (int i = 0; i < SheetRows - 1; i++)
        {
            int a = i * 2, b = a + 1, c = a + 2, d = a + 3, o = i * 6;
            front[o] = a; front[o + 1] = c; front[o + 2] = b; front[o + 3] = b; front[o + 4] = c; front[o + 5] = d;
            back[o] = n + a; back[o + 1] = n + b; back[o + 2] = n + c; back[o + 3] = n + b; back[o + 4] = n + d; back[o + 5] = n + c;
        }
        sheetMesh.vertices = sheetV; sheetMesh.uv = uv; sheetMesh.subMeshCount = 2; sheetMesh.SetTriangles(front, 0); sheetMesh.SetTriangles(back, 1);
        sheetMat = new Material(tagMat);
        sheet.AddComponent<MeshFilter>().sharedMesh = sheetMesh;
        var r = sheet.AddComponent<MeshRenderer>();
        r.sharedMaterials = new[] { sheetMat, Mat(new Color(0.93f, 0.93f, 0.92f), 0.1f) };
        BendSheet(0); sheet.SetActive(false);
    }

    void OnDestroy() { if (sheetMesh != null) Destroy(sheetMesh); }

    static void ApplyTag(Material m, int id) { if (m != null) m.mainTexture = Resources.Load<Texture2D>($"Textures/Aruco/aruco{id}"); }

    void ApplyTag()
    {
        if (tagMat == null)
        {
            var template = Resources.Load<Material>("ArucoUnlit");
            tagMat = template != null ? new Material(template) : new Material(Shader.Find("Unlit/Texture"));
        }
        shownTag = tagId;
        ApplyTag(tagMat, tagId);
        if (backId != null) backId.text = $"#{tagId}";
    }

    // Board in the x-y plane, tag on the +z face, handle down from the bottom edge. Origin = bottom end of the handle.
    const float HandleLength = 0.27f;
    const float GripUpper = 0.184f;                       // raised: the right fist, close under the board (along the handle from its bottom)
    const float GripCarry = 0.03f;                        // lowered: right fist at the end of the handle, board hanging below

    GameObject Build(Transform parent, out Transform board)
    {
        ApplyTag();
        var root = new GameObject("Sign").transform;
        root.SetParent(parent, false);
        board = new GameObject("Board").transform;
        board.SetParent(root, false);
        board.localPosition = new Vector3(0, HandleLength + boardSize / 2, 0);
        Box(board, "foam board", Vector3.zero, new Vector3(boardSize, boardSize, 0.01f), Mat(new Color(0.96f, 0.96f, 0.95f), 0.1f));
        var tag = GameObject.CreatePrimitive(PrimitiveType.Quad);
        tag.name = "tag";
        Destroy(tag.GetComponent<Collider>());
        tag.transform.SetParent(board, false);
        tag.transform.localPosition = new Vector3(0, 0, 0.0055f);
        tag.transform.localRotation = Quaternion.Euler(0, 180, 0);   // the quad's visible side faces +z
        tag.transform.localScale = new Vector3(tagSize, tagSize, 1);
        tag.GetComponent<Renderer>().sharedMaterial = tagMat;
        tag.GetComponent<Renderer>().shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
        // on the back, for whoever holds it (first person sees only the back): which tag is on the front
        var font = Resources.Load<TMP_FontAsset>("Fonts & Materials/LiberationSans SDF");
        var back = board;
        TextMeshPro BackText(string name, float y, float size, string text)
        {
            var go = new GameObject(name);
            go.transform.SetParent(back, false);
            go.transform.localPosition = new Vector3(0, y, -0.0065f);   // reads from -z: from behind the board
            var tm = go.AddComponent<TextMeshPro>();
            if (font != null) tm.font = font;
            tm.rectTransform.sizeDelta = new Vector2(boardSize * 0.9f, size * 0.15f);
            tm.fontSize = size;
            tm.alignment = TextAlignmentOptions.Center;
            tm.enableWordWrapping = false;
            tm.color = new Color(0.2f, 0.22f, 0.25f);
            tm.text = text;
            go.GetComponent<Renderer>().shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            return tm;
        }
        backId = BackText("back id", 0.05f, 0.9f, $"#{tagId}");
        // the pocket the used sheets go into
        Box(board, "pocket", new Vector3(0, boardSize / 2 - Pocket - 0.012f, -0.0085f), new Vector3(tagSize + 0.03f, 0.03f, 0.009f), Mat(new Color(0.8f, 0.8f, 0.78f), 0.1f));
        BackText("back dictionary", -0.06f, 0.32f, "ARUCO 4x4_50");
        var wood = Mat(new Color(0.5f, 0.36f, 0.22f), 0.3f);
        // a cylinder primitive is 2 units tall: scale y = half the length
        Box(root, "handle", new Vector3(0, HandleLength / 2 + 0.01f, 0), new Vector3(0.025f, HandleLength / 2 + 0.01f, 0.025f), wood, PrimitiveType.Cylinder);
        // a little bracket where the handle meets the board
        Box(root, "bracket", new Vector3(0, HandleLength + 0.03f, -0.011f), new Vector3(0.04f, 0.07f, 0.012f), wood);
        return root.gameObject;
    }

    void Start()
    {
        worldModel = Build(transform, out worldBoard);
        BuildSheet(worldBoard);
        worldModel.SetActive(Selected);
    }

    // How far up it is (0 hanging .. 1 raised): a slightly underdamped spring, so it swings up, goes a little past
    // upright and settles (and swings back past hanging when lowered), and a click mid-way just turns it round. What it follows
    // is itself eased in (muscles take ~50 ms to build up force), so it starts without a jerk.
    // May leave 0..1 slightly: use Clamp01 for blends.
    float swing, swingVel, swingTo;
    const float SwingRate = 11.5f, SwingDamping = 0.72f;   // rad/s, ratio: first reaches the target in ~0.35 s, ~7 deg past
    float Swing => swing;
    bool Up => raised || Time.time < showUntil;
    float downAt = -10f; const float LetGoFirst = 0.12f;

    void Update()
    {
        if (Up) downAt = Time.time;
        // on the way down the left hand lets go of the edge first
        float dt = Mathf.Min(Time.deltaTime, 0.05f) / 4f, target = Time.time - downAt < LetGoFirst ? 1f : 0f;
        for (int i = 0; i < 4; i++)
        {
            swingTo += (target - swingTo) * (1f - Mathf.Exp(-dt / 0.05f));
            swingVel += (SwingRate * SwingRate * (swingTo - swing) - 2f * SwingDamping * SwingRate * swingVel) * dt;
            swing += swingVel * dt;
        }
        UpdateFlip();
    }

    // ------------------------------------------------------------------ its weight: a board on a stick in soft hands

    // 0.42 x 0.42 m of 10 mm foam board (~60 kg/m3) and the wood: ~0.2 kg, centre 0.45 m from the grip, 0.04 kg m2 about it. Hanging from one loose
    // fist it is a pendulum (gravity 9.81 / 0.45 and ~1 N m/rad of wrist: 6.8 rad/s); held up in both hands ~12 N m/rad (17 rad/s).
    // The board catches the air: 0.5 rho Cd A v2 at that lever. Estimates, from sizes and densities.
    const float Lever = 0.45f, Inertia = 0.04f, LooseRate = 6.8f, HeldRate = 17f, AirDrag = 0.5f * 1.2f * 1.2f * 0.176f;
    float nod, nodV, sway, swayV, twist, twistV;     // deg, deg/s: about the body's right axis, its forward axis, the handle
    Vector3 lastGrip, lastGripV; float lastYaw, lastYawV; int swayFrame = -10;

    void Sway(AstronautController body, Vector3 grip, float k)
    {
        if (swayFrame == Time.frameCount) return;
        var t = body.transform; float dt = Time.deltaTime, yaw = body.Yaw;
        bool fresh = Time.frameCount - swayFrame > 1; swayFrame = Time.frameCount;
        if (fresh || dt <= 0) { nod = nodV = sway = swayV = twist = twistV = 0; lastGrip = grip; lastGripV = body.Velocity; lastYaw = yaw; lastYawV = 0; return; }
        Vector3 v = (grip - lastGrip) / dt, a = Vector3.ClampMagnitude((v - lastGripV) / dt, 25f);
        float yv = Mathf.DeltaAngle(lastYaw, yaw) / dt, ya = Mathf.Clamp((yv - lastYawV) / dt, -2500f, 2500f);
        lastGrip = grip; lastGripV = v; lastYaw = yaw; lastYawV = yv;
        float w = Mathf.Lerp(LooseRate, HeldRate, k), z = Mathf.Lerp(0.22f, 0.4f, k), up = Mathf.Lerp(-1f, 1f, k);
        // the wind on the board: straight on when it is up (walking, and the turn's v = yaw rate x radius), edge on when it hangs flat by the leg
        Vector3 lv = t.InverseTransformDirection(v);
        float wind = -AirDrag * lv.z * Mathf.Abs(lv.z) * Lever / Inertia * k * Mathf.Rad2Deg;
        float side = -AirDrag * lv.x * Mathf.Abs(lv.x) * Lever / Inertia * (1f - k) * Mathf.Rad2Deg;
        float push = Mathf.Rad2Deg / Lever; Vector3 la = t.InverseTransformDirection(a);
        int n = 3; float h = dt / n;
        for (int i = 0; i < n; i++)
        {
            // the free end lags the fist: hanging it is below it, held up it is above it
            nodV += (-w * w * nod - 2 * z * w * nodV - up * la.z * push * 0.6f + wind) * h; nod += nodV * h;
            swayV += (-w * w * sway - 2 * z * w * swayV + up * la.x * push * 0.6f - up * side) * h; sway += swayV * h;
            twistV += (-w * w * twist - 2 * z * w * twistV - ya * 0.8f) * h; twist += twistV * h;
        }
        nod = Mathf.Clamp(nod, -40, 40); sway = Mathf.Clamp(sway, -40, 40); twist = Mathf.Clamp(twist, -40, 40);
    }
    static float Soft(float x, float lim) => lim * (float)System.Math.Tanh(x / lim);

    // Raised: the right fist's grip point in front of the belly, and the board upright, facing forward. It rides on the chest
    // (steps and breath move it).
    Vector3 RaisedGrip(AstronautController body)
    {
        var t = body.transform;
        Vector3 p = t.position + t.up * (1.054f - body.Crouch * body.crouchHipDrop + 0.003f * Mathf.Sin(Time.time * 1.6f)) + t.forward * 0.3f + t.right * 0.04f;
        Quaternion q = Quaternion.identity;
        body.Carried(ref p, ref q, false);
        return p;
    }

    // The sign's turn (origin at the handle's bottom end): from flat against the leg (facing right, hanging upside down) to upright
    // facing forward by swinging up through the front about the body's right axis, plus what its weight does.
    Quaternion Turn(AstronautController body)
    {
        var t = body.transform; float e = Swing, k = Mathf.Clamp01(e);
        Quaternion facing = Quaternion.Slerp(Quaternion.LookRotation(t.right, t.up), Quaternion.LookRotation(t.forward, t.up), k);
        Quaternion q = Quaternion.AngleAxis((1f - e) * 180f, t.right) * facing;
        float lim = Mathf.Lerp(24f, 11f, k);
        return Quaternion.AngleAxis(Soft(nod, lim), t.right) * Quaternion.AngleAxis(Soft(sway, lim), t.forward) * q * Quaternion.AngleAxis(Soft(twist, lim), Vector3.up);
    }

    float leftSince;
    // Lowered: carried in the right fist at the side (the arm swings with the walk). Raised: the right fist on the handle,
    // knuckles forward, thumb up; the left hand under the board's lower edge, or at the sheet's corner to throw it over.
    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        var t = body.transform;
        float k = Mathf.Clamp01(Swing);
        Vector3 up = t.up;
        Vector3 gripR = RaisedGrip(body) + t.forward * 0.09f * Mathf.Sin(Mathf.PI * k);   // swings out a bit on the way
        Vector3 fR = (t.forward - t.right * 0.7f).normalized;
        right = new HandTarget
        {
            active = true, ik = true, grip = 1f,
            position = body.WristForGrip(true, gripR, fR, up), fingers = fR, thumb = up,
            animBlend = 1f - AstronautController.MinJerk(k * 1.05f),
            hasPole = true, pole = body.ShoulderPosition(true) + t.right * 0.35f - up * 0.4f - t.forward * 0.15f,
        };
        float down = Time.time - downAt;
        if (!Up && down > 0.2f || k < 0.55f) { leftSince = Time.time; return; }   // the left arm keeps swinging
        Quaternion q = Turn(body);
        Vector3 org = gripR - q * (Vector3.up * GripUpper), centre = org + q * new Vector3(0, HandleLength + boardSize / 2, 0);
        float toFlip = flipAt < 0 ? -10f : Time.time - flipAt;
        if (toFlip > -0.3f && toFlip < LetGo * FlipTime)
        {
            // the sheet's lower left corner between thumb and fingers, from the front; up with it, and away with a flick
            float x = Mathf.Clamp01(toFlip / FlipTime), flick = Mathf.InverseLerp(0.4f, LetGo, x);
            Vector3 corner = centre + q * (OnSheet(Mathf.Max(SheetLength - Travel(x), 0.01f), 0.03f + 0.03f * flick) + new Vector3(-tagSize / 2 + 0.01f, 0.02f, 0));
            Vector3 f = q * new Vector3(0.95f, 0.15f + 0.6f * flick, 0.05f + 0.3f * flick);
            left = new HandTarget
            {
                active = true, ik = true, position = body.WristForGrip(false, corner, f, q * Vector3.up), fingers = f.normalized, thumb = q * Vector3.up,
                hasDigits = true, digits = new Vector4(0.25f, 0.32f, 0.45f, 0.5f) * (1f - flick), thumbCurl = 0.5f * (1f - flick), phase = 2, blendTime = 0.27f,
                hasPole = true, pole = body.ShoulderPosition(false) - t.right * 0.4f - up * 0.25f,
            };
            return;
        }
        Vector3 edge = centre + q * new Vector3(-boardSize / 2 + 0.085f, -boardSize / 2 - 0.021f, -0.012f) - up * (0.08f * (1f - AstronautController.MinJerk((Time.time - leftSince) / 0.45f))) - (up * 0.09f + t.right * 0.17f + t.forward * 0.12f) * (Up ? 0f : AstronautController.MinJerk(down / 0.21f)), fl = q * new Vector3(0.22f, 0.02f, 1f);
        left = new HandTarget
        {
            active = true, ik = true, position = edge - (fl.normalized * 0.075f), fingers = fl.normalized, thumb = q * new Vector3(-1f, 0.05f, 0.1f),
            hasDigits = true, digits = new Vector4(0f, 0f, 0.02f, 0.04f), thumbCurl = 0f, phase = 1, blendTime = toFlip > 0 ? 0.32f : 0.3f,
            hasPole = true, pole = body.ShoulderPosition(false) - t.right * 0.3f - up * 0.4f - t.forward * 0.1f,
        };
    }

    // Behind the back, between it and the pack: tag towards the back (nobody, the rover included, reads it there), the
    // handle down to the right hip where the hand finds it.
    public override void StowPlace(AstronautController body, out Vector3 pos, out Quaternion rot)
    {
        Quaternion tilt = Quaternion.Euler(0, 0, StowTilt);
        body.OnBody(false, new Vector3(0, 0.0f, -0.125f) - tilt * new Vector3(0, HandleLength + boardSize / 2, 0), tilt, out pos, out rot);
    }
    public override bool TakeHold(out Vector3 grip, out Vector3 fingers, out Vector3 thumb)
    { grip = new Vector3(0, 0.11f, 0); fingers = new Vector3(-0.45f, -0.35f, 0.8f); thumb = Vector3.up; return true; }
    public override float HoldGrip => 1f;
    public override float DrawTime => 0.42f;
    public override float StowSlowness => 1.4f;

    // In and out of the gap between back and pack sideways: it swings out to the right in the plane of the back, down past the arm, and turns flat to the leg last.
    const float StowTilt = 28f;
    public override bool StowTurn(AstronautController body, float k, out Quaternion turn)
    {
        body.OnBody(false, Vector3.zero, Quaternion.identity, out _, out var back);
        turn = Quaternion.Slerp(back, body.transform.rotation, k) * Quaternion.Euler(0, 0, Mathf.Lerp(StowTilt, -180f, k)) * Quaternion.Euler(0, -90f * AstronautController.MinJerk((k - 0.45f) / 0.55f), 0);
        return true;
    }

    public override void Body(AstronautController body, ref AstronautController.Bearing b)
    {
        // a light board, but at arm's length: the back leans against it, and into the swing up
        float k = Mathf.Clamp01(Swing);
        b.lean = 2.5f * k + (Up ? 5f : -3f) * Mathf.Sin(Mathf.PI * k); b.twist = (Up ? -7f : 6f) * Mathf.Sin(Mathf.PI * k); b.rate = 14f;
        float toFlip = flipAt < 0 ? -10f : Time.time - flipAt;
        if (toFlip > -0.3f && toFlip < 0.3f) { b.twist += 7f; b.nod = 9f; }
    }

    public override void PoseWorld(AstronautController body)
    {
        if (worldModel == null) return;
        body.HandFrame(true, out var hp, out _);
        // the handle stays in the right fist all the way
        float k = Mathf.Clamp01(Swing);
        Sway(body, hp, k);
        Quaternion rot = Turn(body);
        float along = Mathf.Lerp(GripCarry, GripUpper, AstronautController.MinJerk(k));
        worldModel.transform.SetPositionAndRotation(hp - rot * (Vector3.up * along), rot);
    }

    /// <summary>The board (x, y in its plane, z through it, tag on +z), or null before the model is built.</summary>
    public Transform BoardTransform => worldBoard;

    public float RaisedAmount => Mathf.Clamp01(Swing);
    public string Debug => worldModel == null ? "no model" :
        $"swing {swing:0.00} sign root {worldModel.transform.position:F2} board {worldBoard.position:F2} astronaut {Owner.transform.position:F2}";
}
