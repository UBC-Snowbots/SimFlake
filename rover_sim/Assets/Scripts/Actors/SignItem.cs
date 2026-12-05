using UnityEngine;
using TMPro;

/// <summary>
/// A sign on a handle (rule 1.e.vi, second way: "visual recognition of a sign carried by the astronaut", 5 points; signs
/// also appear in the Delivery Mission). Shows an ArUco 4x4_50 tag (the same textures as the AR posts,
/// Resources/Textures/Aruco). LMB raises / lowers it, RMB changes the tag id.
/// Lowered it hangs from the right fist at the side (the arm swings with the walk). Raising swings it forward and up
/// (a little past upright, then settles); raised, both fists hold the handle one above the other in front of the belly,
/// board upright at chest height facing where the astronaut faces. The hands only ever touch the handle, so they
/// never go through the board (checked by --item-shots).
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

    public override void Primary() { raised = !raised; }

    /// <summary>The tag id (the rover's cameras must read the same tag on every machine).</summary>
    public override int NetState { get => tagId; set { if (value != tagId) { tagId = Mathf.Clamp(value, 0, 49); ApplyTag(); } } }
    public override void Secondary() { tagId = (tagId + 1) % 50; ApplyTag(); }

    protected override void OnSelectedChanged(bool s) { if (!s) { raised = false; swing = swingVel = 0; } }

    void ApplyTag()
    {
        if (tagMat == null)
        {
            var template = Resources.Load<Material>("ArucoUnlit");
            tagMat = template != null ? new Material(template) : new Material(Shader.Find("Unlit/Texture"));
        }
        tagMat.mainTexture = Resources.Load<Texture2D>($"Textures/Aruco/aruco{tagId}");
        if (backId != null) backId.text = $"#{tagId}";
    }

    // Board in the x-y plane, tag on the +z face, handle down from the bottom edge. Origin = bottom end of the handle.
    const float HandleLength = 0.27f;
    const float GripUpper = 0.165f, GripLower = 0.065f;   // raised: right fist, left fist (along the handle from its bottom)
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
        worldModel.SetActive(Selected);
    }

    // How far up it is (0 hanging .. 1 raised): a slightly underdamped spring, so it swings up, goes a little past
    // upright and settles (and swings back past hanging when lowered), and a click mid-way just turns it round.
    // May leave 0..1 slightly: use Clamp01 for blends.
    float swing, swingVel;
    const float SwingRate = 11f, SwingDamping = 0.7f;   // rad/s, ratio: first reaches the target in ~0.3 s, ~8 deg past
    float Swing => swing;

    void Update()
    {
        float dt = Mathf.Min(Time.deltaTime, 0.05f) / 4f, target = raised ? 1f : 0f;
        for (int i = 0; i < 4; i++)
        {
            swingVel += (SwingRate * SwingRate * (target - swing) - 2f * SwingDamping * SwingRate * swingVel) * dt;
            swing += swingVel * dt;
        }
    }

    // Raised: the right fist's grip point in front of the belly (sways a little with the walk) and the board upright,
    // facing forward.
    Vector3 RaisedGrip(AstronautController body)
    {
        var t = body.transform;
        float bob = Mathf.Sin(body.Phase * Mathf.PI * 4f) * 0.008f * body.MoveBlend;
        return t.position + t.up * (0.98f - body.Crouch * body.crouchHipDrop + bob) + t.forward * 0.42f + t.right * 0.02f;
    }

    // Lowered: carried in the right fist at the side (the arm swings with the walk). Raised: both fists on the handle,
    // knuckles forward, thumbs up, like holding a bat; the left joins on the way up.
    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        var t = body.transform;
        float k = Mathf.Clamp01(Swing);
        Vector3 up = t.up;
        Vector3 gripR = RaisedGrip(body) + t.forward * 0.1f * Mathf.Sin(Mathf.PI * k);   // swings out a bit on the way
        Vector3 fR = (t.forward - t.right * 0.7f).normalized, fL = (t.forward + t.right * 0.7f).normalized;
        right = new HandTarget
        {
            active = true, ik = true, grip = 1f,
            position = body.WristForGrip(true, gripR, fR, up), fingers = fR, thumb = up,
            animBlend = 1f - k,
        };
        if (k < 0.3f) return;   // left arm keeps swinging
        float kl = Mathf.SmoothStep(0, 1, Mathf.InverseLerp(0.3f, 1f, k));
        Vector3 gripL = RaisedGrip(body) - up * (GripUpper - GripLower);
        left = new HandTarget
        {
            active = true, ik = true, grip = Mathf.SmoothStep(0.2f, 1f, Mathf.InverseLerp(0.6f, 1f, kl)),
            position = body.WristForGrip(false, gripL, fL, up), fingers = fL, thumb = up,
            animBlend = 1f - kl,
        };
    }

    public override void PoseWorld(AstronautController body)
    {
        if (worldModel == null) return;
        var t = body.transform;
        body.HandFrame(true, out var hp, out _);
        // Turns from flat against the leg (facing right, hanging upside down) to upright facing forward by swinging up
        // through the front about the body's right axis; the handle stays in the right fist all the way.
        float e = Swing, k = Mathf.Clamp01(e);
        Quaternion facing = Quaternion.Slerp(Quaternion.LookRotation(t.right, t.up), Quaternion.LookRotation(t.forward, t.up), k);
        Quaternion rot = Quaternion.AngleAxis((1f - e) * 180f, t.right) * facing;
        float along = Mathf.Lerp(GripCarry, GripUpper, k);
        worldModel.transform.SetPositionAndRotation(hp - rot * (Vector3.up * along), rot);
    }

    /// <summary>The board (x, y in its plane, z through it, tag on +z), or null before the model is built.</summary>
    public Transform BoardTransform => worldBoard;

    public float RaisedAmount => Mathf.Clamp01(Swing);
    public string Debug => worldModel == null ? "no model" :
        $"swing {swing:0.00} sign root {worldModel.transform.position:F2} board {worldBoard.position:F2} astronaut {Owner.transform.position:F2}";
}
