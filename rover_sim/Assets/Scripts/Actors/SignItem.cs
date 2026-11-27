using UnityEngine;

/// <summary>
/// A sign on a handle (rule 1.e.vi, second way: "visual recognition of a sign carried by the astronaut", 5 points; signs
/// also appear in the Delivery Mission). Shows an ArUco 4x4_50 tag (the same textures as the AR posts,
/// Resources/Textures/Aruco). LMB raises / lowers it (raised: both arms hold it up in front of the chest, facing where
/// the astronaut faces), RMB changes the tag id.
/// </summary>
public class SignItem : ActorItem
{
    [Range(0, 49)] public int tagId = 0;
    [Tooltip("Board edge, m")]
    public float boardSize = 0.42f;
    [Tooltip("Tag edge including its one-cell white border, m (6 cells: 5 cm cells at 0.3 m)")]
    public float tagSize = 0.3f;

    public bool raised;
    public override bool RaisedInFront => raised;

    Material tagMat;
    Transform worldBoard;
    float raisedT;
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
    public override void Secondary() { tagId = (tagId + 1) % 50; ApplyTag(); }

    protected override void OnSelectedChanged(bool s) { if (!s) raised = false; }

    void ApplyTag()
    {
        if (tagMat == null)
        {
            var template = Resources.Load<Material>("ArucoUnlit");
            tagMat = template != null ? new Material(template) : new Material(Shader.Find("Unlit/Texture"));
        }
        tagMat.mainTexture = Resources.Load<Texture2D>($"Textures/Aruco/aruco{tagId}");
    }

    // Board in the x-y plane, tag on the +z face, handle down from the bottom edge. Origin = handle grip.
    GameObject Build(Transform parent, out Transform board)
    {
        ApplyTag();
        var root = new GameObject("Sign").transform;
        root.SetParent(parent, false);
        board = new GameObject("Board").transform;
        board.SetParent(root, false);
        board.localPosition = new Vector3(0, 0.16f + boardSize / 2, 0);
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
        Box(root, "handle", new Vector3(0, 0.08f, 0), new Vector3(0.025f, 0.16f, 0.025f), Mat(new Color(0.5f, 0.36f, 0.22f), 0.3f), PrimitiveType.Cylinder)
            .transform.localScale = new Vector3(0.025f, 0.12f, 0.025f);
        return root.gameObject;
    }

    void Start()
    {
        worldModel = Build(transform, out worldBoard);
        worldModel.SetActive(Selected);
    }

    void Update() { raisedT = Mathf.MoveTowards(raisedT, raised ? 1 : 0, Time.deltaTime * 4f); }

    public override void PoseWorld(AstronautController body, Transform rightHand, Transform leftHand)
    {
        if (worldModel == null) return;
        var t = body.transform;
        float crouchDrop = body.Crouch * body.crouchHipDrop;
        // lowered: hanging from the right hand, board facing sideways out; raised: centred in front of the chest
        body.HandFrame(true, out var hp, out _);
        Vector3 lowP = hp + Vector3.down * 0.02f;
        Quaternion lowR = Quaternion.LookRotation(t.right, Vector3.up) * Quaternion.Euler(0, 0, 0);
        Vector3 upP = t.position + Vector3.up * (1.28f - crouchDrop - 0.16f - boardSize / 2) + t.forward * 0.42f;
        Quaternion upR = Quaternion.LookRotation(t.forward, Vector3.up);
        float k = Mathf.SmoothStep(0, 1, raisedT);
        // lowered upside down: handle in the hand, board below it
        Quaternion lowFlip = lowR * Quaternion.Euler(0, 0, 180);
        worldModel.transform.SetPositionAndRotation(Vector3.Lerp(lowP, upP, k), Quaternion.Slerp(lowFlip, upR, k));
    }

    public override GameObject BuildViewModel(Transform grip)
    {
        var g = Build(grip, out _);
        g.transform.localPosition = Vector3.zero;
        g.transform.localRotation = Quaternion.identity;
        return g;
    }

    public override void ViewPose(out Vector3 rightHand, out Vector3 leftHand, out float grip, out bool leftHolds)
    {
        float k = Mathf.SmoothStep(0, 1, raisedT);
        // lowered: carried low on the right; raised: held up in front (you see the back of the board)
        rightHand = Vector3.Lerp(new Vector3(0.26f, -0.42f, 0.46f), new Vector3(0.1f, -0.74f, 0.72f), k);
        leftHand = Vector3.Lerp(new Vector3(-0.25f, -0.27f, 0.45f), new Vector3(-0.2f, -0.36f, 0.58f), k);
        grip = 1f; leftHolds = k > 0.5f;
    }

    public float RaisedAmount => Mathf.SmoothStep(0, 1, raisedT);
    public string Debug => worldModel == null ? "no model" :
        $"raisedT {raisedT:0.00} sign root {worldModel.transform.position:F2} board {worldBoard.position:F2} astronaut {Owner.transform.position:F2}";
}
