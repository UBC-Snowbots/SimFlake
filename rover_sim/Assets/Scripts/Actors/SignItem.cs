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

    Vector3 RaisedCentre(AstronautController body) =>
        body.transform.position + Vector3.up * (1.28f - body.Crouch * body.crouchHipDrop) + body.transform.forward * 0.42f;

    // Lowered: carried in the right hand (fingers closed round the handle, the arm swings with the walk).
    // Raised: both hands grip the board's sides in front of the chest.
    public override void ArmTargets(AstronautController body, ref HandTarget right, ref HandTarget left)
    {
        var t = body.transform;
        if (!raised)
        {
            right.active = true; right.ik = false; right.grip = 0.95f;
            return;
        }
        Vector3 c = RaisedCentre(body);
        foreach (var side in new[] { 1f, -1f })
        {
            var h = new HandTarget
            {
                active = true, ik = true, grip = 0.85f,
                position = c + t.right * side * (boardSize / 2 + 0.02f) - t.forward * 0.03f,
                fingers = -t.right * side + t.forward * 0.3f, thumb = t.up,
            };
            if (side > 0) right = h; else left = h;
        }
    }

    public override void PoseWorld(AstronautController body)
    {
        if (worldModel == null) return;
        var t = body.transform;
        body.HandFrame(true, out var hp, out var hr);
        // lowered: the handle in the fist, board hanging below it, flat to the leg; raised: centred in front of the chest
        Vector3 lowP = hp + Vector3.down * 0.02f;
        Quaternion lowR = Quaternion.LookRotation(t.right, Vector3.up) * Quaternion.Euler(0, 0, 180);
        Vector3 upP = RaisedCentre(body) - Vector3.up * (0.16f + boardSize / 2);
        Quaternion upR = Quaternion.LookRotation(t.forward, Vector3.up);
        float k = Mathf.SmoothStep(0, 1, raisedT);
        worldModel.transform.SetPositionAndRotation(Vector3.Lerp(lowP, upP, k), Quaternion.Slerp(lowR, upR, k));
    }

    public float RaisedAmount => Mathf.SmoothStep(0, 1, raisedT);
    public string Debug => worldModel == null ? "no model" :
        $"raisedT {raisedT:0.00} sign root {worldModel.transform.position:F2} board {worldBoard.position:F2} astronaut {Owner.transform.position:F2}";
}
