using UnityEngine;

/// <summary>
/// A printed ArUco 4x4_50 tag (a sticker): white square with the marker in it, facing local +y, image top toward local +z.
/// <see cref="size"/> is the whole printed square including the white border, as URC measures it: the AR posts' 20 cm faces
/// have a 1-cell white border (2.5 cm cells), and in the rules' keyboard figure the "2 x 2 cm" tags are white squares of the
/// same proportions. So cell = size / (6 + 2 x whiteBorderCells).
/// Lit (matte paper), unlike the old unlit post textures: cameras see it shaded like the real print.
/// </summary>
public class ArucoTag : MonoBehaviour
{
    [Range(0, 49)] public int id;
    [Tooltip("Printed square including the white border (m).")]
    public float size = 0.02f;
    public int whiteBorderCells = 1;
    [Tooltip("Optional Standard material template (player builds keep their shader).")]
    public Material template;

    void Awake()
    {
        var tex = Resources.Load<Texture2D>($"Textures/Aruco/aruco{id}");
        float cells = 6 + 2 * whiteBorderCells, marker = size * 6 / cells;
        var paper = Part("Paper", new Vector3(size, 0.0002f, size), 0.0001f, Color.white, null);
        var ink = Part($"Marker {id}", new Vector3(marker, 0.0001f, marker), 0.00025f, Color.white, tex);
        paper.transform.SetParent(transform, false);
        ink.transform.SetParent(transform, false);
    }

    GameObject Part(string name, Vector3 s, float y, Color c, Texture2D tex)
    {
        var go = new GameObject(name);
        go.transform.SetParent(transform, false);
        go.transform.localPosition = new Vector3(0, y, 0);
        go.layer = gameObject.layer;
        go.AddComponent<MeshFilter>().sharedMesh = KeyboardMeshes.Box(s, new Rect(0, 0, 1, 1), tex != null ? new Vector2(0.01f, 0.01f) : Vector2.zero);
        var m = template != null ? new Material(template) : new Material(Shader.Find("Standard"));
        m.color = c;
        m.mainTexture = tex;
        m.SetFloat("_Metallic", 0);
        m.SetFloat("_Glossiness", 0.12f);
        go.AddComponent<MeshRenderer>().sharedMaterial = m;
        return go;
    }

    void OnDrawGizmos()
    {
        Gizmos.matrix = transform.localToWorldMatrix;
        Gizmos.color = Color.white;
        Gizmos.DrawWireCube(Vector3.zero, new Vector3(size, 0.0005f, size));
    }
}
