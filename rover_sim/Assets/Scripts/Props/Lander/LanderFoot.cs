using System.Collections;
using UnityEngine;

/// <summary>
/// One of the lander's feet: a pad on an adjustable post. The builder sets it on the terrain's collider, but the ground you see (and
/// the wheels feel) has the soil's small relief on top, up to a few centimetres, which buried a 10 mm pad. So once the soil is there
/// the pad is raised onto it; the post slides up with it. Only the foot moves: the lander stays level where it was built.
/// </summary>
public class LanderFoot : MonoBehaviour
{
    public float radius = 0.13f;
    [Tooltip("How far the pad is pressed into the highest ground under it, m.")] public float sunk = 0.005f;
    [Tooltip("The post's play, m.")] public float most = 0.06f;

    IEnumerator Start()
    {
        for (int i = 0; i < 5 && SoilWorld.Instance == null; i++) yield return null;
        var soil = SoilWorld.Instance;
        if (soil == null) yield break;
        yield return null;
        float top = float.NegativeInfinity; var p = transform.position;
        for (int ring = 0; ring <= 2; ring++)
            for (int k = 0; k < (ring == 0 ? 1 : 8); k++)
            {
                float h = soil.SurfaceHeight(p + Quaternion.Euler(0, 45 * k, 0) * Vector3.forward * (radius * ring / 2));
                if (!float.IsNaN(h)) top = Mathf.Max(top, h);
            }
        float up = top - sunk - p.y;
        if (up > 0 && !float.IsInfinity(up)) transform.position = p + Vector3.up * Mathf.Min(up, most);
        Debug.Log($"[Lander] {name}: ground {(top - p.y) * 1000:0} mm above where it was built, raised {(transform.position.y - p.y) * 1000:0} mm");
    }
}
