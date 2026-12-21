using System.Text;
using UnityEngine;

/// <summary>
/// Tests: logs the PhysX contacts a rover link has with anything outside the rover (other object, impulse, where), for
/// <see cref="PlayShots"/>' trace. Contacts the soil model drops by contact modification never reach here; what does is what PhysX
/// really pushed with (a shrub, a stone's collider, a post...).
/// </summary>
[AddComponentMenu("")]
public class ContactLog : MonoBehaviour
{
    public Transform rover;
    public StringBuilder sink;
    public float minImpulse = 0.05f;        // N s

    void OnCollisionEnter(Collision c) => Log(c, "enter");
    void OnCollisionStay(Collision c) => Log(c, "stay");

    void Log(Collision c, string kind)
    {
        if (sink == null || c.collider == null || c.collider.transform.IsChildOf(rover)) return;
        float j = c.impulse.magnitude;
        if (j < minImpulse) return;
        var p = c.contactCount > 0 ? c.GetContact(0).point : transform.position;
        var f = j / Time.fixedDeltaTime;
        // on a terrain: its collider's height there and the soil's (what the wheels and the eye see), to tell a real bump from a hidden one
        string where = "";
        if (c.collider is TerrainCollider tc)
        {
            float th = tc.GetComponent<Terrain>().SampleHeight(p) + tc.transform.position.y;
            var w = SoilWorld.Instance;
            float sh = w != null && w.Active ? w.Field.PeekHeight(p.x, p.z) : float.NaN;
            where = string.Format(System.Globalization.CultureInfo.InvariantCulture, " terrain {0:F3} soil {1:F3} (collider {2:F0} mm over the soil)", th, sh, (th - sh) * 1000);
        }
        sink.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture,
            "# {0:F2} contact {1} {2}>{3} ({4} #" + c.collider.GetInstanceID() + " at " + c.collider.transform.position.ToString("F2") + ") {5:F0} N at ({6:F2}, {7:F2}, {8:F2}) dir ({9:F2}, {10:F2}, {11:F2}){12}",
            Time.timeSinceLevelLoad, kind, name, c.collider.name, c.collider.GetType().Name, f, p.x, p.y, p.z,
            c.impulse.x / j, c.impulse.y / j, c.impulse.z / j, where));
    }
}
