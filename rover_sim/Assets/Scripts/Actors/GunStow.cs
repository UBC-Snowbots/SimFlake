using UnityEngine;

/// <summary>A gun being put away: it stays in the right hand as that drops to the side, muzzle swinging down, and is gone
/// (holstered, slung) at the hip. The hand is already the next item's; this only hangs the old model on it.</summary>
[DefaultExecutionOrder(60)]     // after the body's hands (AstronautController, 50)
public class GunStow : MonoBehaviour
{
    AstronautController body; Transform model, wrist; Vector3 held; Quaternion from, to; float t, T;
    public bool Active => model != null;

    public static void Put(ActorItem gun, Transform model, AstronautController body, Quaternion stowed, float seconds)
    {
        if (!GunMath.OwnDraw || model == null || body == null || body.Dead || body.IsLimp || !body.gameObject.activeInHierarchy) return;
        Transform w = null;
        foreach (var b in body.HandBones(true)) { w = b; break; }
        if (w == null) return;
        if (!gun.TryGetComponent(out GunStow s)) s = gun.gameObject.AddComponent<GunStow>();
        s.body = body; s.model = model; s.wrist = w; s.t = 0; s.T = seconds; s.to = stowed;
        s.from = Quaternion.Inverse(body.transform.rotation) * model.rotation;
        s.held = model.InverseTransformPoint(w.position);
        if (s.held.sqrMagnitude > 0.09f) { s.model = null; return; }      // the hand wasn't on it
        model.gameObject.SetActive(true);
    }

    public void Cancel() { model = null; }

    void LateUpdate()
    {
        if (model == null) return;
        t += Time.deltaTime;
        if (t >= T || body == null || body.IsLimp || body.Dead) { model.gameObject.SetActive(false); model = null; return; }
        Quaternion r = body.transform.rotation * Quaternion.Slerp(from, to, GunMath.MinJerk(t / T));
        model.SetPositionAndRotation(wrist.position - r * held, r);
    }
}
