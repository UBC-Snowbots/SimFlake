using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// When the astronaut you play dies (see <c>claude/actors.md</c>, "Health, damage and death"), your view stays in their eyes as the
/// body falls (first person, like most first-person games): the camera keeps the eye's pose relative to the head bone at the moment
/// of death and follows that bone (the ragdoll's on the host / in single player, the body puppet's on a network client, which
/// comes a moment later: the view holds still until then). The head is hidden from this camera only (the rover's cameras still
/// see it). Tab or V leaves the body and follows the rover; it doesn't bring anyone back.
/// </summary>
public partial class SimMenu
{
    Camera deathCam;
    Transform deathHead;
    Func<Transform> deathFindHead;
    Vector3 deathEyePos; Quaternion deathEyeRot;
    float deathNear = -1;
    readonly List<Renderer> deathHide = new List<Renderer>();
    readonly List<UnityEngine.Rendering.ShadowCastingMode> deathModes = new List<UnityEngine.Rendering.ShadowCastingMode>();
    public bool DeathView => deathCam != null;

    /// <summary>The eyes (<paramref name="eye"/>) of the dying astronaut, its head bone now, and where its body's head will be:
    /// the same bone (single player, host) or one found later (network client: the host's body puppet).</summary>
    public void StartDeathView(Transform eye, Transform head, Func<Transform> findHead)
    {
        var cam = ViewCamera();
        if (cam == null || eye == null || head == null) return;
        EndDeathView();
        deathCam = cam;
        deathEyePos = head.InverseTransformPoint(eye.position);
        deathEyeRot = Quaternion.Inverse(head.rotation) * eye.rotation;
        deathHead = findHead == null ? head : null;
        deathFindHead = findHead;
        cam.transform.SetPositionAndRotation(eye.position, eye.rotation);
        CameraFlight.Cancel();
        foreach (var b in cam.GetComponents<MonoBehaviour>())
            if (b is FollowCamera || b is FreeFlyCamera || b is CameraOrbit) b.enabled = false;
        following = false;
        deathNear = cam.nearClipPlane;
        cam.nearClipPlane = 0.03f;
        if (deathHead != null) HideHead(deathHead);
        Camera.onPreCull += DeathPreCull;
        Toast("YOU DIED   [TAB] WATCH THE ROVER");
    }

    public void EndDeathView()
    {
        if (deathCam == null) return;
        Camera.onPreCull -= DeathPreCull;
        RestoreHead();
        if (deathNear > 0) deathCam.nearClipPlane = deathNear;
        deathCam = null; deathHead = null; deathFindHead = null;
    }

    /// <summary>The head's own renderers (head mesh, helmet and other head parts of the look) under the body that has
    /// <paramref name="head"/>.</summary>
    void HideHead(Transform head)
    {
        RestoreHead();
        var look = head.GetComponentInParent<CharacterLook>();
        var set = new HashSet<Renderer>();
        if (look != null)
        {
            foreach (var g in look.HeadObjects) if (g != null) foreach (var r in g.GetComponentsInChildren<Renderer>(true)) set.Add(r);
            foreach (var r in look.GetComponentsInChildren<SkinnedMeshRenderer>(true)) if (r.name.Contains("Head")) set.Add(r);
        }
        foreach (var r in set) { deathHide.Add(r); deathModes.Add(r.shadowCastingMode); }
    }

    void RestoreHead()
    {
        for (int i = 0; i < deathHide.Count; i++)
            if (deathHide[i] != null) { deathHide[i].shadowCastingMode = deathModes[i]; deathHide[i].forceRenderingOff = false; }
        deathHide.Clear(); deathModes.Clear();
    }

    // every camera: the death camera doesn't see the head (only its shadow), the others do
    void DeathPreCull(Camera c)
    {
        bool hide = c == deathCam;
        for (int i = 0; i < deathHide.Count; i++)
        {
            var r = deathHide[i];
            if (r == null) continue;
            if (hide) { r.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.ShadowsOnly; r.forceRenderingOff = deathModes[i] == UnityEngine.Rendering.ShadowCastingMode.Off; }
            else { r.shadowCastingMode = deathModes[i]; r.forceRenderingOff = false; }
        }
    }

    void LateUpdate()
    {
        if (deathCam == null) return;
        if (deathHead == null && deathFindHead != null)
        {
            deathHead = deathFindHead();
            if (deathHead != null) { HideHead(deathHead); Debug.Log($"[SimMenu] death view: on the body's head ({deathHide.Count} head renderers hidden)"); }
        }
        if (deathHead == null) return;                    // the body isn't here yet: hold still
        deathCam.transform.SetPositionAndRotation(deathHead.TransformPoint(deathEyePos), deathHead.rotation * deathEyeRot);
    }

    /// <summary>Update: Tab / V leave the body (follow the rover). True when the death view had the key.</summary>
    bool DeathViewKeys()
    {
        if (deathCam == null || open) return false;
        if (!Input.GetKeyDown(controlKey) && !Input.GetKeyDown(followKey)) return deathCam != null;
        EndDeathView();
        ReleaseToRover();
        return true;
    }

    /// <summary>Someone in this world is dead (no fresh astronaut is brought in by Tab then: no respawn).</summary>
    static bool AnyoneDead()
    {
        foreach (var h in ActorHealth.All) if (h != null && h.Dead) return true;
        return SimFlake.Net.NetSession.Instance != null && SimFlake.Net.NetSession.Instance.YouAreDead;
    }
}
