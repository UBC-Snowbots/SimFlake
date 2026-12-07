using System.Collections.Generic;
using UnityEngine;

/// <summary>
/// Look through any sensor camera: the screen shows that camera's ROS image (same render, resolution and field of view as
/// the topic) instead of the game view. Picked by clicking its thumbnail in Esc > CAMERA > CAMERA FEEDS, or F6 / Shift+F6
/// (handled by SimMenu). A feed is every camera with an RGBCameraCapture or CompressedCameraCapture: the rover camera, the
/// arm camera, each astronaut's suit camera.
///
/// While a feed is shown the game view camera(s) still run (Camera.main drives audio, soil and stone detail, the
/// astronaut and free camera keep moving), but cull nothing and clear to black, so the GPU only draws the feed. That is
/// done per render in Camera.onPreCull / onPostRender, so no camera is left changed. The feed is drawn by OnGUI at
/// GUI.depth 100, under every other HUD (F7, F8, the menu, toasts). A feed is remembered by its image topic, so it
/// survives a rover swap or a scene load that has the same topic.
/// Lives on the SimMenu's GameObject (added by SimMenu.Awake).
/// </summary>
[DefaultExecutionOrder(1000)]   // LateUpdate after the cameras have been placed for this frame
public class CameraFeeds : MonoBehaviour
{
    public static CameraFeeds Instance { get; private set; }

    public class Feed
    {
        public Camera cam;
        public MonoBehaviour source;   // RGBCameraCapture or CompressedCameraCapture
        public string topic;           // the image topic: names the feed across rover swaps and scene loads
        public string title, owner;
        public int Width => source is RGBCameraCapture r ? r.width : source is CompressedCameraCapture c ? c.width : 640;
        public int Height => source is RGBCameraCapture r ? r.height : source is CompressedCameraCapture c ? c.height : 480;
        public int Fps => source is RGBCameraCapture r ? r.fps : source is CompressedCameraCapture c ? c.fps : 0;
        public bool Alive => cam != null && source != null && cam.gameObject.activeInHierarchy;
    }

    readonly List<Feed> feeds = new List<Feed>();
    public IReadOnlyList<Feed> Feeds => feeds;
    /// <summary>The feed on screen, or null for the game view.</summary>
    public Feed Current { get; private set; }
    public static Feed Shown => Instance != null ? Instance.Current : null;
    RenderTexture currentRt;

    // Thumbnails for the menu: small renders, one camera per frame while the menu asks for them.
    const int ThumbWidth = 320;
    readonly Dictionary<Camera, RenderTexture> thumbs = new Dictionary<Camera, RenderTexture>();
    float thumbsWantedUntil;
    int thumbNext;

    void Awake() { Instance = this; }

    void OnEnable() { Camera.onPreCull += PreCull; Camera.onPostRender += PostRender; }
    void OnDisable() { Camera.onPreCull -= PreCull; Camera.onPostRender -= PostRender; RestoreAll(); }

    void OnDestroy()
    {
        foreach (var rt in thumbs.Values) if (rt != null) { rt.Release(); Destroy(rt); }
        thumbs.Clear();
        if (Instance == this) Instance = null;
    }

    // ---------------------------------------------------------------- the list

    /// <summary>Finds every sensor camera in the loaded scenes. Rover cameras first, then the arm, then astronauts.</summary>
    public void Refresh()
    {
        feeds.Clear();
        // A camera with both a raw and a JPEG stream is one feed: the raw image (the main topic) unless only the JPEG one runs.
        var byCam = new Dictionary<Camera, Feed>();
        foreach (var r in FindObjectsOfType<RGBCameraCapture>())
        {
            var cam = r.rgbCamera != null ? r.rgbCamera : r.GetComponent<Camera>();
            if (cam == null || byCam.ContainsKey(cam)) continue;
            byCam[cam] = new Feed { cam = cam, source = r, topic = r.imageTopic };
        }
        foreach (var j in FindObjectsOfType<CompressedCameraCapture>())
        {
            var cam = j.rgbCamera != null ? j.rgbCamera : j.GetComponent<Camera>();
            if (cam == null) continue;
            if (byCam.TryGetValue(cam, out var f))
            {
                if (!f.source.enabled && j.enabled) { f.source = j; f.topic = j.topic; }
                continue;
            }
            byCam[cam] = new Feed { cam = cam, source = j, topic = j.topic };
        }
        foreach (var f in byCam.Values)
        {
            Name(f);
            feeds.Add(f);
        }
        feeds.Sort((a, b) => Rank(a) != Rank(b) ? Rank(a).CompareTo(Rank(b)) : string.CompareOrdinal(a.topic, b.topic));

        // drop thumbnails of cameras that are gone
        var gone = new List<Camera>();
        foreach (var kv in thumbs) if (kv.Key == null || !byCam.ContainsKey(kv.Key)) gone.Add(kv.Key);
        foreach (var c in gone) { var rt = thumbs[c]; if (rt != null) { rt.Release(); Destroy(rt); } thumbs.Remove(c); }
    }

    static int Rank(Feed f) => f.title == "ROVER CAMERA" ? 0 : f.title == "ARM CAMERA" ? 1 : f.title.StartsWith("SUIT CAMERA") ? 2 : 3;

    static void Name(Feed f)
    {
        var actor = f.cam.GetComponentInParent<Actor>();
        if (actor != null) { f.title = "SUIT CAMERA"; f.owner = actor.displayName; return; }
        if (f.cam.GetComponentInParent<ArmController>() != null) { f.title = "ARM CAMERA"; f.owner = f.cam.transform.root.name; return; }
        if (f.cam.GetComponentInParent<MotorController>() != null) { f.title = "ROVER CAMERA"; f.owner = f.cam.transform.root.name; return; }
        f.title = "CAMERA"; f.owner = f.cam.name;
    }

    // ---------------------------------------------------------------- picking

    /// <summary>Shows <paramref name="f"/> full screen; null = back to the game view.</summary>
    public void Show(Feed f)
    {
        Current = f;
        currentRt = null;
        if (f != null) Debug.Log($"[CameraFeeds] viewing {f.title} ({f.topic}, {f.Width}x{f.Height}) of {f.owner}");
    }

    /// <summary>Steps through the feeds and the game view (+1 next, -1 previous). Returns the new feed (null = game view).</summary>
    public Feed Step(int dir)
    {
        Refresh();
        if (feeds.Count == 0) { Show(null); return null; }
        int i = Current != null ? feeds.FindIndex(f => f.cam == Current.cam) : -1;   // -1 = game view
        int n = feeds.Count + 1;
        int next = ((i + 1 + dir) % n + n) % n - 1;
        Show(next < 0 ? null : feeds[next]);
        return Current;
    }

    /// <summary>The menu shows thumbnails this frame: keep them rendering.</summary>
    public void WantThumbnails() => thumbsWantedUntil = Time.unscaledTime + 0.25f;

    public Texture Thumbnail(Feed f) => f.cam != null && thumbs.TryGetValue(f.cam, out var rt) ? rt : null;

    // ---------------------------------------------------------------- rendering

    void LateUpdate()
    {
        if (Current != null && !Current.Alive)
        {
            // the camera went away (rover swap, scene load, astronaut left): same topic elsewhere, else the game view
            string topic = Current.topic;
            Refresh();
            var same = feeds.Find(f => f.topic == topic && f.Alive);
            Show(same);
        }
        if (Current != null) currentRt = SensorCamera.Render(Current.cam, Current.Width, Current.Height);

        if (Time.unscaledTime < thumbsWantedUntil && feeds.Count > 0)
        {
            // any feed without a thumbnail yet gets one now; otherwise refresh one per frame
            bool rendered = false;
            foreach (var f in feeds)
                if (f.Alive && !thumbs.ContainsKey(f.cam)) { RenderThumb(f); rendered = true; }
            if (!rendered)
            {
                thumbNext = (thumbNext + 1) % feeds.Count;
                if (feeds[thumbNext].Alive) RenderThumb(feeds[thumbNext]);
            }
        }
    }

    void RenderThumb(Feed f)
    {
        int h = Mathf.Max(16, Mathf.RoundToInt(ThumbWidth * (float)f.Height / Mathf.Max(1, f.Width)));
        if (!thumbs.TryGetValue(f.cam, out var rt) || rt == null || rt.height != h)
        {
            if (rt != null) { rt.Release(); Destroy(rt); }
            rt = new RenderTexture(ThumbWidth, h, 24, RenderTextureFormat.ARGB32) { name = f.cam.name + "_thumb" };
            rt.Create();
            thumbs[f.cam] = rt;
        }
        var prev = f.cam.targetTexture;
        f.cam.targetTexture = rt;
        f.cam.Render();
        f.cam.targetTexture = prev;
    }

    // The game view camera(s) draw nothing while a feed is shown: cull nothing, clear to black, for that render only.
    struct Saved { public Camera cam; public int mask; public CameraClearFlags clear; public Color bg; }
    readonly List<Saved> masked = new List<Saved>();

    void PreCull(Camera c)
    {
        if (Current == null || c.targetTexture != null || c.cameraType != CameraType.Game) return;
        masked.Add(new Saved { cam = c, mask = c.cullingMask, clear = c.clearFlags, bg = c.backgroundColor });
        c.cullingMask = 0;
        c.clearFlags = CameraClearFlags.SolidColor;
        c.backgroundColor = Color.black;
    }

    void PostRender(Camera c)
    {
        for (int i = masked.Count - 1; i >= 0; i--)
        {
            if (masked[i].cam != c) continue;
            Restore(masked[i]);
            masked.RemoveAt(i);
        }
    }

    void RestoreAll()
    {
        foreach (var s in masked) Restore(s);
        masked.Clear();
    }

    static void Restore(Saved s)
    {
        if (s.cam == null) return;
        s.cam.cullingMask = s.mask;
        s.cam.clearFlags = s.clear;
        s.cam.backgroundColor = s.bg;
    }

    void OnGUI()
    {
        GUI.depth = 100;   // under every other OnGUI (HUDs, menu)
        if (Event.current.type == EventType.Repaint) DrawImage();
    }

    /// <summary>The feed, letterboxed over the whole screen (black around it). SimMenu also calls it for pictures.</summary>
    static Texture2D black;
    public void DrawImage()
    {
        if (Current == null || currentRt == null) return;
        var screen = new Rect(0, 0, Screen.width, Screen.height);
        if (black == null) { black = new Texture2D(1, 1) { hideFlags = HideFlags.DontSave }; black.SetPixel(0, 0, Color.black); black.Apply(); }
        GUI.DrawTexture(screen, black, ScaleMode.StretchToFill, false);
        GUI.DrawTexture(screen, currentRt, ScaleMode.ScaleToFit, false);
    }
}
