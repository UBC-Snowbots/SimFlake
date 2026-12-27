using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>
/// How the menus move (SimMenu's Esc menu and title page): opening, tabs, buttons, toasts, the loading screen. Rules:
/// input never waits for a picture (the menu takes and gives back the keys and the mouse at once, only the drawing catches up),
/// everything is short (open 140 ms, tabs 120 ms, hover 60-140 ms) and can be reversed half way, and at rest every pixel is what a plain
/// IMGUI menu would draw: positions are whole again and the text is sharp. Times are wall-clock (<see cref="Ease.Dt"/>).
/// Pictures for tests (<see cref="Grab"/>) are taken at rest: <see cref="SettleUi"/> finishes every move first, except in --motion-test.
/// </summary>
public partial class SimMenu
{
    /// <summary>The camera drawing the game view.</summary>
    public static Camera ViewCam => ViewCamera();

    float uiDt;                                     // this frame's, for the Repaint events
    float openT, tabT = 1, hudT = 1, pageT = 1, pickT, introT = 1;
    int tabFrom, tabDir = 1, pageDir = 1;
    bool filming;                                   // --motion-test: pictures of the moves themselves

    void MotionUpdate()
    {
        float dt = uiDt = Ease.Dt;
        viewH = Screen.height / Mathf.Clamp(Screen.height / 900f, 0.6f, 3f);
        openT = Mathf.MoveTowards(openT, open ? 1 : 0, dt / (open ? 0.14f : 0.10f));
        tabT = Mathf.MoveTowards(tabT, 1, dt / 0.12f);
        pageT = Mathf.MoveTowards(pageT, 1, dt / 0.22f);
        pickT = Mathf.MoveTowards(pickT, worldPicker && OnTitle ? 1 : 0, dt / (worldPicker ? 0.18f : 0.12f));
        if (veil < 0.5f) introT = Mathf.MoveTowards(introT, 1, dt / 0.7f);
        bool hud = !open && Actor.Current != null && !CameraFlight.Flying;
        hudT = hud ? Mathf.MoveTowards(hudT, 1, dt / 0.22f) : Actor.Current == null ? 0 : hudT;
        MoveToasts(dt);
        if (!loading) veil = Mathf.MoveTowards(veil, 0, dt / 0.5f);
    }

    /// <summary>Everything where it is going, now (pictures for tests).</summary>
    void SettleUi()
    {
        openT = open ? 1 : 0; tabT = hudT = pageT = introT = 1; pickT = worldPicker && OnTitle ? 1 : 0; veil = 0;
        for (int i = 0; i < toasts.Count; i++) { var t = toasts[i]; if (t.age > t.life) { toasts.RemoveAt(i--); continue; } t.age = Mathf.Max(t.age, ToastIn); t.y = 0; for (int k = toasts.Count - 1; k > i; k--) t.y += ToastStep; t.yv = 0; }
        toastTop = open ? 24 : viewH * 0.12f; toastTopV = 0;
        CameraFlight.Finish();
        if (TitleScreen.Instance != null) TitleScreen.Instance.Settle();
        if (sky != null) sky.FinishBlend();
        if (followCam != null && followCam.TryGetComponent(out FollowCamera f)) f.arrive = 0;
    }

    void PickTab(int i)
    {
        int now = advanced ? advTab : tab;
        if (i == now) return;
        tabFrom = now; tabDir = i > now ? 1 : -1; tabT = 0;
        if (advanced) advTab = i; else tab = i;
        scroll = Vector2.zero;
    }

    void SetAdvanced(bool on)
    {
        if (advanced == on) return;
        advanced = on; scroll = Vector2.zero;
        tabFrom = on ? advTab : tab; tabDir = on ? 1 : -1; tabT = 0;
        if (on) FindRovers();
    }

    // Everything drawn between these two is moved by d (menu units) and faded. At rest: nothing changes.
    struct Shift { public Matrix4x4 m; public Color c; }
    static Shift BeginShift(float dx, float dy, float alpha)
    {
        var s = new Shift { m = GUI.matrix, c = GUI.color };
        if (dx != 0 || dy != 0) GUI.matrix = s.m * Matrix4x4.Translate(new Vector3(dx, dy, 0));
        if (alpha < 1) GUI.color = new Color(s.c.r, s.c.g, s.c.b, s.c.a * alpha);
        return s;
    }
    static void EndShift(Shift s) { GUI.matrix = s.m; GUI.color = s.c; }

    // Coloured words in a rich text ignore GUI.color's alpha, so text can't be faded by it: it is uncovered instead, from under a sheet of
    // the panel's own colour.
    GUIStyle sSheet;
    void Cover(Rect r, float seen, bool panelShape = false)
    {
        if (seen >= 1 || Event.current.type != EventType.Repaint) return;
        if (!panelShape) { Fill(r, new Color(Ink.r, Ink.g, Ink.b, 1 - seen)); return; }
        var solid = new Color(Ink.r, Ink.g, Ink.b, 1);
        sSheet ??= new GUIStyle(sPanel) { normal = { background = Chamfer(solid, Cyan, 18, edgeWidth: 2) } };
        var old = GUI.color; GUI.color = new Color(old.r, old.g, old.b, old.a * (1 - seen));
        sSheet.Draw(r, GUIContent.none, false, false, false, false);
        GUI.color = old;
    }

    /// <summary>A part of a move of length 1 that runs from a to b, eased out (parts of one move start one after the other).</summary>
    static float Part(float t, float a, float b) => Ease.Out((t - a) / (b - a));

    // ---------------------------------------------------------------- buttons

    sealed class BtnState { public float hover, press, flash; }
    static readonly int BtnHint = "SimMenuBtn".GetHashCode(), SegHint = "SimMenuSeg".GetHashCode(), SliderHint = "SimMenuSlider".GetHashCode();
    static readonly GUIContent tmp = new GUIContent();
    static GUIContent Temp(string s) { tmp.text = s; return tmp; }
    readonly Dictionary<GUIStyle, GUIStyle> textOnly = new Dictionary<GUIStyle, GUIStyle>();

    /// <summary>The same style without its box: the text of a button whose box is being animated.</summary>
    GUIStyle TextOf(GUIStyle st)
    {
        if (textOnly.TryGetValue(st, out var t)) return t;
        t = new GUIStyle(st);
        t.normal.background = t.hover.background = t.active.background = t.focused.background = null;
        return textOnly[st] = t;
    }

    bool Btn(string text, GUIStyle st, params GUILayoutOption[] o)
    {
        var r = GUILayoutUtility.GetRect(Temp(text), st, o);
        return Btn(r, text, st);
    }

    /// <summary>GUI.Button with the box glowing up under the mouse, giving under a press and flashing when it goes off.</summary>
    bool Btn(Rect r, string text, GUIStyle st)
    {
        var e = Event.current;
        int id = GUIUtility.GetControlID(BtnHint, FocusType.Passive, r);
        switch (e.GetTypeForControl(id))
        {
            case EventType.MouseDown:
                if (GUI.enabled && e.button == 0 && r.Contains(e.mousePosition)) { GUIUtility.hotControl = id; e.Use(); }
                break;
            case EventType.MouseDrag:
                if (GUIUtility.hotControl == id) e.Use();
                break;
            case EventType.MouseUp:
                if (GUIUtility.hotControl != id) break;
                GUIUtility.hotControl = 0; e.Use();
                if (!r.Contains(e.mousePosition)) break;
                ((BtnState)GUIUtility.GetStateObject(typeof(BtnState), id)).flash = 1;
                GUI.changed = true;
                return true;
            case EventType.Repaint:
                var s = (BtnState)GUIUtility.GetStateObject(typeof(BtnState), id);
                bool over = GUI.enabled && Usable && r.Contains(e.mousePosition), hot = GUIUtility.hotControl == id;
                bool lit = hot || over && GUIUtility.hotControl == 0;
                s.hover = Mathf.MoveTowards(s.hover, lit ? 1 : 0, uiDt / (lit ? 0.06f : 0.14f));
                s.press = Mathf.MoveTowards(s.press, hot && over ? 1 : 0, uiDt / (hot ? 0.03f : 0.12f));
                s.flash = Mathf.MoveTowards(s.flash, 0, uiDt / 0.22f);
                DrawBtn(r, text, st, s.hover, s.press, s.flash);
                break;
        }
        return false;
    }

    void DrawBtn(Rect r, string text, GUIStyle st, float hover, float press, float flash)
    {
        tmp.text = text;
        if (hover <= 0 && press <= 0 && flash <= 0) { st.Draw(r, tmp, false, false, false, false); return; }
        r.y += 1.5f * press;
        st.Draw(r, GUIContent.none, false, false, false, false);
        var old = GUI.color;
        GUI.color = new Color(old.r, old.g, old.b, old.a * Ease.InOut(hover));
        st.Draw(r, GUIContent.none, true, false, false, false);
        GUI.color = old;
        float white = 0.32f * flash * flash + 0.10f * press;
        if (white > 0.003f) Fill(new Rect(r.x + 4, r.y + 4, r.width - 8, r.height - 8), new Color(1, 1, 1, white));
        var t = TextOf(st);
        var c0 = st.normal.textColor;
        t.normal.textColor = Color.Lerp(c0, st.hover.textColor, hover);
        tmp.text = text;
        t.Draw(r, tmp, false, false, false, false);
        t.normal.textColor = c0;
    }

    // ---- the chosen one of a row: its box slides over from the old choice, wiping the text's colour as it goes

    sealed class SegState { public float t = 1; public Rect from, last; }
    readonly Rect[] segRects = new Rect[24];
    GUILayoutOption[] segSize;

    int Seg(int selected, string[] options) => Seg(selected, options, null);

    int Seg(int selected, string[] options, bool[] enabled)
    {
        segSize ??= new[] { GUILayout.Height(28), GUILayout.MinWidth(56) };
        int result = selected, id = GUIUtility.GetControlID(SegHint, FocusType.Passive);
        var s = (SegState)GUIUtility.GetStateObject(typeof(SegState), id);
        bool paint = Event.current.type == EventType.Repaint;
        for (int i = 0; i < options.Length; i++)
        {
            bool was = GUI.enabled, off = enabled != null && !enabled[i];
            var old = GUI.color;
            if (off) { GUI.enabled = false; GUI.color = new Color(1, 1, 1, 0.35f * old.a); }
            var r = GUILayoutUtility.GetRect(Temp(options[i]), i == selected ? sSegOn : sSegOff, segSize);
            if (paint && i < segRects.Length) segRects[i] = r;
            if (Btn(r, options[i], i == selected && s.t >= 1 ? sSegOn : sSegOff) && i != selected) { result = i; s.from = s.last; s.t = s.last.width > 0 ? 0 : 1; }
            GUI.color = old; GUI.enabled = was;
        }
        if (paint)
        {
            if (selected >= 0 && selected < options.Length && selected < segRects.Length)
            {
                var to = segRects[selected];
                if (s.t < 1)
                {
                    s.t = Mathf.MoveTowards(s.t, 1, uiDt / 0.13f);
                    to = Slide(s.from, to, s.t);
                    Highlight(to, sSegOn, options, segRects);
                }
                s.last = to;
            }
            else { s.last = default; s.t = 1; }
        }
        return result;
    }

    static Rect Slide(Rect a, Rect b, float t)
    {
        // the leading edge goes first, the trailing one follows: it stretches a little on the way
        float lead = Ease.Out(t * 1.25f), trail = Ease.InOut(t);
        bool right = b.x >= a.x;
        float x0 = Mathf.Lerp(a.x, b.x, right ? trail : lead), x1 = Mathf.Lerp(a.xMax, b.xMax, right ? lead : trail);
        return new Rect(x0, b.y, x1 - x0, b.height);
    }

    void Highlight(Rect box, GUIStyle on, string[] texts, Rect[] rects)
    {
        on.Draw(box, GUIContent.none, false, false, false, false);
        var t = TextOf(on);
        GUI.BeginClip(box);
        for (int i = 0; i < texts.Length && i < rects.Length; i++)
        {
            var r = rects[i];
            if (r.xMax < box.x || r.x > box.xMax) continue;
            t.Draw(new Rect(r.x - box.x, r.y - box.y, r.width, r.height), Temp(texts[i]), false, false, false, false);
        }
        GUI.EndClip();
    }

    // the glow of a slider's thumb under the mouse, brighter while it is dragged
    sealed class SliderState { public float glow; public bool mine; }
    void SliderGlow(int id, Rect r, float at, bool dragging)
    {
        if (Event.current.type != EventType.Repaint) return;
        var s = (SliderState)GUIUtility.GetStateObject(typeof(SliderState), id);
        var thumb = new Rect(r.x + at * (r.width - 12), r.y, 12, 18);
        float want = dragging ? 1 : Usable && GUIUtility.hotControl == 0 && r.Contains(Event.current.mousePosition) ? 0.45f : 0;
        s.glow = Mathf.MoveTowards(s.glow, want, uiDt / 0.1f);
        if (s.glow <= 0) return;
        float g = s.glow, w = 5 * g;
        Fill(new Rect(thumb.x - w, thumb.y - w * 0.4f, thumb.width + 2 * w, thumb.height + 0.8f * w), new Color(1f, 0.68f, 0.18f, 0.22f * g));
        Fill(new Rect(thumb.x + 3, thumb.y + 3, 6, 12), new Color(1, 1, 1, 0.45f * g));
    }

    // ---------------------------------------------------------------- toasts

    sealed class ToastItem { public string text; public float age, life, y, yv; public Vector2 size; }
    readonly List<ToastItem> toasts = new List<ToastItem>();        // oldest first; the newest is on top, older ones move down
    const float ToastIn = 0.16f, ToastOut = 0.25f, ToastStep = 40f;
    float toastTop = -1, toastTopV;

    void Toast(string msg)
    {
        if (string.IsNullOrEmpty(msg)) return;
        // the same words again (a key pressed twice): that one stays longer
        if (toasts.Count > 0 && toasts[toasts.Count - 1].text == msg && toasts[toasts.Count - 1].age < toasts[toasts.Count - 1].life) { toasts[toasts.Count - 1].age = Mathf.Min(toasts[toasts.Count - 1].age, ToastIn); return; }
        foreach (var t in toasts) t.life = Mathf.Min(t.life, t.age + 1.1f);     // older news makes room
        while (toasts.Count >= 4) toasts.RemoveAt(0);
        toasts.Add(new ToastItem { text = msg, life = 3f });
    }

    void MoveToasts(float dt)
    {
        if (toasts.Count == 0) { toastTop = -1; return; }
        float top = open ? 24 : viewH * 0.12f;
        if (toastTop < 0) { toastTop = top; toastTopV = 0; }
        Ease.Spring(ref toastTop, ref toastTopV, top, 22f, dt);
        if (Mathf.Abs(toastTop - top) < 0.05f) { toastTop = top; toastTopV = 0; }
        float y = 0;
        for (int i = toasts.Count - 1; i >= 0; i--)
        {
            var t = toasts[i];
            t.age += dt;
            if (t.age > t.life + ToastOut) { toasts.RemoveAt(i); continue; }
            if (t.age <= dt * 1.5f) t.y = y;
            Ease.Spring(ref t.y, ref t.yv, y, 20f, dt);
            if (Mathf.Abs(t.y - y) < 0.05f) { t.y = y; t.yv = 0; }
            if (t.age < t.life) y += ToastStep;
        }
    }

    void DrawToasts()
    {
        for (int i = 0; i < toasts.Count; i++)
        {
            var t = toasts[i];
            if (t.size == Vector2.zero) t.size = sToast.CalcSize(new GUIContent(t.text));
            float a = Ease.Out(t.age / ToastIn), gone = Mathf.Clamp01((t.age - t.life) / ToastOut);
            float alpha = a * (1 - Ease.InOut(gone));
            if (alpha <= 0) continue;
            var s = BeginShift(0, -(1 - a) * 18 - Ease.InOut(gone) * 8, alpha);
            GUI.Label(new Rect((viewW - t.size.x) / 2, (toastTop < 0 ? viewH * 0.12f : toastTop) + t.y, t.size.x, t.size.y), Temp(t.text), sToast);
            EndShift(s);
        }
    }

    // ---------------------------------------------------------------- loading a world

    float veil = 1;                    // 0..1: the dark cover of the loading screen (1 at start-up: the first picture fades in)
    bool loading; string loadingName = ""; float loadingBar, loadingAge;
    /// <summary>A world is being loaded from the menu (its cover is still closing or the scene isn't there yet).</summary>
    public bool Loading => loading;

    /// <summary>Covers the view, loads the scene behind the cover (it keeps drawing: the bar moves), and the new world fades in.</summary>
    IEnumerator LoadBehindVeil(int buildIndex, bool follow)
    {
        loading = true; loadingBar = 0; loadingAge = 0;
        loadingName = Pretty(SceneName(buildIndex));
        yield return null;
        var before = Application.backgroundLoadingPriority;
        Application.backgroundLoadingPriority = ThreadPriority.High;
        var op = SceneManager.LoadSceneAsync(buildIndex);
        op.allowSceneActivation = false;
        // it reads the world while the cover comes down
        while (op.progress < 0.899f || veil < 1)
        {
            veil = Mathf.MoveTowards(veil, 1, Ease.Dt / 0.2f);
            loadingAge += Ease.Dt; loadingBar = Mathf.Max(loadingBar, Mathf.MoveTowards(loadingBar, op.progress / 0.9f * 0.85f, Ease.Dt * 1.5f));
            yield return null;
        }
        loadingBar = 0.92f; yield return null;                               // the full cover has been drawn: what stands still now is behind it
        // the old world's subscriptions and camera sockets go with it
        SimFlake.Ros.RosConnection.ResetForSceneChange();
        followAfterLoad = follow;
        op.allowSceneActivation = true;
        while (!op.isDone) yield return null;
        Application.backgroundLoadingPriority = before;
        loadingBar = 1;
        for (int i = 0; i < 4; i++) yield return null;                       // the rover picked on the title is swapped in, the camera is behind it
        loading = false;
        if (followCam != null && followCam.TryGetComponent(out FollowCamera f)) f.Arrive();
    }

    void DrawVeil()
    {
        if (veil <= 0) return;
        float a = Ease.InOut(veil);
        Fill(new Rect(-10, -10, viewW + 20, viewH + 20), new Color(0.006f, 0.02f, 0.03f, a));
        if (!loading) return;
        var s = BeginShift(0, (1 - a) * 14, a * a);
        const float w = 420;
        float x = (viewW - w) / 2, y = viewH / 2 - 40;
        GUI.Label(new Rect(x, y, w, 40), Temp(loadingName), sTitle);
        GUI.Label(new Rect(x + 2, y + 38, w, 18), Temp("LOADING THE WORLD"), sSub);
        Fill(new Rect(x, y + 64, w, 14), new Color(0.05f, 0.14f, 0.18f, 1));
        float bar = w * loadingBar;
        GUI.DrawTextureWithTexCoords(new Rect(x, y + 64, bar, 14), texStripes, new Rect(-loadingAge * 1.2f, 0, bar / 16f, 1));
        EndShift(s);
    }

    void MotionTestSetup() { filming = true; CameraFlight.Enabled = true; }
    void PickTitleTime(int t) => TitleScreen.Instance.SetTimeOfDay((SkyEnvironment.TimeOfDay)t, true);
}
