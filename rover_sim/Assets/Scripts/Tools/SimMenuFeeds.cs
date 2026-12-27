using UnityEngine;

/// <summary>
/// Camera feeds in the Esc menu (CAMERA tab, top): a live thumbnail per sensor camera; clicking one closes the menu and
/// shows that camera's ROS image full screen (CameraFeeds). GAME VIEW goes back. F6 / Shift+F6 step through them in play.
/// A caption at the bottom says which feed is on screen.
/// </summary>
public partial class SimMenu
{
    GUIStyle sFeedCaption, sFeedTitle, sFeedSub, sFeedBig, sFeedDimCentre;

    void StepFeed(int dir)
    {
        var cf = CameraFeeds.Instance;
        if (cf == null) return;
        var f = cf.Step(dir);
        if (f == null && cf.Feeds.Count == 0) Toast("NO CAMERA FEEDS IN THIS SCENE");
        else Toast(f == null ? "GAME VIEW" : $"{f.title}  {f.topic}");
    }

    void DrawFeedTiles(float width)
    {
        var cf = CameraFeeds.Instance;
        if (cf == null) return;
        if (sFeedTitle == null)
        {
            sFeedTitle = new GUIStyle(sHead) { fontSize = 14, alignment = TextAnchor.UpperLeft, clipping = TextClipping.Clip };
            sFeedSub = new GUIStyle(sSub) { clipping = TextClipping.Clip };
            sFeedBig = new GUIStyle(sFeedTitle) { alignment = TextAnchor.MiddleCenter, fontSize = 18 };
            sFeedDimCentre = new GUIStyle(sDim) { alignment = TextAnchor.MiddleCenter };
        }
        Section("CAMERA FEEDS");
        if (cf.Feeds.Count == 0) { Hint("No sensor cameras in this scene."); return; }
        cf.WantThumbnails();

        const float tileW = 216, imgH = 162, textH = 44, gap = 12;
        int perRow = Mathf.Max(1, (int)((width + gap) / (tileW + gap)));
        int n = cf.Feeds.Count + 1;   // GAME VIEW first
        for (int row = 0; row * perRow < n; row++)
        {
            GUILayout.BeginHorizontal();
            for (int k = 0; k < perRow; k++)
            {
                int i = row * perRow + k;
                if (i >= n) break;
                var r = GUILayoutUtility.GetRect(tileW, imgH + textH, GUILayout.Width(tileW), GUILayout.Height(imgH + textH));
                var f = i == 0 ? null : cf.Feeds[i - 1];
                if (FeedTile(r, imgH, f, cf)) { cf.Show(f); SetOpen(false); Toast(f == null ? "GAME VIEW" : $"{f.title}  {f.topic}"); }
                GUILayout.Space(gap);
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
            GUILayout.Space(gap);
        }
        Hint($"Click a camera to look through it: the screen shows exactly what its ROS topic gets (same render, resolution and field of view). " +
             $"{KeyName(feedKey)} steps through the feeds in play (Shift+{KeyName(feedKey)} back). Driving, the astronaut and every HUD keep working.");
    }

    /// <summary>One clickable tile: picture (or GAME VIEW), title and topic. True when clicked.</summary>
    bool FeedTile(Rect r, float imgH, CameraFeeds.Feed f, CameraFeeds cf)
    {
        bool selected = cf.Current == f || (f != null && cf.Current != null && cf.Current.cam == f.cam);
        var st = (BtnState)GUIUtility.GetStateObject(typeof(BtnState), GUIUtility.GetControlID(BtnHint, FocusType.Passive, r));
        bool hover = r.Contains(Event.current.mousePosition) && Usable;
        if (Event.current.type == EventType.Repaint) st.hover = Mathf.MoveTowards(st.hover, hover ? 1 : 0, uiDt / (hover ? 0.06f : 0.14f));
        var img = new Rect(r.x, r.y, r.width, imgH);
        Fill(img, new Color(0, 0, 0, 0.85f));
        if (f == null)
        {
            GUI.Label(new Rect(img.x, img.y + imgH / 2 - 26, img.width, 24), "GAME VIEW", sFeedBig);
            GUI.Label(new Rect(img.x, img.y + imgH / 2 + 2, img.width, 20), following ? "follow camera" : "free camera", sFeedDimCentre);
        }
        else
        {
            var tex = cf.Thumbnail(f);
            if (tex != null) GUI.DrawTexture(img, tex, ScaleMode.ScaleToFit, false);
            else GUI.Label(img, "NO SIGNAL", sFeedDimCentre);
        }
        // frame: orange = on screen, cyan = under the mouse
        var c = selected ? Orange : Color.Lerp(CyanDim, Cyan, st.hover);
        float t = selected ? 3 : 1 + st.hover;
        Fill(new Rect(img.x, img.y, img.width, t), c); Fill(new Rect(img.x, img.yMax - t, img.width, t), c);
        Fill(new Rect(img.x, img.y, t, img.height), c); Fill(new Rect(img.xMax - t, img.y, t, img.height), c);

        string title = f == null ? (selected ? "ON SCREEN" : "BACK TO THE GAME") : f.title + (string.IsNullOrEmpty(f.owner) ? "" : $"  <color=#7a9499>{f.owner}</color>");
        GUI.Label(new Rect(r.x, img.yMax + 4, r.width, 20), title, sFeedTitle);
        string sub = f == null ? "" : $"{f.topic}  {f.Width}x{f.Height}";
        GUI.Label(new Rect(r.x, img.yMax + 22, r.width, 18), sub, sFeedSub);
        return GUI.Button(r, GUIContent.none, GUIStyle.none);
    }

    /// <summary>Bottom-left, menu closed: which feed is on screen and the keys.</summary>
    void DrawFeedCaption(CameraFeeds.Feed f)
    {
        if (sFeedCaption == null) sFeedCaption = new GUIStyle(sToast) { richText = true, alignment = TextAnchor.MiddleLeft, fontSize = 13, fontStyle = FontStyle.Normal };
        string k = KeyName(feedKey);
        var c = new GUIContent($"<b>{f.title}</b>  <color=#7a9499>{f.owner}</color>   <color=#5ddcf2>{f.topic}</color>   {f.Width}x{f.Height} @ {f.Fps} Hz" +
                               $"\n<color=#7a9499>[{k}] NEXT   [SHIFT+{k}] PREVIOUS   [ESC] CAMERA > PICK A FEED</color>");
        var size = sFeedCaption.CalcSize(c);
        GUI.Label(new Rect(16, viewH - size.y - 16, size.x, size.y), c, sFeedCaption);
    }

    /// <summary>--sim-menu-shots: one picture through each feed (at most four), then the game view again.</summary>
    System.Collections.IEnumerator FeedShots(string dir)
    {
        var cf = CameraFeeds.Instance;
        if (cf == null) yield break;
        cf.Refresh();
        int count = Mathf.Min(4, cf.Feeds.Count);
        Debug.Log($"[SimMenu] camera feeds: {cf.Feeds.Count}" + (cf.Feeds.Count > 0 ? " (" + string.Join(", ", System.Linq.Enumerable.Select(cf.Feeds, f => f.title + " " + f.topic)) + ")" : ""));
        for (int i = 0; i < count; i++)
        {
            var f = cf.Feeds[i];
            cf.Show(f);
            for (int j = 0; j < 10; j++) yield return null;
            yield return Grab(dir, $"feed_{i}_{f.topic.Trim('/').Replace('/', '_')}");
        }
        cf.Show(null);
        for (int j = 0; j < 3; j++) yield return null;
    }
}
