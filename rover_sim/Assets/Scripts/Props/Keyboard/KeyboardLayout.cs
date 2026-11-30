using System.Collections.Generic;
using UnityEngine;

/// <summary>One key of a layout: where it sits (key units), its keycap row profile, legends and what it types.</summary>
public class KeyDef
{
    public string id;            // unique name: "A", "1", "F5", "LShift", "Space", "Left"
    public float x, y, w = 1f;   // key units (19.05 mm) from the top-left corner of the key area; w = width
    public int row;              // OEM profile row: 0 = function row ... 5 = bottom row
    public string legend = "";   // shine-through legend (lit by the backlight)
    public string legend2 = "";  // the shifted character drawn beside it on number / symbol keys
    public string fnLegend = ""; // small printed white legend (Fn functions), not lit
    public string fnSide = "";   // small printed white legend to the right of the main one (W A S D on the arrows)
    public char ch, shiftCh;     // typed characters ('\0' = none)
    public bool stabilised => w >= 2f;
}

/// <summary>
/// Key layouts. <see cref="K552"/> = Redragon K552 KUMARA, 87-key ANSI tenkeyless, taken from the photo in the URC 2027 rules
/// (1.d.ii): legends, the Fn legends printed in white (media keys on F1-F12, arrows on W A S D and W A S D on the arrows), and the
/// REDRAGON logo panel with the lock lights above the arrow keys.
/// </summary>
public static class KeyboardLayout
{
    public const float Unit = 0.01905f;   // m, key pitch (0.75")
    /// <summary>Gap between the function row and the number row (key units). From the rules' photo: ~2.6 mm.</summary>
    public const float FRowGap = 0.14f;
    /// <summary>Gap between the main block and the navigation cluster (key units).</summary>
    public const float NavGap = 0.25f;

    /// <summary>Logo panel (REDRAGON + Caps / Scroll lock lights): x, y, w, h in key units.</summary>
    public static readonly Rect K552LogoPanel = new Rect(15f + NavGap, 3f + FRowGap, 3f, 1f);
    public const float K552Width = 15f + NavGap + 3f;    // key units
    public const float K552Depth = 6f + FRowGap;

    // Private-use characters for icons (drawn by KeyLegends)
    public const char IcoWin = '', IcoMenu = '', IcoPlay = '', IcoStop = '', IcoPrev = '', IcoNext = '',
        IcoVolDown = '', IcoVolUp = '', IcoMute = '', IcoHome = '', IcoMail = '', IcoCalc = '',
        IcoMedia = '', IcoLock = '', IcoEnter = '', IcoBackspace = '', IcoSearch = '', IcoCaps = '', IcoScroll = '';
    public const char Left = '←', Up = '↑', Right = '→', Down = '↓';

    public static List<KeyDef> K552()
    {
        var keys = new List<KeyDef>();
        float y0 = 0, y1 = 1 + FRowGap, y2 = y1 + 1, y3 = y2 + 1, y4 = y3 + 1, y5 = y4 + 1;
        float nav = 15f + NavGap;

        KeyDef K(string id, float x, float y, int row, string legend, char ch = '\0', char sh = '\0', float w = 1f)
        {
            var k = new KeyDef { id = id, x = x, y = y, w = w, row = row, legend = legend, ch = ch, shiftCh = sh };
            keys.Add(k);
            return k;
        }

        // function row: Esc, gap, F1-F4, gap, F5-F8, gap, F9-F12, then PrtSc / ScrLk / Pause
        K("Esc", 0, y0, 0, "ESC");
        string[] fn = { "" + IcoMedia, "" + IcoVolDown, "" + IcoVolUp, "" + IcoMute, "" + IcoStop, "" + IcoPrev, "" + IcoPlay, "" + IcoNext,
                        "" + IcoHome, "" + IcoMail, "" + IcoSearch, "" + IcoCalc };
        for (int i = 0; i < 12; i++)
        {
            float x = 2f + i + (i >= 4 ? 0.5f : 0) + (i >= 8 ? 0.5f : 0);
            K("F" + (i + 1), x, y0, 0, "F" + (i + 1)).fnLegend = fn[i];
        }
        K("PrtSc", nav, y0, 0, "PRTSC");
        K("ScrLk", nav + 1, y0, 0, "SCRLK");
        K("Pause", nav + 2, y0, 0, "PAUSE");

        // number row
        string nums = "`1234567890-=", shifted = "~!@#$%^&*()_+";
        for (int i = 0; i < nums.Length; i++)
        {
            var k = K(nums[i] == '`' ? "Grave" : nums[i] == '-' ? "Minus" : nums[i] == '=' ? "Equals" : nums[i].ToString(), i, y1, 1,
                      nums[i].ToString(), nums[i], shifted[i]);
            k.legend2 = shifted[i].ToString();
        }
        K("Backspace", 13, y1, 1, "" + IcoBackspace, '\b', '\b', 2f);
        K("Ins", nav, y1, 1, "INS");
        K("Home", nav + 1, y1, 1, "HOME");
        K("PgUp", nav + 2, y1, 1, "PGUP");

        // top letter row
        K("Tab", 0, y2, 2, "TAB", '\t', '\t', 1.5f);
        string top = "QWERTYUIOP";
        for (int i = 0; i < top.Length; i++) K(top[i].ToString(), 1.5f + i, y2, 2, top[i].ToString(), char.ToLowerInvariant(top[i]), top[i]);
        K("LBracket", 11.5f, y2, 2, "[", '[', '{').legend2 = "{";
        K("RBracket", 12.5f, y2, 2, "]", ']', '}').legend2 = "}";
        K("Backslash", 13.5f, y2, 2, "\\", '\\', '|', 1.5f).legend2 = "|";
        K("Del", nav, y2, 2, "DEL");
        K("End", nav + 1, y2, 2, "END");
        K("PgDn", nav + 2, y2, 2, "PGDN");

        // home row
        K("Caps", 0, y3, 3, "CAPS", '\0', '\0', 1.75f);
        string home = "ASDFGHJKL";
        for (int i = 0; i < home.Length; i++) K(home[i].ToString(), 1.75f + i, y3, 3, home[i].ToString(), char.ToLowerInvariant(home[i]), home[i]);
        K("Semicolon", 10.75f, y3, 3, ";", ';', ':').legend2 = ":";
        K("Quote", 11.75f, y3, 3, "'", '\'', '"').legend2 = "\"";
        K("Enter", 12.75f, y3, 3, "ENTER", '\n', '\n', 2.25f);

        // bottom letter row
        K("LShift", 0, y4, 4, "SHIFT", '\0', '\0', 2.25f);
        string bottom = "ZXCVBNM";
        for (int i = 0; i < bottom.Length; i++) K(bottom[i].ToString(), 2.25f + i, y4, 4, bottom[i].ToString(), char.ToLowerInvariant(bottom[i]), bottom[i]);
        K("Comma", 9.25f, y4, 4, ",", ',', '<').legend2 = "<";
        K("Period", 10.25f, y4, 4, ".", '.', '>').legend2 = ">";
        K("Slash", 11.25f, y4, 4, "/", '/', '?').legend2 = "?";
        K("RShift", 12.25f, y4, 4, "SHIFT", '\0', '\0', 2.75f);
        K("Up", nav + 1, y4, 4, "" + Up).fnSide = "W";

        // space row
        K("LCtrl", 0, y5, 5, "CTRL", '\0', '\0', 1.25f);
        K("LWin", 1.25f, y5, 5, "" + IcoWin, '\0', '\0', 1.25f).fnLegend = "" + IcoLock;
        K("LAlt", 2.5f, y5, 5, "ALT", '\0', '\0', 1.25f);
        K("Space", 3.75f, y5, 5, "_", ' ', ' ', 6.25f);
        K("RAlt", 10f, y5, 5, "ALT", '\0', '\0', 1.25f);
        K("Fn", 11.25f, y5, 5, "FN", '\0', '\0', 1.25f);
        K("Menu", 12.5f, y5, 5, "" + IcoMenu, '\0', '\0', 1.25f);
        K("RCtrl", 13.75f, y5, 5, "CTRL", '\0', '\0', 1.25f);
        K("Left", nav, y5, 5, "" + Left).fnSide = "A";
        K("Down", nav + 1, y5, 5, "" + Down).fnSide = "S";
        K("Right", nav + 2, y5, 5, "" + Right).fnSide = "D";

        // the Fn layer swaps W A S D with the arrows: white arrows printed under the letters
        foreach (var k in keys)
        {
            if (k.id == "W") k.fnLegend = "" + Up;
            if (k.id == "A") k.fnLegend = "" + Left;
            if (k.id == "S") k.fnLegend = "" + Down;
            if (k.id == "D") k.fnLegend = "" + Right;
        }
        return keys;
    }
}
