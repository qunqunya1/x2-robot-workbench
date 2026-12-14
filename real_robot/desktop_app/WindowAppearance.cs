using System;
using System.Drawing;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Windows.Forms;

[assembly: System.Runtime.Versioning.TargetFramework(".NETFramework,Version=v4.8")]

namespace X2Desktop
{
    internal sealed class WindowAppearance
    {
        public readonly string Hex;
        public readonly bool Dark;
        public readonly Color Background;
        public Color Text { get { return Dark ? Color.FromArgb(241, 245, 253) : Color.FromArgb(15, 23, 42); } }
        public string EmbedTheme { get { return Dark ? "dark" : "light"; } }

        public WindowAppearance(string hex = "#080c16", bool dark = true)
        {
            int rgb;
            if (hex == null || hex.Length != 7 || hex[0] != '#' ||
                !int.TryParse(hex.Substring(1), NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture, out rgb))
                throw new ArgumentException("背景颜色无效。");
            Hex = hex;
            Dark = dark;
            Background = Color.FromArgb(255, Color.FromArgb(rgb));
        }

        public static void EnableDpi()
        {
            try { SetProcessDpiAwarenessContext(new IntPtr(-4)); } // Per-Monitor V2
            catch (EntryPointNotFoundException) { }
        }

        public void ApplyCaption(Form window)
        {
            if (!window.IsHandleCreated) return;
            int dark = Dark ? 1 : 0, background = ColorTranslator.ToWin32(Background), text = ColorTranslator.ToWin32(Text);
            DwmSetWindowAttribute(window.Handle, 20, ref dark, sizeof(int));
            DwmSetWindowAttribute(window.Handle, 35, ref background, sizeof(int));
            DwmSetWindowAttribute(window.Handle, 36, ref text, sizeof(int));
        }

        [DllImport("user32.dll")]
        private static extern bool SetProcessDpiAwarenessContext(IntPtr context);
        [DllImport("dwmapi.dll")]
        private static extern int DwmSetWindowAttribute(IntPtr window, int attribute, ref int value, int size);
    }
}
