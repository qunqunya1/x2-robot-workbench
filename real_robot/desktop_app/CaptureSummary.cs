using System;
using System.Collections;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Web.Script.Serialization;

namespace X2Desktop
{
    internal static class CaptureSummary
    {
        public static object Load(string folder)
        {
            var meta = Read(Path.Combine(folder, "metadata.json"));
            var replay = Read(Path.Combine(folder, "strict_replay", "result.json"));
            var frame = Path.Combine(folder, "strict_replay", "masks_comparison.png");
            if (!File.Exists(frame)) frame = Path.Combine(folder, "rgb.png");
            if (meta == null && replay == null && !File.Exists(frame)) return null;

            var metrics = new List<object> { Row("RGB / 深度时间差", Format(Number(Get(meta, "pair_skew_ms")), "0.000", " ms")) };
            var parts = new List<object>();
            string note = "原始同步帧";
            if (replay != null)
            {
                var checks = Get(replay, "strict", "policy", "preflight", "checks") as IDictionary<string, object>;
                var sweep = Get(checks, "cross_arm_sweep");
                var gap = Number(Get(sweep, "conservative_gap_m"));
                var minimum = Number(Get(sweep, "required_gap_m"));
                metrics.Add(Row("跨臂保守间隙", gap.HasValue
                    ? Format(gap * 1000, "0.00", " mm") + (minimum.HasValue ? " / ≥" + Format(minimum * 1000, "0.##", " mm") : "")
                    : "—"));
                metrics.Add(Row("两法兰 FK 距离", Format(FlangeDistance(replay), "0.00", " mm")));
                metrics.Add(Row("动作预检", checks == null || checks.Count == 0 ? "未生成" :
                    checks.Values.Count(check => IsTrue(Get(check, "passed"))) + " / " + checks.Count));

                foreach (var role in new[] { "plug", "socket" })
                {
                    var selected = Get(replay, "yolo", "selected", role);
                    var filter = Get(replay, "strict", "filter", role);
                    var side = Get(replay, "role_to_arm", role) as string;
                    var hasPose = Get(replay, "strict", "matched", role, "winner") != null;
                    var release = Get(replay, "strict", "gate", "parts", role, "released");
                    var conf = Number(Get(selected, "confidence"));
                    var detection = Get(replay, "yolo", "selected") == null ? "—" :
                        selected == null ? "0/1" : "1/1 · " + Format(conf, "0.000", "");
                    parts.Add(new {
                        name = (role == "plug" ? "插头" : "插座") + Side(side),
                        rows = new[] {
                            Row("分割检出 / 置信度", detection),
                            Row("滤波保留 / 输入点", CountPair(Get(filter, "kept"), Get(filter, "input"))),
                            Row("深度带峰值", Format(Number(Get(filter, "peak_m")) * 100, "0.0", " cm")),
                            Row("位姿输出 / 门控", (hasPose ? "1/1" : "0/1") +
                                (release is bool ? IsTrue(release) ? " · 放行" : " · 未放行" : " · —"))
                        }
                    });
                }
                var picked = Get(replay, "yolo", "selected");
                var joint = picked == null ? "—" : Get(picked, "plug") != null && Get(picked, "socket") != null ? "1/1" : "0/1";
                var family = Get(replay, "family") as string;
                note = (string.IsNullOrEmpty(family) ? "" : family + " · ") + "严格回放 · 双件检出 " + joint;
            }
            var commands = Number(Get(replay ?? meta, "robot_commands_sent"));
            if (commands.HasValue) note += " · 机器人指令 " + Format(commands, "0", " 次");
            return new { name = Path.GetFileName(folder), image = Preview(frame), metrics, parts, note };
        }

        private static object Read(string path)
        {
            if (!File.Exists(path)) return null;
            var serializer = new JavaScriptSerializer { MaxJsonLength = 8 * 1024 * 1024 };
            return serializer.DeserializeObject(File.ReadAllText(path));
        }

        public static object Get(object value, params string[] keys)
        {
            foreach (var key in keys)
            {
                var map = value as IDictionary<string, object>;
                if (map == null || !map.TryGetValue(key, out value)) return null;
            }
            return value;
        }

        public static bool IsTrue(object value) { return value is bool && (bool)value; }

        public static double? Number(object value)
        {
            double number;
            if (value == null || value is bool ||
                !double.TryParse(Convert.ToString(value, CultureInfo.InvariantCulture), NumberStyles.Float, CultureInfo.InvariantCulture, out number) ||
                double.IsNaN(number) || double.IsInfinity(number)) return null;
            return number;
        }

        private static object Row(string label, string value) { return new { label, value }; }
        private static string Format(double? value, string format, string unit)
        { return value.HasValue ? value.Value.ToString(format, CultureInfo.InvariantCulture) + unit : "—"; }
        private static string Side(string arm) { return arm == "left" ? " · 左臂" : arm == "right" ? " · 右臂" : ""; }
        private static string CountPair(object kept, object total)
        { return kept == null || total == null ? "—" : kept + "/" + total; }

        private static double? FlangeDistance(object replay)
        {
            var left = Get(replay, "flange_geometry", "left", "T_torso_flange") as IList;
            var right = Get(replay, "flange_geometry", "right", "T_torso_flange") as IList;
            if (left == null || right == null || left.Count < 3 || right.Count < 3) return null;
            double sum = 0;
            for (var i = 0; i < 3; i++)
            {
                var a = left[i] as IList;
                var b = right[i] as IList;
                if (a == null || b == null || a.Count < 4 || b.Count < 4) return null;
                var delta = Number(a[3]) - Number(b[3]);
                if (!delta.HasValue) return null;
                sum += delta.Value * delta.Value;
            }
            return Math.Sqrt(sum) * 1000;
        }

        private static string Preview(string file)
        {
            if (!File.Exists(file)) return null;
            using (var image = Image.FromFile(file))
            {
                var scale = Math.Min(1, 1500.0 / Math.Max(image.Width, image.Height));
                using (var thumbnail = new Bitmap(Math.Max(1, (int)(image.Width * scale)), Math.Max(1, (int)(image.Height * scale))))
                using (var graphics = Graphics.FromImage(thumbnail))
                using (var output = new MemoryStream())
                {
                    graphics.InterpolationMode = InterpolationMode.HighQualityBicubic;
                    graphics.DrawImage(image, 0, 0, thumbnail.Width, thumbnail.Height);
                    thumbnail.Save(output, ImageFormat.Jpeg);
                    return "data:image/jpeg;base64," + Convert.ToBase64String(output.ToArray());
                }
            }
        }
    }
}
