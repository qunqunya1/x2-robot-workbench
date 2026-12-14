using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading.Tasks;

namespace X2Desktop
{
    internal sealed partial class DashboardWindow
    {
        private bool jointCaptureAvailable, jointCaptureBusy, jointCaptureFresh;
        private string jointCapturePath, jointCaptureMessage;
        private object jointCaptureResult;

        private bool CanCaptureJointPose { get { return panelOnline && jointCaptureAvailable && jointCaptureFresh &&
            !jointCaptureBusy && gravityRun == null && wrenchCalibrationRun == null && captureRun == null; } }

        private string JointCaptureHint
        {
            get
            {
                if (jointCaptureBusy) return "正在读取同一帧关节数据…";
                if (!panelOnline) return "连接面板后可采集当前姿态。";
                if (!jointCaptureAvailable) return "当前机载面板需要支持双臂关节采集的新版。";
                if (!jointCaptureFresh) return "正在等待有效的关节和模型反馈。";
                if (gravityRun != null || captureRun != null) return "等待当前采集结束。";
                return jointCaptureMessage ?? "拖到位置并停稳后，点「采集当前姿态」。";
            }
        }

        private void UpdateJointCaptureAvailability(Dictionary<string, object> state)
        {
            jointCaptureAvailable = state.ContainsKey("joint_capture_sample");
            var age = CaptureSummary.Number(CaptureSummary.Get(state, "feedback_age_ms"));
            var limit = CaptureSummary.Number(CaptureSummary.Get(state, "feedback_timeout_ms"));
            jointCaptureFresh = feedbackConnection == "live" && age.HasValue && limit.HasValue && age >= 0 && age <= limit &&
                CaptureSummary.Get(state, "joint_capture_sample") != null;
        }

        internal static Dictionary<string, object> MakeJointPoseRecord(Dictionary<string, object> state, string expectedInstance, bool isReal)
        {
            if (Field(state, "instance_id") != expectedInstance || string.IsNullOrEmpty(expectedInstance) ||
                Field(state, "backend") != (isReal ? "robot" : "demo") || Field(state, "connection") != "live")
                throw new InvalidOperationException("控制面板已断开、反馈过期或实例已变化。");
            var age = CaptureSummary.Number(CaptureSummary.Get(state, "feedback_age_ms"));
            var timeout = CaptureSummary.Number(CaptureSummary.Get(state, "feedback_timeout_ms"));
            if (!age.HasValue || !timeout.HasValue || age < 0 || age > timeout)
                throw new InvalidOperationException("当前关节快照已过期，请等实时反馈恢复。");
            var sample = CaptureSummary.Get(state, "sample");
            var stamp = CaptureSummary.Get(sample, "source_ns") as string;
            long source;
            if (!long.TryParse(stamp, NumberStyles.None, CultureInfo.InvariantCulture, out source) || source <= 0)
                throw new InvalidOperationException("缺少有效的关节时间戳。");

            var names = CaptureSummary.Get(state, "joint_names") as IList;
            var angle = CaptureSummary.Get(state, "position_rad") as IList;
            var velocity = CaptureSummary.Get(sample, "velocity_rad_s") as IList;
            var feedback = CaptureSummary.Get(sample, "effort_Nm") as IList;
            var model = CaptureSummary.Get(state, "model_gravity_Nm") as IList;
            if (new[] { names, angle, velocity, feedback, model }.Any(values => values == null || values.Count != 14))
                throw new InvalidOperationException("实机数据未包含完整的双臂 14 关节反馈。");

            var rows = new List<Dictionary<string, object>>(14);
            var seen = new HashSet<string>(StringComparer.Ordinal);
            var maxVelocity = 0.0;
            for (var i = 0; i < names.Count; i++)
            {
                var joint = names[i] as string;
                var q = CaptureSummary.Number(angle[i]);
                var dq = CaptureSummary.Number(velocity[i]);
                var effort = CaptureSummary.Number(feedback[i]);
                var gravity = CaptureSummary.Number(model[i]);
                if (joint == null || !Regex.IsMatch(joint, @"^(left|right)_[a-z_]+_joint$") || !seen.Add(joint) ||
                    !q.HasValue || !dq.HasValue || !effort.HasValue || !gravity.HasValue ||
                    double.IsInfinity(effort.Value - gravity.Value))
                    throw new InvalidOperationException("关节名称或数值无效，无法保存这帧数据。");
                maxVelocity = Math.Max(maxVelocity, Math.Abs(dq.Value));
                rows.Add(new Dictionary<string, object> {
                    {"joint", joint}, {"position_rad", q.Value}, {"position_deg", q.Value * 180.0 / Math.PI},
                    {"velocity_rad_s", dq.Value}, {"effort_Nm", effort.Value}, {"model_gravity_Nm", gravity.Value},
                    {"feedback_minus_model_Nm", effort.Value - gravity.Value}
                });
            }
            if (seen.Count(name => name.StartsWith("left_", StringComparison.Ordinal)) != 7)
                throw new InvalidOperationException("双臂关节侧别数量不匹配。");
            return new Dictionary<string, object> {
                {"captured_at", DateTimeOffset.Now.ToString("o", CultureInfo.InvariantCulture)}, {"source_ns", stamp},
                {"instance_id", expectedInstance}, {"backend", Field(state, "backend")},
                {"control_state", Field(state, "control_state")}, {"fault", Field(state, "fault")},
                {"drag_enabled", CaptureSummary.IsTrue(CaptureSummary.Get(state, "drag_enabled"))},
                {"max_velocity_rad_s", maxVelocity}, {"moving", maxVelocity > .035},
                {"effort_unit", "N·m (interface nominal)"}, {"joint_end_calibration_verified", false}, {"joints", rows}
            };
        }

        private async Task CaptureJointPose()
        {
            if (!CanCaptureJointPose) return;
            jointCaptureBusy = true;
            var generation = panelGeneration;
            var instanceId = activeInstance;
            var isReal = realPanel;
            RefreshButtons();
            try
            {
                var state = await Read(panelPort, "/api/gravity/joints");
                if (closing || generation != panelGeneration) return;
                var record = MakeJointPoseRecord(state, instanceId, isReal);
                var folder = Path.Combine(outputDir, "x2_desktop_pose_" + DateTime.Now.ToString("yyyyMMdd_HHmmss_fff") + "_" + Guid.NewGuid().ToString("N").Substring(0, 6));
                Directory.CreateDirectory(folder);
                File.WriteAllText(Path.Combine(folder, "joint_torques.csv"), JointPoseCsv(record), new UTF8Encoding(true));
                File.WriteAllText(Path.Combine(folder, "joint_torques.json"), json.Serialize(record), new UTF8Encoding(false));
                jointCapturePath = folder;
                jointCaptureResult = record;
                jointCaptureMessage = "已保存双臂 14 个关节。";
                PostJointCapture();
                Log("拖拽采集", Path.GetFileName(folder));
            }
            catch (Exception error)
            {
                jointCaptureMessage = error.Message;
                Log("拖拽采集", error.Message);
            }
            finally { jointCaptureBusy = false; RefreshButtons(); }
        }

        internal static string JointPoseCsv(Dictionary<string, object> record)
        {
            var fields = new[] { "joint", "position_rad", "position_deg", "velocity_rad_s", "model_gravity_Nm", "effort_Nm", "feedback_minus_model_Nm" };
            var output = new StringBuilder("source_ns,").AppendLine(string.Join(",", fields));
            foreach (var row in (List<Dictionary<string, object>>)record["joints"])
                output.Append(record["source_ns"]).Append(',').AppendLine(string.Join(",", fields.Select(k =>
                    row[k] is double ? ((double)row[k]).ToString("G17", CultureInfo.InvariantCulture) : (string)row[k])));
            return output.ToString();
        }

        private void RestoreJointPose()
        {
            if (!Directory.Exists(outputDir)) return;
            var latest = Directory.EnumerateDirectories(outputDir, "x2_desktop_pose_*")
                .Where(folder => File.Exists(Path.Combine(folder, "joint_torques.csv")) && File.Exists(Path.Combine(folder, "joint_torques.json")))
                .OrderByDescending(folder => folder, StringComparer.Ordinal).FirstOrDefault();
            if (latest == null) return;
            try
            {
                jointCaptureResult = json.DeserializeObject(File.ReadAllText(Path.Combine(latest, "joint_torques.json")));
                jointCapturePath = latest;
            }
            catch (IOException) { }
            catch (ArgumentException) { }
            catch (InvalidOperationException) { }
        }

        private void PostJointCapture() { Post(new { type = "jointCaptureResult", result = jointCaptureResult }); }
    }
}
