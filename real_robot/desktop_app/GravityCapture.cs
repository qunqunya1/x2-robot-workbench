using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;

namespace X2Desktop
{
    internal sealed partial class DashboardWindow
    {
        private ProgramRun gravityRun;
        private string gravityPath, gravityStatus, gravityReportPath, gravityBodyBlocker, gravityPayloadBlocker, gravityFault;
        private object gravityReport;
        private bool gravityApi, gravitySafe;
        private int gravityCount;

        private string GravityPython { get { return Path.Combine(root, "connector_registration", ".venv", "Scripts", "python.exe"); } }
        private bool CanStartGravity { get { return panelOnline && realPanel && panelPort == RobotPort && gravityApi && gravitySafe &&
            File.Exists(GravityPython) && gravityRun == null && wrenchCalibrationRun == null && teleopRun == null && captureRun == null && yoloPort == 0 &&
            gravityPayloadBlocker == null && gravityBodyBlocker == null; } }

        private string GravityHint
        {
            get
            {
                if (gravityRun != null && gravityStatus != null) return gravityStatus;
                if (!realPanel || !panelOnline) return "连接实机后可开始采集。";
                if (!gravityApi) return "当前机载面板尚未提供重力采集反馈接口。";
                if (!File.Exists(GravityPython)) return "未找到本机项目 Python 环境。";
                if (gravityFault != null) return "机载控制故障：" + gravityFault;
                if (!gravitySafe) return "等待关节模式、无故障保持及空闲控制权。";
                if (yoloPort != 0 || captureRun != null) return "请先结束 YOLO 或 RGB-D 采集。";
                if (gravityPayloadBlocker != null) return gravityPayloadBlocker + (gravityBodyBlocker ?? "");
                if (gravityBodyBlocker != null) return gravityBodyBlocker;
                if (gravityStatus != null) return gravityStatus;
                return "开始后会自动检查路径，再移动左肩。";
            }
        }

        private void UpdateGravityAvailability(Dictionary<string, object> state)
        {
            gravityApi = state.ContainsKey("gravity_sample");
            var phase = Field(state, "control_state");
            gravityFault = Field(state, "fault");
            gravitySafe = (phase == "idle" || phase == "holding") && Field(state, "control_owner") == null &&
                gravityFault == null && Field(state, "error") == null && Field(state, "selected_control_mode") == "joint" &&
                CaptureSummary.IsTrue(CaptureSummary.Get(state, "can_arm")) && feedbackConnection == "live";
            var body = CaptureSummary.Get(state, "body_zero");
            var bodyFault = CaptureSummary.Get(body, "fault");
            gravityBodyBlocker = bodyFault != null ? "腰腿保持故障：" + bodyFault :
                CaptureSummary.IsTrue(CaptureSummary.Get(body, "active")) && "holding_zero".Equals(CaptureSummary.Get(body, "phase")) ? null :
                "正式采集需要腰腿进入「零位保持」。请在现场确认可回零后，使用控制面板的「一键腰腿回零并保持」。";
            var payload = CaptureSummary.Get(state, "gripper_payload");
            if (AnyGravityPayload(CaptureSummary.Get(payload, "selected")))
                gravityPayloadBlocker = "空腕测试要求左右臂的「重力补偿载荷」均为「不带夹爪」。";
            else if (AnyGravityPayload(CaptureSummary.Get(payload, "active")))
                gravityPayloadBlocker = "「不带夹爪」载荷设置将在下一次接管后生效。";
            else gravityPayloadBlocker = null;
        }

        private static bool AnyGravityPayload(object sides)
        { return CaptureSummary.IsTrue(CaptureSummary.Get(sides, "left")) || CaptureSummary.IsTrue(CaptureSummary.Get(sides, "right")); }

        private void StartGravity()
        {
            if (!CanStartGravity) return;
            gravityCount = 0;
            gravityPath = Path.Combine(outputDir, "x2_desktop_gravity_" + DateTime.Now.ToString("yyyyMMdd_HHmmss_fff"));
            Directory.CreateDirectory(gravityPath);
            gravityReport = null;
            gravityReportPath = null;
            PostGravityReport();
            gravityStatus = "正在检查实测起点和六点路径…";
            var path = gravityPath;
            gravityRun = ProgramRun.Start(GravityPython, new[] { "-B", "-u", Path.Combine(desktopDir, "gravity_capture.py"),
                "run", path, panelPort.ToString(CultureInfo.InvariantCulture) }, root, line => {
                const string prefix = "GRAVITY_STATUS ";
                if (!line.StartsWith(prefix, StringComparison.Ordinal)) { Log("重力采集", line); return; }
                if (closing || IsDisposed || !IsHandleCreated) return;
                try
                {
                    BeginInvoke(new Action(() => {
                        if (closing || gravityPath != path || gravityRun == null) return;
                        var progress = json.Deserialize<Dictionary<string, object>>(line.Substring(prefix.Length));
                        gravityCount = (int)(CaptureSummary.Number(CaptureSummary.Get(progress, "count")) ?? 0);
                        gravityStatus = Field(progress, "message");
                        RefreshButtons();
                    }));
                }
                catch (InvalidOperationException) { }
            });
        }

        private void PollGravity()
        {
            if (gravityRun == null || !gravityRun.Exited) return;
            var ok = Finish(ref gravityRun, "重力采集");
            gravityStatus = ok ? "六点采集已完成。" : "测试已中止。请查看现场控制状态和运行日志。";
            if (File.Exists(Path.Combine(gravityPath, "summary.json"))) LoadGravityReport(gravityPath, true);
        }

        private void RequestGravityHold()
        {
            if (gravityRun == null) return;
            try
            {
                File.WriteAllText(Path.Combine(gravityPath, "ABORT"), "stop\n");
                gravityStatus = "正在停止并等待机载控制器回读保持…";
            }
            catch (IOException error) { ShowError("停止请求写入失败 · " + error.Message); }
            catch (UnauthorizedAccessException error) { ShowError("停止请求写入失败 · " + error.Message); }
            RefreshButtons();
        }

        private Dictionary<string, object> ReadGravityJson(string path)
        { return json.Deserialize<Dictionary<string, object>>(File.ReadAllText(path)); }

        private void RestoreGravityReport()
        {
            if (!Directory.Exists(outputDir)) return;
            var latest = Directory.EnumerateDirectories(outputDir, "x2_desktop_gravity_*")
                .Where(p => File.Exists(Path.Combine(p, "summary.json"))).OrderByDescending(p => p, StringComparer.Ordinal).FirstOrDefault();
            if (latest != null) LoadGravityReport(latest, false);
        }

        private void LoadGravityReport(string folder, bool active)
        {
            try
            {
                var summary = ReadGravityJson(Path.Combine(folder, "summary.json"));
                var imageFile = new FileInfo(Path.Combine(folder, "left_shoulder_pitch_gravity_residual.png"));
                var image = imageFile.Exists && imageFile.Length < 1100000 ? "data:image/png;base64," + Convert.ToBase64String(File.ReadAllBytes(imageFile.FullName)) : null;
                gravityReportPath = folder;
                gravityReport = new { image, intervals = CaptureSummary.Get(summary, "intervals"), failure = Field(summary, "failure") };
                if (active)
                {
                    gravityCount = (int)(CaptureSummary.Number(CaptureSummary.Get(summary, "completed")) ?? 0);
                    if (Field(summary, "failure") != null) gravityStatus = Field(summary, "failure");
                }
                PostGravityReport();
            }
            catch (Exception error) { Log("重力采集", "无法读取结果 · " + error.Message); }
        }

        private void PostGravityReport() { Post(new { type = "gravityResult", result = gravityReport }); }
    }
}
