using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using System.Windows.Forms;

namespace X2Desktop
{
    internal sealed partial class DashboardWindow
    {
        private ProgramRun teleopRun;
        private bool teleopInterlock, teleopStopRequested, teleopTerminalStatus, teleopExitSeen;
        private string teleopPhase = "idle", teleopMessage;
        private DateTime teleopDeadline;
        private int teleopGeneration;
        private Dictionary<string, object> teleopMetrics, teleopRecord;
        private bool teleopLoggingEnabled, teleopResetMode, teleopBalanceMode, panelLeaseActive;
        private string teleopStandStep;
        private string balancePoseState, balancePoseMessage;
        private DateTime teleopMetricsAt, balancePoseDeadline;
        private int picoBalancePoseSelection;
        private bool picoBalancePoseReady;

        private bool BalancePoseBusy
        {
            get { return balancePoseState == "pending" || balancePoseState == "moving" || balancePoseState == "canceling"; }
        }

        private bool BalancePoseReady
        {
            get
            {
                return teleopBalanceMode && teleopPhase == "running" && !teleopStopRequested && !BalancePoseBusy &&
                    (DateTime.UtcNow - teleopMetricsAt).TotalSeconds < 2 &&
                    CaptureSummary.IsTrue(CaptureSummary.Get(teleopMetrics, "fresh")) &&
                    CaptureSummary.Get(teleopMetrics, "arm_pose") != null;
            }
        }

        private bool CanCaptureBalancePose
        {
            get
            {
                return BalancePoseReady && CaptureSummary.Get(teleopMetrics, "arm_pose_target") != null &&
                    CaptureSummary.Get(teleopMetrics, "arm_pose_measured") != null;
            }
        }

        private bool CanRestoreBalancePose
        {
            get
            {
                var recording = Field(teleopRecord, "state");
                return BalancePoseReady && recording != "recording" && recording != "saving" && recordPending == null;
            }
        }

        private static double[] ParseBalancePoseAngles(object values)
        {
            var items = values as System.Collections.IList;
            if (items == null || items.Count != 14) return null;
            var angles = new double[14];
            for (int i = 0; i < angles.Length; i++)
            {
                var value = items[i];
                if (!(value is int || value is long || value is double || value is decimal)) return null;
                angles[i] = Convert.ToDouble(value);
                if (double.IsNaN(angles[i]) || double.IsInfinity(angles[i])) return null;
            }
            return angles;
        }

        private string EncodeBalancePose(object values, object measured)
        {
            var angles = ParseBalancePoseAngles(values);
            if (angles == null) return null;
            if (measured == null)
                return Convert.ToBase64String(Encoding.UTF8.GetBytes(json.Serialize(angles)));
            var measuredAngles = ParseBalancePoseAngles(measured);
            if (measuredAngles == null) return null;
            var pose = new { target = angles, measured = measuredAngles };
            return Convert.ToBase64String(Encoding.UTF8.GetBytes(json.Serialize(pose)));
        }

        private void SelectPicoBalancePose(object values, object measured)
        {
            if (teleopRun == null || !teleopBalanceMode || teleopPhase != "running" || teleopStopRequested) return;
            var encoded = values == null ? "-" : EncodeBalancePose(values, measured);
            if (encoded == null) return;
            picoBalancePoseReady = false;
            var token = (++picoBalancePoseSelection).ToString(CultureInfo.InvariantCulture);
            teleopRun.SendLine("pose-select " + token + " " + encoded);
            RefreshButtons();
        }

        private void RestoreBalancePose(object values, object measured)
        {
            if (!CanRestoreBalancePose || teleopRun == null) return;
            var encoded = EncodeBalancePose(values, measured);
            if (encoded == null) return;
            balancePoseState = "pending";
            balancePoseMessage = "正在发送双臂恢复请求。";
            balancePoseDeadline = DateTime.UtcNow.AddSeconds(5);
            teleopRun.SendLine("pose-restore " + encoded);
            RefreshButtons();
        }

        private void CancelBalancePose()
        {
            if (teleopRun == null || !teleopBalanceMode || teleopPhase != "running" || !BalancePoseBusy ||
                balancePoseState == "canceling") return;
            balancePoseState = "canceling";
            balancePoseMessage = "正在取消双臂恢复。";
            balancePoseDeadline = DateTime.UtcNow.AddSeconds(5);
            teleopRun.SendLine("pose-cancel");
            RefreshButtons();
        }

        private void MarkBalancePoseInterrupted()
        {
            if (!BalancePoseBusy) return;
            balancePoseState = "canceled";
            balancePoseMessage = "遥操已结束，双臂恢复已中断。";
        }

        private bool CanRequestPoseChange
        {
            get { return CanStartTeleop && panelDocumentReady && feedbackConnection == "live" && !panelLeaseActive; }
        }

        private void RequestXrReset()
        {
            if (teleopResetMode && teleopRun != null)
            {
                RequestTeleopStop();
                return;
            }
            if (!CanRequestPoseChange) return;
            var id = RequireTeleopInstance();
            if (MessageBox.Show(this,
                "XRoboToolkit 原生回零会移动双臂、头部、腰部和双腿。面板会交出关节发布权，期间面板软件急停不可用。\n\n" +
                "请确认机器人有独立支撑、活动区域已清空，且实体急停可用。",
                "XR 原生回零", MessageBoxButtons.OKCancel, MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.OK) return;
            if (!CanRequestPoseChange || id != activeInstance) return;
            LaunchTeleop("--reset " + id, true, false);
            RefreshButtons();
        }

        private string StandBlocker
        {
            get
            {
                if (!realPanel || !panelOnline || panelPort != RobotPort) return "连接实机面板后可请求稳定站立。";
                if (!teleopInterlock) return "当前机载面板尚未加载发布互锁。";
                if (stopLatched) return "机载面板急停已锁定。";
                if (panelLeaseActive) return "请先释放工作台当前的控制租约。";
                if (!CanStartTeleop) return "请等待当前控制或采集任务结束。";
                return null;
            }
        }

        private void RequestStand(bool prepare)
        {
            if (StandBlocker != null) return;
            var id = RequireTeleopInstance();
            var title = prepare ? "进入站姿预备" : "进入稳定站立";
            var condition = prepare
                ? "请确认机器人已直立、双脚着地，并保留可靠的外部支撑。进入站姿预备后，原厂位控将保持关节位置。"
                : "请确认机器人已进入站姿预备，双脚完全着地。进入稳定站立后，原厂运控将主动维持平衡。";
            if (MessageBox.Show(this, condition + "\n\n请确认活动区域已清空，实体急停可用。",
                title, MessageBoxButtons.OKCancel, MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.OK) return;
            if (StandBlocker != null || id != activeInstance) return;
            LaunchTeleop((prepare ? "--prepare-stand " : "--stand ") + id, false, false,
                standStep: prepare ? "prepare" : "stable");
            RefreshButtons();
        }

        private DateTime? recordDeadline;
        private string recordPending;

        private bool CanStartTeleop
        {
            get
            {
                return realPanel && panelOnline && panelPort == RobotPort && teleopInterlock && !stopLatched && !StoppingMainContainer &&
                    teleopRun == null && teleopDataRun == null && gravityRun == null && wrenchCalibrationRun == null && !wrenchCalibrationPreparing;
            }
        }

        private string TeleopHint
        {
            get
            {
                if (teleopMessage != null) return teleopMessage;
                if (!realPanel || !panelOnline) return "连接 xlq 的实机面板后可启动遥操。";
                if (!teleopInterlock) return "当前机载面板尚未加载遥操互锁。";
                return "打开 Pico 上的 XRoboToolkit，准备开启跟踪数据发送。";
            }
        }

        private string RequireTeleopInstance()
        {
            var id = activeInstance;
            if (id == null || !Regex.IsMatch(id, @"\A[A-Za-z0-9._-]{1,80}\z"))
                throw new InvalidOperationException("无法确认机载面板实例。");
            return id;
        }

        private void StartTeleop(object submittedSettings, bool balance = false)
        {
            if (!CanStartTeleop) return;
            var id = RequireTeleopInstance();
            var settings = submittedSettings as Dictionary<string, object> ?? new Dictionary<string, object>();
            var walking = balance && (CaptureSummary.IsTrue(CaptureSummary.Get(settings, "walking_switch")) ||
                CaptureSummary.IsTrue(CaptureSummary.Get(settings, "walking")));
            var confirmation = balance
                ? "请先通过原厂控制让 X2 进入稳定站立。确认后，工作台会请求上肢分控，Pico 接管双臂和夹爪，原厂运控继续维持平衡。\n\n请确认活动区域已清空，且实体急停可用。"
                : "遥操接管会释放面板的双臂、腰腿及夹爪发布器，并停用面板软件急停。\n\n" +
                  "请确认机器人有独立支撑、活动区域已清空，且实体急停可用。";
            if (walking) confirmation += "\n\n左手柄 X 单击切换走路，再按一次停稳并切回双臂遥操。请确认机器人行走路径已清空。";
            if (MessageBox.Show(this, confirmation, balance ? "启动原厂平衡遥操" : "启动 X2 遥操",
                MessageBoxButtons.OKCancel, MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.OK) return;
            if (!CanStartTeleop || id != activeInstance) return;

            if (balance) settings["mode"] = "balance";
            else settings.Remove("mode");
            settings.Remove("walking");
            if (walking) settings["walking_switch"] = true;
            else settings.Remove("walking_switch");
            var encoded = Convert.ToBase64String(Encoding.UTF8.GetBytes(json.Serialize(settings)));
            if (encoded.Length > 2048) throw new ArgumentException("遥操配置过长。");
            var logging = !settings.ContainsKey("logging") ||
                CaptureSummary.IsTrue(CaptureSummary.Get(settings, "logging"));
            LaunchTeleop(id + " " + encoded, false, logging, balance);
        }

        private void LaunchTeleop(string arguments, bool reset, bool logging, bool balance = false, string standStep = null)
        {
            teleopResetMode = reset;
            teleopBalanceMode = balance;
            teleopStandStep = standStep;
            teleopLoggingEnabled = logging;
            teleopMetrics = teleopRecord = null;
            balancePoseState = balancePoseMessage = null;
            picoBalancePoseReady = false;
            teleopMetricsAt = DateTime.MinValue;
            recordDeadline = null;
            recordPending = null;
            var generation = ++teleopGeneration;
            teleopStopRequested = teleopTerminalStatus = teleopExitSeen = false;
            teleopPhase = "ssh";
            teleopMessage = "正在通过 SSH 连接 " + robotHost + "…";
            teleopDeadline = DateTime.UtcNow.AddSeconds(120);
            try
            {
                teleopRun = RunTeleopSsh(arguments, line => ReceiveTeleopLine(generation, line), true);
            }
            catch
            {
                teleopPhase = "failed";
                teleopMessage = "SSH 进程未能启动。";
                throw;
            }
            Log("遥操", teleopMessage);
        }

        private ProgramRun RunTeleopSsh(string arguments, Action<string> onLine, bool keepInput = false)
        {
            var source = File.ReadAllText(Path.Combine(desktopDir, "teleop_ssh.sh")).Replace("\r\n", "\n");
            var script = Convert.ToBase64String(Encoding.UTF8.GetBytes(source));
            var command = "bash -c \"$(printf %s " + script + " | base64 -d)\" teleop " + arguments;
            var ssh = Path.Combine(Environment.SystemDirectory, "OpenSSH", "ssh.exe");
            var args = new List<string>(ProgramRun.RobotSshOptions) { "-T",
                "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2",
                RobotAddress, command };
            return ProgramRun.Start(ssh, args.ToArray(), root, onLine,
                keepInput: keepInput, robotSshHost: robotHost);
        }

        private void ReceiveTeleopLine(int generation, string line)
        {
            var marker = line.StartsWith("X2_TELEOP_STATUS ", StringComparison.Ordinal) ? "status" :
                line.StartsWith("X2_TELEOP_TELEMETRY ", StringComparison.Ordinal) ? "telemetry" :
                line.StartsWith("X2_TELEOP_RECORD ", StringComparison.Ordinal) ? "record" :
                line.StartsWith("X2_TELEOP_POSE ", StringComparison.Ordinal) ? "pose" :
                line.StartsWith("X2_TELEOP_POSE_SELECTION ", StringComparison.Ordinal) ? "pose-selection" : null;
            if (marker == null) { Log("遥操", line); return; }
            if (closing || IsDisposed || !IsHandleCreated) return;
            if (InvokeRequired)
            {
                try { BeginInvoke(new Action(() => ReceiveTeleopLine(generation, line))); }
                catch (InvalidOperationException) { }
                return;
            }
            if (generation != teleopGeneration) return;
            try
            {
                var value = json.Deserialize<Dictionary<string, object>>(line.Substring(line.IndexOf(' ') + 1));
                if (marker == "telemetry")
                {
                    teleopMetrics = value;
                    teleopMetricsAt = DateTime.UtcNow;
                    RefreshButtons();
                    return;
                }
                if (marker == "pose-selection")
                {
                    if (Field(value, "token") == picoBalancePoseSelection.ToString(CultureInfo.InvariantCulture) &&
                        teleopPhase == "running" && !teleopStopRequested)
                    {
                        picoBalancePoseReady = CaptureSummary.IsTrue(CaptureSummary.Get(value, "ready"));
                        RefreshButtons();
                    }
                    return;
                }
                if (marker == "pose")
                {
                    balancePoseState = Field(value, "state");
                    balancePoseMessage = Field(value, "message");
                    if (!string.IsNullOrEmpty(balancePoseMessage)) Log("遥操", balancePoseMessage);
                    RefreshButtons();
                    return;
                }
                if (marker == "record")
                {
                    teleopRecord = value;
                    var recording = Field(value, "state");
                    if ((recordPending == "record-start" && recording == "recording") ||
                        (recordPending == "record-save" && (recording == "saving" || recording == "saved" || recording == "rejected")) ||
                        (recordPending == "record-discard" && recording == "discarded"))
                    {
                        recordDeadline = null;
                        recordPending = null;
                    }
                    if (recording == "saved" || recording == "rejected" || recording == "discarded")
                        Log("遥操", Field(value, "file") ?? Field(value, "message") ?? "已丢弃本段采集。");
                    RefreshButtons();
                    return;
                }
                var phase = Field(value, "phase");
                var message = Field(value, "message");
                if (string.IsNullOrEmpty(phase) || string.IsNullOrEmpty(message)) return;
                if (phase == "stopped" || phase == "failed")
                {
                    teleopTerminalStatus = true;
                    teleopMetrics = null;
                    MarkRecordingInterrupted();
                }
                if (!teleopStopRequested || teleopTerminalStatus || phase == "stopping")
                {
                    teleopPhase = phase;
                    teleopMessage = message;
                }
                Log("遥操", message);
                RefreshButtons();
            }
            catch (ArgumentException) { Log("遥操", line); }
            catch (InvalidOperationException) { Log("遥操", line); }
        }

        private void MarkRecordingInterrupted()
        {
            MarkBalancePoseInterrupted();
            picoBalancePoseReady = false;
            var state = Field(teleopRecord, "state");
            if (state == "recording" || state == "saving")
                teleopRecord = new Dictionary<string, object> { { "state", "interrupted" } };
            recordPending = null;
            recordDeadline = null;
        }

        private bool ConfirmStopWithRecording()
        {
            var state = Field(teleopRecord, "state");
            return teleopRun == null || teleopStopRequested ||
                (state != "recording" && state != "saving" && recordPending == null) || MessageBox.Show(this,
                "本段采集尚未确认保存。继续停止会中止这段采集。", "停止 X2 遥操",
                MessageBoxButtons.OKCancel, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) == DialogResult.OK;
        }

        private void StopTeleopFromPanel()
        {
            if (teleopStandStep == null && ConfirmStopWithRecording()) RequestTeleopStop();
        }

        private void RequestRecording(string action)
        {
            if (teleopRun == null || teleopPhase != "running" || teleopStopRequested || !teleopLoggingEnabled ||
                recordPending != null || (action == "record-start" && BalancePoseBusy))
                return;
            var recording = Field(teleopRecord, "state");
            if (recording == "saving" || (action == "record-start" && recording == "recording") ||
                (action != "record-start" && recording != "recording")) return;
            if (action == "record-discard" && MessageBox.Show(this, "丢弃当前未保存的采集段？", "丢弃采集",
                MessageBoxButtons.OKCancel, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) != DialogResult.OK) return;
            if (teleopRun == null || teleopPhase != "running" || teleopStopRequested ||
                Field(teleopRecord, "state") != recording) return;
            recordPending = action;
            recordDeadline = DateTime.UtcNow.AddSeconds(5);
            teleopRun.SendLine(action);
        }

        private void RequestTeleopStop()
        {
            if (teleopRun == null || teleopStopRequested || teleopTerminalStatus) return;
            teleopStopRequested = true;
            teleopPhase = "stopping";
            teleopMessage = "停止请求已发送，等待机载确认。";
            teleopDeadline = DateTime.UtcNow.AddSeconds(44);
            teleopRun.SendLine("stop");
        }

        private void PollTeleop()
        {
            if (teleopRun == null) return;
            if ((balancePoseState == "pending" || balancePoseState == "canceling") &&
                DateTime.UtcNow >= balancePoseDeadline && !teleopStopRequested)
            {
                teleopRun.SendLine("pose-cancel");
                balancePoseState = "canceling";
                balancePoseMessage = "机载恢复确认超时，正在取消。";
                balancePoseDeadline = DateTime.MaxValue;
                RefreshButtons();
            }
            if (recordDeadline.HasValue && DateTime.UtcNow >= recordDeadline.Value)
            {
                recordPending = null;
                recordDeadline = null;
                Log("遥操", "采集操作未获确认，请核对当前采集状态。");
            }
            if (teleopRun.Exited)
            {
                if (!teleopExitSeen) { teleopExitSeen = true; return; }
                Finish(ref teleopRun, "遥操");
                if (!teleopTerminalStatus)
                {
                    teleopPhase = "failed";
                    teleopMetrics = null;
                    MarkRecordingInterrupted();
                    teleopMessage = teleopStandStep != null ? "连接已关闭，未收到站立模式回读。请核对原厂运控状态。" :
                        "连接已关闭，未收到停止确认。机载心跳超时会停止当前任务，请核对面板控制权。";
                    Log("遥操", teleopMessage);
                }
                return;
            }
            if ((teleopStopRequested || teleopPhase == "ssh") && DateTime.UtcNow >= teleopDeadline)
            {
                teleopRun.Dispose();
                teleopRun = null;
                teleopGeneration++;
                teleopPhase = "failed";
                MarkRecordingInterrupted();
                teleopMetrics = null;
                teleopMessage = "机载未确认，SSH 已关闭。请等待心跳超时并核对关节发布状态。";
                Log("遥操", teleopMessage);
            }
            else if (!teleopStopRequested && !teleopTerminalStatus && teleopPhase != "ssh")
                teleopRun.SendLine("ping");
        }

        private void UpdateTeleopAvailability(Dictionary<string, object> state)
        {
            panelLeaseActive = CaptureSummary.Get(state, "control_owner") != null;
            var publishing = CaptureSummary.Get(state, "publisher_control");
            teleopInterlock = CaptureSummary.IsTrue(CaptureSummary.Get(publishing, "available")) &&
                CaptureSummary.IsTrue(CaptureSummary.Get(publishing, "teleop_interlock"));
        }
    }
}
