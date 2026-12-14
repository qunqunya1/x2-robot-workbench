using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace X2Desktop
{
    internal sealed partial class DashboardWindow
    {
        private ProgramRun wrenchCalibrationRun;
        private string wrenchCalibrationPath, wrenchCalibrationMessage, lastWrenchCalibrationState;
        private bool wrenchCalibrationAvailable;
        private bool wrenchCalibrationPreparing;
        private Mutex wrenchCalibrationMutex;

        private string WrenchCalibrationRunner
        { get { return Path.Combine(desktopDir, "run_wrench_calibration.ps1"); } }

        private bool CanStartWrenchCalibration
        { get { return realPanel && panelOnline && panelDocumentReady && wrenchCalibrationAvailable &&
            wrenchCalibrationRun == null && gravityRun == null && teleopRun == null && captureRun == null; } }

        private void UpdateWrenchCalibration(Dictionary<string, object> state)
        {
            var calibration = CaptureSummary.Get(state, "wrench_calibration");
            wrenchCalibrationAvailable = CaptureSummary.Get(calibration, "identity") != null &&
                "reciprocal_friction_v1".Equals(CaptureSummary.Get(calibration, "profile_acceptance")) &&
                CaptureSummary.Get(state, "joint_capture_sample") != null;
        }

        private async Task PublishWrenchCalibration()
        {
            if (!panelDocumentReady || panelView == null || closing) return;
            var current = json.Serialize(new { available = CanStartWrenchCalibration,
                busy = wrenchCalibrationRun != null, message = wrenchCalibrationMessage });
            if (current == lastWrenchCalibrationState) return;
            await panelView.CoreWebView2.ExecuteScriptAsync("window.x2WrenchCalibrationHost = " + current +
                "; window.x2PanelLayout?.refresh();");
            lastWrenchCalibrationState = current;
        }

        private async void RequestWrenchCalibration()
        {
            if (wrenchCalibrationPreparing) return;
            wrenchCalibrationPreparing = true;
            try
            {
                if (wrenchCalibrationRun != null) { StopWrenchCalibration(); return; }
                if (!CanStartWrenchCalibration) return;
                var confirmed = MessageBox.Show(this,
                    "标定会自动移动双臂。请确认机器人由独立支撑、整个活动区域已清空、双臂空载，并可随时使用实体急停。"
                    + "\n\n双臂将逐关节进行三档速度的正反向往返，并记录停稳后的方向差。通过验证的摩擦项只用于六维力显示。",
                    "确认开始关节摩擦标定", MessageBoxButtons.OKCancel, MessageBoxIcon.Warning);
                if (confirmed != DialogResult.OK || !CanStartWrenchCalibration) return;
                wrenchCalibrationMutex = new Mutex(false, @"Local\X2WorkbenchWrenchCalibration");
                try
                {
                    if (!wrenchCalibrationMutex.WaitOne(0))
                    {
                        wrenchCalibrationMutex.Dispose(); wrenchCalibrationMutex = null;
                        ShowError("另一个工作台窗口正在标定。");
                        return;
                    }
                }
                catch (AbandonedMutexException) { }
                var path = Path.Combine(outputDir, "x2_wrench_calibration_" + DateTime.Now.ToString("yyyyMMdd_HHmmss_fff"));
                Directory.CreateDirectory(path);
                wrenchCalibrationPath = path;
                wrenchCalibrationMessage = "标定已启动，正在读取实机反馈。";
                wrenchCalibrationRun = PowerShell("关节摩擦标定", WrenchCalibrationRunner,
                    "-Folder", path, "-Port", panelPort.ToString(CultureInfo.InvariantCulture));
                await PublishWrenchCalibration();
            }
            catch (Exception error)
            {
                if (wrenchCalibrationRun == null) ReleaseWrenchCalibrationLock();
                if (!closing) ShowError(error.Message);
            }
            finally { wrenchCalibrationPreparing = false; }
        }

        private void ReleaseWrenchCalibrationLock()
        {
            if (wrenchCalibrationMutex == null) return;
            wrenchCalibrationMutex.ReleaseMutex();
            wrenchCalibrationMutex.Dispose();
            wrenchCalibrationMutex = null;
        }

        private async Task PollWrenchCalibration()
        {
            if (wrenchCalibrationRun == null) { await PublishWrenchCalibration(); return; }
            var directory = wrenchCalibrationPath;
            var progressFile = Path.Combine(directory, "progress.json");
            if (File.Exists(progressFile))
            {
                var result = json.Deserialize<Dictionary<string, object>>(File.ReadAllText(progressFile));
                wrenchCalibrationMessage = Field(result, "message");
            }
            if (wrenchCalibrationRun.Exited)
            {
                var ok = Finish(ref wrenchCalibrationRun, "关节摩擦标定");
                ReleaseWrenchCalibrationLock();
                if (!ok && (wrenchCalibrationMessage == null || !wrenchCalibrationMessage.StartsWith("标定停止", StringComparison.Ordinal)))
                    wrenchCalibrationMessage = "标定已停止。请查看运行日志。";
            }
            await PublishWrenchCalibration();
        }

        private void StopWrenchCalibration()
        {
            if (wrenchCalibrationRun == null) return;
            File.WriteAllText(Path.Combine(wrenchCalibrationPath, "ABORT"), "stop\n");
            wrenchCalibrationMessage = "正在停止标定并等待保持。";
        }
    }
}
