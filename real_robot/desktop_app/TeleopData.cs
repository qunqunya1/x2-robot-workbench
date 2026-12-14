using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Text;
using System.Text.RegularExpressions;
using System.Windows.Forms;

namespace X2Desktop
{
    internal sealed partial class DashboardWindow
    {
        private const string RemoteTeleopLogs = "/home/agi/xlq-dev/logs/workbench-teleop/";
        private ProgramRun teleopDataRun;
        private bool teleopDataExitSeen, teleopDownloadDataset;
        private string teleopDataOperation, teleopDataDestination, teleopDownloadName, lastTeleopDownload;
        private long teleopDownloadSize;
        private string teleopDataStatus = "连接实机面板后可查看专属容器的采集记录。";
        private Dictionary<string, object> teleopDisk;
        private readonly Dictionary<string, Dictionary<string, object>> teleopClips =
            new Dictionary<string, Dictionary<string, object>>(StringComparer.Ordinal);
        private readonly Dictionary<string, int> teleopSessions = new Dictionary<string, int>(StringComparer.Ordinal);
        private readonly Dictionary<string, Dictionary<string, object>> teleopDatasets =
            new Dictionary<string, Dictionary<string, object>>(StringComparer.Ordinal);

        private bool CanBrowseTeleopData
        {
            get { return realPanel && panelOnline && teleopRun == null && teleopDataRun == null; }
        }

        private static bool ValidSession(string value)
        {
            return value != null && Regex.IsMatch(value, @"\A[0-9]{8}-[0-9]{6}-[0-9a-f]{8}\z");
        }

        private static bool ValidClip(string session, string file)
        {
            return ValidSession(session) && file != null &&
                Regex.IsMatch(file, @"\Ateleop_log_[0-9]{8}_[0-9]{6}_[0-9]{1,8}\.pkl\z");
        }

        private static bool ValidDataset(string name)
        {
            return name != null && Regex.IsMatch(name, @"\Adataset-[0-9]{8}-[0-9]{6}-[0-9a-f]{8}\z");
        }

        private void RunTeleopData(string operation, string arguments, string message)
        {
            teleopDataRun = RunTeleopSsh("--dataset " + operation + (arguments == null ? "" : " " + arguments), ReceiveTeleopDataLine);
            teleopDataExitSeen = false;
            teleopDataOperation = operation;
            teleopDataStatus = message;
        }

        private void StartTeleopData(string operation, string session, string file)
        {
            if (!CanBrowseTeleopData) return;
            if (operation == "list")
            {
                RunTeleopData("list", null, "正在读取机载采集目录…");
                teleopClips.Clear();
                teleopDatasets.Clear();
                teleopSessions.Clear();
                teleopDisk = null;
                return;
            }

            Dictionary<string, object> clip;
            if (!ValidClip(session, file) || !teleopClips.TryGetValue(session + "/" + file, out clip))
                throw new InvalidOperationException("请从当前采集列表选择一段已保存的记录。");
            if (operation == "download" || operation == "downloadExport")
            {
                bool dataset = operation == "downloadExport";
                if (dataset && !CaptureSummary.IsTrue(CaptureSummary.Get(clip, "exported"))) return;
                var name = dataset ? Path.GetFileNameWithoutExtension(file) + "_lerobot" : file;
                StartDataDownload(session, session + "/" + name, name, dataset,
                    (long)(CaptureSummary.Number(CaptureSummary.Get(clip, "size")) ?? -1));
                return;
            }

            string message;
            switch (operation)
            {
                case "inspect": message = "正在解码并检查采集记录，结果见遥操日志…"; break;
                case "preflight": message = "正在分析关节轨迹，结果见遥操日志…"; break;
                case "export": message = "正在转换为 LeRobot v3…"; break;
                case "delete":
                    if (MessageBox.Show(this, "永久删除机载原始记录？\n\n" + session + "/" + file + "\n\n已生成的数据集仍保留。",
                        "删除采集记录", MessageBoxButtons.OKCancel, MessageBoxIcon.Warning,
                        MessageBoxDefaultButton.Button2) != DialogResult.OK || !CanBrowseTeleopData) return;
                    message = "正在删除已确认的采集记录…";
                    break;
                default: throw new ArgumentException("不支持的采集操作。");
            }
            RunTeleopData(operation, session + " " + file, message);
        }

        private void StartBatchExport(Dictionary<string, object> message)
        {
            if (!CanBrowseTeleopData) return;
            var task = (Field(message, "task") ?? "").Trim();
            if (task.Length > 100 || task.IndexOfAny(new[] { '\n', '\r', '\t', '\0' }) >= 0)
                throw new ArgumentException("任务描述限 100 字的单行文字。");
            var selection = new Dictionary<string, object> { { "task", task } };
            var session = Field(message, "session");
            if (!string.IsNullOrEmpty(session))
            {
                if (!ValidSession(session) || !teleopSessions.ContainsKey(session))
                    throw new ArgumentException("请从当前列表选择采集会话。");
                selection["session"] = session;
            }
            else
            {
                var clips = CaptureSummary.Get(message, "clips") as IList;
                if (clips == null || clips.Count < 1 || clips.Count > 100)
                    throw new ArgumentException("请选择需要合并的采集段。");
                var ids = new List<string>();
                foreach (var item in clips)
                {
                    var id = item as string;
                    if (id == null || !teleopClips.ContainsKey(id))
                        throw new ArgumentException("选中的采集段不在当前列表中。");
                    ids.Add(id);
                }
                selection["clips"] = ids;
            }
            var encoded = Convert.ToBase64String(Encoding.UTF8.GetBytes(json.Serialize(selection)));
            RunTeleopData("batch", encoded, "正在合并采集段并导出 LeRobot v3…");
        }

        private void DownloadBatchDataset(string name)
        {
            if (!CanBrowseTeleopData || !ValidDataset(name) || !teleopDatasets.ContainsKey(name)) return;
            StartDataDownload(name, name, name, true, -1);
        }

        private void StartDataDownload(string label, string remote, string name, bool dataset, long size)
        {
            var folder = Path.Combine(outputDir, "x2_teleop_" + label + "_" + Guid.NewGuid().ToString("N").Substring(0, 8));
            var temporary = folder + ".partial";
            Directory.CreateDirectory(temporary);
            var scp = Path.Combine(Environment.SystemDirectory, "OpenSSH", "scp.exe");
            var parameters = new List<string>(ProgramRun.RobotSshOptions);
            if (dataset) parameters.Add("-r");
            parameters.Add(RobotAddress + ":" + RemoteTeleopLogs + remote);
            // Relative destination avoids interpreting the Windows drive colon as an SSH target.
            parameters.Add(".");
            teleopDataRun = ProgramRun.Start(scp, parameters.ToArray(), temporary, line => Log("遥操", line),
                robotSshHost: robotHost);
            teleopDataOperation = "download";
            teleopDataExitSeen = false;
            teleopDataDestination = folder;
            teleopDownloadName = name;
            teleopDownloadSize = size;
            teleopDownloadDataset = dataset;
            teleopDataStatus = dataset ? "正在下载 LeRobot 数据集…" : "正在下载原始采集记录…";
        }

        private void ReceiveTeleopDataLine(string line)
        {
            const string Prefix = "X2_TELEOP_";
            var separator = line.IndexOf(' ');
            var kind = separator > Prefix.Length && line.StartsWith(Prefix, StringComparison.Ordinal)
                ? line.Substring(Prefix.Length, separator - Prefix.Length) : "";
            if (kind != "CLIP" && kind != "EXPORT" && kind != "QUALITY" && kind != "DISK" &&
                kind != "DATASET" && kind != "DELETED" && kind != "SESSION") { Log("遥操", line); return; }
            if (closing || IsDisposed || !IsHandleCreated) return;
            if (InvokeRequired)
            {
                try { BeginInvoke(new Action(() => ReceiveTeleopDataLine(line))); }
                catch (InvalidOperationException) { }
                return;
            }
            if (teleopDataRun == null) return;
            try
            {
                var row = json.Deserialize<Dictionary<string, object>>(line.Substring(separator + 1));
                if (kind == "DISK") { teleopDisk = row; return; }
                if (kind == "SESSION")
                {
                    var name = Field(row, "name");
                    var count = CaptureSummary.Number(CaptureSummary.Get(row, "clips"));
                    if (ValidSession(name) && count.HasValue && count.Value > 0 && count.Value <= int.MaxValue)
                        teleopSessions[name] = (int)count.Value;
                    return;
                }
                if (kind == "DATASET")
                {
                    var name = Field(row, "name");
                    if (ValidDataset(name)) teleopDatasets[name] = row;
                    return;
                }
                var session = Field(row, "session");
                var file = Field(row, "file");
                if (!ValidClip(session, file)) return;
                string key = session + "/" + file;
                if (kind == "CLIP" && teleopClips.Count < 100) teleopClips[key] = row;
                if (kind == "DELETED")
                {
                    teleopClips.Remove(key);
                    int count;
                    if (teleopSessions.TryGetValue(session, out count))
                    {
                        if (count > 1) teleopSessions[session] = count - 1;
                        else teleopSessions.Remove(session);
                    }
                }
                if (kind == "EXPORT" && teleopClips.ContainsKey(key)) teleopClips[key]["exported"] = true;
                if (kind == "QUALITY" && teleopClips.ContainsKey(key)) teleopClips[key]["quality"] = row;
            }
            catch (ArgumentException) { Log("遥操", line); }
            catch (InvalidOperationException) { Log("遥操", line); }
        }

        private void PollTeleopData()
        {
            if (teleopDataRun == null || !teleopDataRun.Exited) return;
            if (!teleopDataExitSeen) { teleopDataExitSeen = true; return; }
            var ok = Finish(ref teleopDataRun, "遥操");
            if (!ok)
                teleopDataStatus = teleopDataOperation == "inspect"
                    ? "检查未通过，详情见质量摘要和遥操日志。" : "任务未完成，请查看遥操日志。";
            else if (teleopDataOperation == "list")
                teleopDataStatus = "已载入 " + teleopClips.Count + " 段记录" + (teleopClips.Count == 100 ? "（最近 100 段）" : "") + "。";
            else if (teleopDataOperation == "inspect" || teleopDataOperation == "preflight")
                teleopDataStatus = "检查完成，详细结果见遥操日志。";
            else if (teleopDataOperation == "export" || teleopDataOperation == "batch")
                teleopDataStatus = "LeRobot v3 导出完成，可下载数据集。";
            else if (teleopDataOperation == "delete")
                teleopDataStatus = "已删除所选原始记录。";
            else if (teleopDataOperation == "download")
            {
                try
                {
                    var temporary = teleopDataDestination + ".partial";
                    var downloaded = Path.Combine(temporary, teleopDownloadName);
                    var complete = teleopDownloadDataset
                        ? File.Exists(Path.Combine(downloaded, "meta", "info.json"))
                        : File.Exists(downloaded) && new FileInfo(downloaded).Length == teleopDownloadSize;
                    if (!complete) throw new IOException("下载结果未通过文件校验。");
                    Directory.Move(temporary, teleopDataDestination);
                    lastTeleopDownload = teleopDataDestination;
                    teleopDataStatus = "已下载到本机输出目录。";
                }
                catch (Exception error)
                {
                    teleopDataStatus = error.Message + " 临时文件保留在 .partial 目录。";
                    Log("遥操", teleopDataStatus);
                }
            }
        }

        private void OpenTeleopDownload()
        {
            if (lastTeleopDownload != null && Directory.Exists(lastTeleopDownload))
                Process.Start("explorer.exe", "\"" + lastTeleopDownload + "\"");
        }
    }
}
