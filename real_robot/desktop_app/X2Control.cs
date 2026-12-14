using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Net;
using System.Net.Http;
using System.Net.Sockets;
using System.Text;
using System.Threading.Tasks;
using System.Text.RegularExpressions;
using System.Web.Script.Serialization;
using System.Windows.Forms;

namespace X2Desktop
{
    internal static class EntryPoint
    {
        [STAThread]
        private static int Main()
        {
            WindowAppearance.EnableDpi();
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            try { Application.Run(new DashboardWindow()); }
            catch (Exception error) { MessageBox.Show(error.Message, "X2 实机工作台", MessageBoxButtons.OK, MessageBoxIcon.Error); return 1; }
            return 0;
        }
    }

    internal sealed partial class DashboardWindow : Form
    {
        private const int RobotPort = 8765;
        private const string WiredHost = "10.0.1.41", WifiHost = "192.168.31.149";
        private string robotHost = WiredHost;
        private string RobotAddress { get { return "agi@" + robotHost; } }
        private readonly string root, dashboardDir, outputDir, desktopDir;
        private readonly HttpClient http = new HttpClient(new HttpClientHandler { UseProxy = false, AllowAutoRedirect = false })
            { Timeout = TimeSpan.FromSeconds(2) };
        private readonly JavaScriptSerializer json = new JavaScriptSerializer();
        private readonly Timer timer = new Timer { Interval = 900 };
        private ProgramRun panelRun, yoloRun, containerRun, captureRun;
        private int panelPort, yoloPort;
        private bool realPanel, panelReady, panelOnline, yoloReady, pollBusy, starting, closing, closeAfterOperations;
        private Task sshReady;
        private int panelGeneration, yoloGeneration;
        private string instance, activeInstance, capturePath;
        private DateTime panelDeadline, yoloDeadline;
        private string statusText = "未连接", controlMode, yoloStatus, captureStatus, stopError;
        private string feedbackConnection;
        private bool yoloEnabled, controlAvailable, stopLatched, containerReleaseReady;
        private const string MainContainerName = "x2-xlq-dev";
        private const string ContainerListPrefix = "X2_CONTAINERS ";
        private const string PanelBlockedPrefix = "X2_PANEL_CONNECT_BLOCKED ";
        private string panelConnectError;
        private sealed class ContainerEntry
        {
            public string id { get; set; }
            public string name { get; set; }
            public string image { get; set; }
            public string owner { get; set; }
        }
        private string containerStopError, stoppingContainerName, containerInventoryHost, containerInventoryStatus;
        private ContainerEntry[] containerInventory;
        private TaskCompletionSource<string> containerInventoryReply;
        private bool CanRunContainerCommand { get { return !starting && containerRun == null; } }
        private bool StoppingMainContainer { get { return stoppingContainerName == MainContainerName; } }
        private long stopGeneration;
        private long? pendingStopGeneration;
        private DateTime stopDeadline;

        public DashboardWindow()
        {
            root = Path.GetFullPath(Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "..", "..", ".."));
            dashboardDir = Path.Combine(root, "real_robot", "x2_ultra_connector_real");
            outputDir = Path.Combine(root, "real_robot", "outputs");
            desktopDir = Path.Combine(root, "real_robot", "desktop_app");
            if (!File.Exists(Path.Combine(dashboardDir, "open_robot_panel.ps1")))
                throw new InvalidOperationException("请从项目内的 X2Control.exe 启动。桌面快捷方式可指向该程序。");
            Text = "X2 实机工作台";
            Icon = System.Drawing.Icon.ExtractAssociatedIcon(Application.ExecutablePath);
            AutoScaleDimensions = new SizeF(96, 96);
            AutoScaleMode = AutoScaleMode.Dpi;
            Font = new Font("Microsoft YaHei UI", 10);
            BackColor = appearance.Background;
            MinimumSize = new Size(850, 535);
            StartPosition = FormStartPosition.CenterScreen;
            var workArea = Screen.PrimaryScreen.WorkingArea;
            Size = new Size(Math.Min(1440, workArea.Width - 24), Math.Min(850, workArea.Height - 24));

            Controls.Add(shell);
            Shown += async (sender, e) => {
                try { await InitializeShell(); }
                catch (Exception error) { if (!closing) ShowError(error.Message); }
            };
            timer.Tick += async (sender, e) => await Poll();
            timer.Start();
        }

        private async void Connect()
        {
            starting = true;
            RefreshButtons();
            try
            {
                SetStatus("正在检查 " + robotHost + " 的本机转发…");
                if (PortOpen(RobotPort))
                {
                    var owner = await FindForwardHost();
                    if (closing) return;
                    if (owner != robotHost)
                    {
                        var holder = string.IsNullOrEmpty(owner) ? "无法确认目标地址的连接" : owner + " 的连接";
                        throw new InvalidOperationException("本机 " + RobotPort + " 已被" + holder + "占用。请先断开原转发，再连接 " + robotHost + "。");
                    }
                    var state = await Read(RobotPort, "/api/state");
                    if (Field(state, "backend") != "robot" || Field(state, "mode") != "web" ||
                        string.IsNullOrWhiteSpace(Field(state, "instance_id")) ||
                        !CaptureSummary.IsTrue(CaptureSummary.Get(CaptureSummary.Get(state, "publisher_control"), "teleop_interlock")))
                        throw new InvalidOperationException("本机 8765 转发的服务未通过工作台控制面板检查。");
                    if (closing) return;
                    panelPort = RobotPort;
                    realPanel = true;
                    panelDeadline = DateTime.UtcNow.AddSeconds(15);
                    Log("实机", "复用 " + robotHost + " 的本机转发 · " + RobotPort);
                }
                else RunSsh(true);
                ShowView("control");
            }
            catch (Exception error) { if (!closing) { SetStatus("未连接"); ShowError(error.Message); } }
            finally { starting = false; if (!closing) RefreshButtons(); }
        }

        private static async Task<string> FindForwardHost()
        {
            // Match the listening process itself so a previous connection cannot mask a new address selection.
            const string script = @"
$listener = Get-NetTCPConnection -State Listen -LocalAddress '127.0.0.1' -LocalPort 8765 -ErrorAction SilentlyContinue
if (@($listener).Count -ne 1) { exit }
$process = Get-CimInstance Win32_Process -Filter ('ProcessId = ' + $listener.OwningProcess)
if ($process.Name -eq 'ssh.exe' -and
    $process.CommandLine -match '(?:^|\s)""?-L""?\s+""?127[.]0[.]0[.]1:8765:(?:127[.]0[.]0[.]1|localhost):8765""?(?=\s|$)' -and
    $process.CommandLine -match '(?:^|\s)""?agi@(10[.]0[.]1[.]41|192[.]168[.]31[.]149)""?(?=\s|$)') { $Matches[1] }
";
            var powershell = Path.Combine(Environment.SystemDirectory, "WindowsPowerShell", "v1.0", "powershell.exe");
            var encoded = Convert.ToBase64String(Encoding.Unicode.GetBytes(script));
            using (var process = Process.Start(new ProcessStartInfo(powershell, "-NoProfile -NonInteractive -EncodedCommand " + encoded)
            {
                UseShellExecute = false, CreateNoWindow = true, RedirectStandardOutput = true
            }))
            {
                var output = process.StandardOutput.ReadToEndAsync();
                if (await Task.WhenAny(output, Task.Delay(5000)) == output) return (await output).Trim();
                if (!process.HasExited) process.Kill();
                return null;
            }
        }

        private bool CanRequestContainerStop
        {
            get { return CanRunContainerCommand && (panelPort == 0 || (realPanel && panelOnline)) &&
                teleopRun == null && teleopDataRun == null && gravityRun == null &&
                wrenchCalibrationRun == null && !wrenchCalibrationPreparing && captureRun == null && !jointCaptureBusy; }
        }

        private void ListRunningContainers()
        {
            if (!CanRunContainerCommand) return;
            RunSsh(false, listContainers: true);
            containerInventoryHost = robotHost;
            containerInventory = null;
            containerInventoryStatus = "正在通过 SSH 搜索在线容器…";
        }

        private void RequestListedContainerStop(string id)
        {
            if (!CanRunContainerCommand) return;
            if (containerInventoryHost == robotHost && containerInventory != null)
                foreach (var row in containerInventory)
                    if (row.id == id &&
                        Regex.IsMatch(row.id ?? "", @"\A[0-9a-f]{64}\z") &&
                        Regex.IsMatch(row.name ?? "", @"\A[A-Za-z0-9][A-Za-z0-9_.-]*\z"))
                    {
                        RequestContainerStop(row);
                        return;
                    }
            ShowError("请从当前实机的在线列表中选择一个容器。");
        }

        private void RequestContainerStop(ContainerEntry selected = null)
        {
            var name = selected == null ? MainContainerName : selected.name;
            bool main = name == MainContainerName;
            if (!(main ? CanRequestContainerStop : CanRunContainerCommand)) return;
            bool connected = main && realPanel && panelOnline;
            if (connected && !containerReleaseReady)
            {
                ShowError("请先确认机器人有独立支撑，在控制面板点击「关闭发布」，等显示「发布已关闭」后再停止容器。");
                return;
            }
            var id = connected ? RequireTeleopInstance() : "-";
            var host = robotHost;
            var target = name + (selected == null ? "" : " (" + selected.id.Substring(0, 12) + " · " +
                (string.IsNullOrEmpty(selected.owner) ? "无归属标签" : "dev.owner=" + selected.owner) + ")");
            if (MessageBox.Show(this,
                "即将通过 " + host + " 停止 " + target + "。" +
                (main ? "\n\n请确认机器人有独立支撑，且机载面板已关闭关节发布。" : ""),
                "停止容器", MessageBoxButtons.OKCancel, MessageBoxIcon.Warning,
                MessageBoxDefaultButton.Button2) != DialogResult.OK) return;
            if (!(main ? CanRequestContainerStop : CanRunContainerCommand) || host != robotHost) return;
            if (main && (connected ? !containerReleaseReady || id != activeInstance : panelPort != 0)) return;
            RunSsh(false, id, selected);
        }

        private void RunSsh(bool panel, string stopInstance = null, ContainerEntry selected = null, bool listContainers = false)
        {
            var id = stopInstance ?? "desktop-" + Guid.NewGuid().ToString("N");
            var action = panel ? "panel" : stopInstance != null ? "stop-container" : listContainers ? "list-containers" : "container";
            var reply = listContainers ? new TaskCompletionSource<string>() : null;
            const string stopErrorPrefix = "X2_CONTAINER_STOP_BLOCKED ";
            var args = new List<string>(ProgramRun.RobotSshOptions) { "-T" };
            if (panel) args.AddRange(new[] { "-o", "ExitOnForwardFailure=yes", "-o", "ServerAliveInterval=8", "-o", "ServerAliveCountMax=3",
                "-L", "127.0.0.1:" + RobotPort + ":127.0.0.1:" + RobotPort });
            var targetArgs = selected == null ? "" : " " + selected.id + " " + selected.name;
            args.AddRange(new[] { RobotAddress, "bash -s -- " + action + " " + RobotPort + " " + id + targetArgs });
            if (stopInstance != null) containerStopError = null;
            var script = File.ReadAllText(Path.Combine(root, "real_robot", "desktop_app", "robot_service.sh")).Replace("\r\n", "\n");
            var ssh = Path.Combine(Environment.SystemDirectory, "OpenSSH", "ssh.exe");
            var ready = new TaskCompletionSource<bool>();
            if (panel) panelConnectError = null;
            var run = ProgramRun.Start(ssh, args.ToArray(), root, line => {
                if (line == "X2_DESKTOP_PANEL_READY " + id) ready.TrySetResult(true);
                else if (panel && line.StartsWith(PanelBlockedPrefix, StringComparison.Ordinal))
                {
                    panelConnectError = line.Substring(PanelBlockedPrefix.Length);
                    Log("实机", panelConnectError);
                }
                else if (reply != null && line.StartsWith(ContainerListPrefix, StringComparison.Ordinal))
                    reply.TrySetResult(line.Substring(ContainerListPrefix.Length));
                else
                {
                    if (stopInstance != null && line.StartsWith(stopErrorPrefix, StringComparison.Ordinal))
                        containerStopError = line.Substring(stopErrorPrefix.Length);
                    Log(panel ? "实机" : "容器", line);
                }
            }, script, panel, robotSshHost: robotHost);
            if (panel)
            {
                panelRun = run;
                sshReady = ready.Task;
                panelPort = RobotPort;
                realPanel = true;
                panelDeadline = DateTime.UtcNow.AddSeconds(125);
                SetStatus("正在连接 " + robotHost + "…");
            }
            else
            {
                containerRun = run;
                containerInventoryReply = reply;
                stoppingContainerName = stopInstance == null ? null : selected == null ? MainContainerName : selected.name;
                if (stoppingContainerName != null)
                {
                    var message = "正在停止 " + stoppingContainerName + "…";
                    if (StoppingMainContainer) SetStatus(message);
                    if (containerInventoryHost == robotHost) containerInventoryStatus = message;
                }
                else if (reply == null)
                    SetStatus("正在检查 " + robotHost + " 的 xlq 容器…");
            }
        }

        private ProgramRun PowerShell(string label, string file, params string[] arguments)
        {
            var executable = Path.Combine(Environment.SystemDirectory, "WindowsPowerShell", "v1.0", "powershell.exe");
            return ProgramRun.Start(executable, new[] { "-NoProfile", "-OutputFormat", "Text", "-ExecutionPolicy", "Bypass", "-EncodedCommand",
                ProgramRun.PowerShellCommand(file, arguments) }, root, line => Log(label, line),
                robotSshHost: Array.IndexOf(arguments, "-InteractiveSsh") >= 0 ? robotHost : null);
        }

        private void StartDemo()
        {
            var port = FreePort(18765);
            var id = "desktop-" + Guid.NewGuid().ToString("N");
            panelRun = PowerShell("演示", Path.Combine(dashboardDir, "open_robot_panel.ps1"), "-Demo", "-NoBrowser", "-Port", port.ToString(), "-InstanceId", id);
            instance = id;
            realPanel = false;
            panelPort = port;
            panelDeadline = DateTime.UtcNow.AddSeconds(60);
            SetStatus("正在启动离线演示…");
            ShowView("control");
        }

        private void StartYolo()
        {
            if (gravityRun != null || wrenchCalibrationRun != null) return;
            var port = FreePort(8774);
            yoloRun = PowerShell("YOLO", Path.Combine(dashboardDir, "start_yolo_preview.ps1"),
                "-CameraUrl", Address(panelPort), "-Port", port.ToString());
            yoloPort = port;
            yoloDeadline = DateTime.UtcNow.AddSeconds(90);
            yoloStatus = "正在加载 YOLOv8n-seg v2…";
        }

        private void StartCapture(string family, string side, bool replay)
        {
            var destination = Path.Combine(outputDir, "x2_desktop_capture_" + DateTime.Now.ToString("yyyyMMdd_HHmmss_fff"));
            var args = new List<string> { "-InteractiveSsh", "-RobotHost", robotHost, "-Output", destination };
            if (replay) args.AddRange(new[] { "-ReplayFamily", family, "-PlugArm", side });
            captureRun = PowerShell("采集", Path.Combine(root, "real_robot", "active_perception_bridge", "probe_real_hand_eye.ps1"), args.ToArray());
            capturePath = destination;
            captureStatus = replay ? "正在等待同步帧，随后运行本机严格回放。" : "正在等待同步 RGB-D 和关节反馈。";
            captureResult = null;
            PostCapture();
        }

        private async Task Poll()
        {
            if (pollBusy || closing) return;
            pollBusy = true;
            try
            {
                PollGravity();
                PollTeleop();
                PollTeleopData();
                PollReplay();
                if (closeAfterOperations && gravityRun == null && wrenchCalibrationRun == null && teleopRun == null)
                {
                    BeginInvoke(new Action(Close));
                    return;
                }
                if (containerRun != null && containerRun.Exited)
                {
                    var completed = containerRun;
                    if (containerInventoryReply != null || stoppingContainerName != null)
                        await Task.Run(() => completed.DrainOutput());
                    if (closing) return;
                    var ok = Finish(ref containerRun, "容器");
                    if (containerInventoryReply != null) CompleteContainerListing(ok);
                    else if (stoppingContainerName != null)
                    {
                        var name = stoppingContainerName;
                        stoppingContainerName = null;
                        if (ok)
                        {
                            if (containerInventoryHost == robotHost && containerInventory != null)
                            {
                                containerInventory = Array.FindAll(containerInventory, row => row.name != name);
                                containerInventoryStatus = name + " 已停止。";
                            }
                            if (name == MainContainerName) ResetPanel();
                            if (panelPort == 0) SetStatus(name + " 已停止");
                        }
                        else
                        {
                            var detail = containerStopError ?? "未确认 " + name + " 停止。请查看运行日志。";
                            if (containerInventoryHost == robotHost) containerInventoryStatus = detail;
                            ShowError(detail);
                        }
                    }
                    else if (panelPort == 0) SetStatus(ok ? "xlq 容器已运行" : "容器启动失败 · 查看运行日志");
                }
                if (captureRun != null && captureRun.Exited)
                {
                    var ok = Finish(ref captureRun, "采集");
                    captureStatus = ok ? "采集已完成，可以打开输出目录。" : "采集或回放失败。请查看运行日志与已保存输出。";
                    LoadCaptureResult();
                }
                await PollPanel();
                if (!closing) await PollWrenchCalibration();
                if (!closing) await PollYolo();
            }
            catch (Exception error) { if (!closing) ShowError(error.Message); }
            finally
            {
                pollBusy = false;
                if (!closing)
                {
                    if (pendingStopGeneration.HasValue && DateTime.UtcNow >= stopDeadline)
                    {
                        pendingStopGeneration = null;
                        stopError = "未收到急停锁定回读，请检查反馈和控制面板。";
                        ShowError(stopError);
                    }
                    RefreshButtons();
                }
            }
        }

        private void CompleteContainerListing(bool ok)
        {
            var reply = containerInventoryReply;
            containerInventoryReply = null;
            try
            {
                if (ok && reply.Task.IsCompleted)
                    containerInventory = json.Deserialize<ContainerEntry[]>(reply.Task.Result);
            }
            catch (ArgumentException) { }
            catch (InvalidOperationException) { }
            containerInventoryStatus = containerInventory == null ? "搜索失败，请检查实机地址、SSH 连接和运行日志。"
                : "找到 " + containerInventory.Length + " 个在线容器。";
        }

        private async Task PollPanel()
        {
            var port = panelPort;
            var generation = panelGeneration;
            if (port == 0 || StoppingMainContainer) return;
            if (panelRun != null && panelRun.Exited)
            {
                var completed = panelRun;
                await Task.Run(() => completed.DrainOutput());
                if (closing || generation != panelGeneration || panelRun != completed) return;
                var reason = panelConnectError;
                Finish(ref panelRun, realPanel ? "实机" : "演示");
                ResetPanel();
                SetStatus(reason ?? "面板已断开 · 查看运行日志");
                return;
            }

            if (!panelReady && sshReady != null && sshReady.IsCompleted && statusText.StartsWith("正在连接", StringComparison.Ordinal))
                SetStatus("SSH 已连接 · 正在读取机载面板…");
            var state = sshReady == null || sshReady.IsCompleted ? await Read(port, "/api/state") : null;
            if (closing || generation != panelGeneration) return;
            var id = Field(state, "instance_id");
            if (Field(state, "backend") != (realPanel ? "robot" : "demo") || string.IsNullOrEmpty(id) ||
                (instance != null && instance != id) || (activeInstance != null && activeInstance != id))
            {
                panelOnline = false;
                gravitySafe = false;
                RefreshSlots();
                if (panelReady) SetStatus("面板反馈断开 · 检查连接");
                else if (DateTime.UtcNow > panelDeadline)
                {
                    ResetPanel();
                    SetStatus("面板启动超时 · 查看运行日志");
                }
                return;
            }
            if (!panelReady)
            {
                try { panelView = await Embed(true, port, () => generation == panelGeneration); }
                catch { if (generation == panelGeneration) ResetPanel(); throw; }
                if (closing || generation != panelGeneration || panelView == null) return;
                panelReady = true;
                activeInstance = id;
                Log("面板", "已连接 " + id);
            }
            panelOnline = true;
            controlMode = Field(state, "mode") == "observe" ? "只读" : ControlMode(Field(state, "active_control_mode") ?? Field(state, "selected_control_mode"));
            feedbackConnection = Field(state, "connection");
            UpdateGravityAvailability(state);
            UpdateJointCaptureAvailability(state);
            controlAvailable = CaptureSummary.IsTrue(CaptureSummary.Get(state, "control_available"));
            UpdateWrenchCalibration(state);
            UpdateStopState(state);
            UpdateTeleopAvailability(state);
            RefreshSlots();
            var publishing = CaptureSummary.Get(state, "publisher_control");
            var releaseError = CaptureSummary.Get(publishing, "release_error");
            var groups = CaptureSummary.Get(publishing, "groups") as System.Collections.IList;
            containerReleaseReady = false.Equals(CaptureSummary.Get(publishing, "enabled")) &&
                releaseError == null && groups != null && groups.Count == 0 &&
                !panelLeaseActive && false.Equals(CaptureSummary.Get(CaptureSummary.Get(state, "body_zero"), "active"));
            SetStatus((realPanel ? "实机" : "离线演示") + " · " + (Field(state, "mode") == "observe" ? "只读" : "控制面板") + " · " +
                (Field(state, "connection") == "live" ? "反馈在线" : "等待反馈") + " · " +
                (releaseError == null ? ControlState(Field(state, "control_state")) : "发布器释放未完成"));
        }

        private async Task PollYolo()
        {
            var port = yoloPort;
            var generation = yoloGeneration;
            if (port == 0) return;
            if (yoloRun.Exited || (!yoloReady && DateTime.UtcNow > yoloDeadline))
            {
                if (yoloRun.Exited) Finish(ref yoloRun, "YOLO");
                ResetYolo();
                yoloStatus = "YOLO 预览已退出或未就绪。请查看运行日志。";
                return;
            }
            var state = await Read(port, "/api/state");
            if (closing || generation != yoloGeneration || Field(state, "phase") == null || !state.ContainsKey("model")) return;
            yoloEnabled = CaptureSummary.IsTrue(CaptureSummary.Get(state, "enabled"));
            yoloStatus = Field(state, "phase");
            if (yoloReady) return;
            try { yoloView = await Embed(false, port, () => generation == yoloGeneration); }
            catch { if (generation == yoloGeneration) ResetYolo(); throw; }
            yoloReady = yoloView != null;
            RefreshSlots();
        }

        private async Task<Dictionary<string, object>> Read(int port, string path)
        {
            try { return json.Deserialize<Dictionary<string, object>>(await http.GetStringAsync(Address(port) + path)); }
            catch (HttpRequestException) { return null; }
            catch (TaskCanceledException) { return null; }
            catch (ArgumentException) { return null; }
            catch (InvalidOperationException) { return null; }
        }

        private static string Field(Dictionary<string, object> state, string key)
        {
            object value;
            return state != null && state.TryGetValue(key, out value) && value != null ? value.ToString() : null;
        }

        private static bool PortOpen(int port)
        {
            var listener = new TcpListener(IPAddress.Loopback, port) { ExclusiveAddressUse = true };
            try { listener.Start(); return false; }
            catch (SocketException) { return true; }
            finally { listener.Stop(); }
        }

        private static int FreePort(int first)
        {
            for (var port = first; port < first + 20; port++) if (!PortOpen(port)) return port;
            throw new InvalidOperationException("没有可用的本机端口。");
        }

        private static string Address(int port) { return "http://127.0.0.1:" + port; }

        private static string ControlState(string state)
        {
            switch (state)
            {
                case "armed": return "已接管";
                case "holding": return "姿态保持";
                case "observe": return "观察中";
                case "idle": return "待机";
                case "damping": return "阻尼停止";
                case "released": return "指令发布已关闭";
                case "fault": return "控制故障";
                default: return state ?? "状态未就绪";
            }
        }

        private bool Finish(ref ProgramRun run, string label)
        {
            var code = run.ExitCode;
            run.Dispose();
            run = null;
            Log(label, code == 0 ? "已结束。" : "退出码 " + code + "。请检查上方程序输出。");
            return code == 0;
        }

        private void ResetPanel()
        {
            RequestTeleopStop();
            if (teleopDataRun != null) { teleopDataRun.Dispose(); teleopDataRun = null; }
            teleopClips.Clear();
            teleopDataStatus = "连接实机面板后可查看专属容器的采集记录。";
            teleopInterlock = panelLeaseActive = containerReleaseReady = false;
            RequestGravityHold();
            StopWrenchCalibration();
            wrenchCalibrationAvailable = false;
            lastWrenchCalibrationState = wrenchCalibrationMessage = null;
            gravityApi = gravitySafe = false;
            jointCaptureAvailable = jointCaptureFresh = false;
            jointCaptureMessage = null;
            gravityStatus = null;
            panelGeneration++;
            ResetYolo();
            if (panelView != null) panelView.Dispose();
            if (panelRun != null) panelRun.Dispose();
            panelView = null;
            panelRun = null;
            panelPort = 0;
            panelReady = panelOnline = realPanel = controlAvailable = false;
            panelTab = null;
            controlMode = feedbackConnection = stopError = null;
            stopLatched = false;
            stopGeneration = 0;
            pendingStopGeneration = null;
            sshReady = null;
            instance = activeInstance = null;
            SetStatus("未连接");
        }

        private void ResetYolo()
        {
            yoloGeneration++;
            if (yoloView != null) yoloView.Dispose();
            if (yoloRun != null) yoloRun.Dispose();
            yoloView = null;
            yoloRun = null;
            yoloPort = 0;
            yoloReady = yoloEnabled = false;
            yoloStatus = null;
        }

        private void SetStatus(string message) { statusText = message; RefreshButtons(); }

        private void ShowError(string message)
        {
            Log("工作台", message);
            if (shellReady) Post(new { type = "error", message });
            else MessageBox.Show(this, message, Text, MessageBoxButtons.OK, MessageBoxIcon.Warning);
        }

        protected override void OnFormClosing(FormClosingEventArgs e)
        {
            base.OnFormClosing(e);
            if (e.Cancel) return;
            if (e.CloseReason == CloseReason.UserClosing && stoppingContainerName != null)
            {
                e.Cancel = true;
                return;
            }
            if (e.CloseReason == CloseReason.UserClosing && !closeAfterOperations && !ConfirmStopWithRecording())
            {
                e.Cancel = true;
                return;
            }
            if (gravityRun != null || wrenchCalibrationRun != null || teleopRun != null)
            {
                e.Cancel = true;
                closeAfterOperations = true;
                RequestTeleopStop();
                RequestGravityHold();
                StopWrenchCalibration();
                return;
            }
            closing = true;
            timer.Stop();
            CloseReplay();
            ResetPanel();
            if (containerRun != null) containerRun.Dispose();
            if (captureRun != null) captureRun.Dispose();
            http.Dispose();
        }
    }
}
