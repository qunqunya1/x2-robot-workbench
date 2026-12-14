using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Net.Http;
using System.Threading.Tasks;
using System.Windows.Forms;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

namespace X2Desktop
{
    internal sealed partial class DashboardWindow
    {
        private const string ShellHost = "x2-workbench.local";
        private const string ShellUrl = "https://" + ShellHost + "/index.html";
        private readonly WebView2 shell = new WebView2 { Dock = DockStyle.Fill };
        private readonly Queue<object> logHistory = new Queue<object>();
        private CoreWebView2Environment webEnvironment;
        private WebView2 panelView, yoloView;
        private WindowAppearance appearance = new WindowAppearance();
        private string embedScript, panelLayoutScript, panelLayoutCss, panelTab, lastState;
        private bool shellReady, panelDocumentReady;
        private bool sshPresent, demoPresent, weightPresent;
        private RectangleF panelSlot, yoloSlot;
        private SizeF slotViewport;
        private object captureResult;

        private bool CanStart { get { return !starting && panelPort == 0 && containerRun == null && teleopRun == null; } }
        private bool CanCapture { get { return panelOnline && realPanel && captureRun == null && gravityRun == null && wrenchCalibrationRun == null; } }
        private bool HasCapture { get { return capturePath != null && Directory.Exists(capturePath); } }
        private bool CanEstop { get { return panelOnline && controlAvailable && panelDocumentReady && panelView != null; } }
        private bool WindowVisible { get { return Visible && WindowState != FormWindowState.Minimized; } }

        private async Task InitializeShell()
        {
            var shellFolder = Path.Combine(desktopDir, "shell");
            if (!File.Exists(Path.Combine(shellFolder, "index.html"))) throw new FileNotFoundException("找不到工作台界面文件。");
            embedScript = File.ReadAllText(Path.Combine(dashboardDir, "x2_kinematics", "aimdk_bridge", "desktop_embed.js"));
            var panelAssets = Path.Combine(dashboardDir, "x2_kinematics", "aimdk_bridge", "panel_assets");
            panelLayoutScript = File.ReadAllText(Path.Combine(panelAssets, "panel_layout.js"));
            panelLayoutCss = File.ReadAllText(Path.Combine(panelAssets, "styles.css"));
            sshPresent = File.Exists(Path.Combine(Environment.SystemDirectory, "OpenSSH", "ssh.exe"));
            var userProfile = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
            var pinocchio = Path.Combine(userProfile, ".codex", "runtimes", "x2_pinocchio");
            demoPresent = File.Exists(Path.Combine(pinocchio, "micromamba.exe")) && Directory.Exists(Path.Combine(pinocchio, "env"));
            weightPresent = File.Exists(Path.Combine(root, "real_robot", "yolo", "runs", "x2_yolov8n_seg_20261128_v2", "weights", "best.pt"));
            RestoreLastCapture();
            RestoreGravityReport();
            RestoreJointPose();

            var data = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.LocalApplicationData), "X2Control", "WebView2");
            webEnvironment = await CoreWebView2Environment.CreateAsync(null, data);
            if (closing) return;
            shell.DefaultBackgroundColor = appearance.Background;
            await shell.EnsureCoreWebView2Async(webEnvironment);
            if (closing) return;
            var core = shell.CoreWebView2;
            ConfigureWebView(core, true);
            core.SetVirtualHostNameToFolderMapping(ShellHost, shellFolder, CoreWebView2HostResourceAccessKind.Deny);
            MapReplayCache(core);
            core.NavigationStarting += (sender, e) => {
                e.Cancel = !string.Equals(e.Uri, ShellUrl, StringComparison.Ordinal);
                if (!e.Cancel) shellReady = false;
            };
            core.NavigationCompleted += (sender, e) => {
                if (!e.IsSuccess && !closing) ShowError("工作台界面加载失败 · " + e.WebErrorStatus);
            };
            core.NewWindowRequested += (sender, e) => { e.Handled = true; };
            core.WebMessageReceived += OnShellMessage;
            core.Navigate(ShellUrl);
        }

        private static void ConfigureWebView(CoreWebView2 core, bool bridge)
        {
            core.Settings.IsWebMessageEnabled = bridge;
            core.Settings.AreDevToolsEnabled = false;
            core.Settings.AreDefaultContextMenusEnabled = !bridge;
            core.Settings.IsPasswordAutosaveEnabled = false;
        }

        private async void OnShellMessage(object sender, CoreWebView2WebMessageReceivedEventArgs e)
        {
            if (closing || !string.Equals(e.Source, ShellUrl, StringComparison.Ordinal)) return;
            try
            {
                var message = json.Deserialize<Dictionary<string, object>>(e.WebMessageAsJson);
                var action = Field(message, "action");
                if (CanStart && (action == "ready" || action == "selectRobotHost"))
                {
                    var host = Field(message, "robotHost");
                    if (host == WiredHost || host == WifiHost) robotHost = host;
                }
                switch (action)
                {
                    case "ready":
                        shellReady = true;
                        lastState = null;
                        foreach (var line in logHistory) Post(new { type = "log", line });
                        PostCapture();
                        PostGravityReport();
                        PostJointCapture();
                        break;
                    case "layout":
                        ReceiveLayout(message);
                        break;
                    case "themeChanged":
                        var dark = CaptureSummary.Get(message, "isDark");
                        if (dark is bool) await ApplyTheme(new WindowAppearance(Field(message, "bgHex"), (bool)dark));
                        break;
                    case "panelTab":
                        var requestedTab = Field(message, "tab");
                        if (panelOnline && panelView != null && PanelTabAllowed(requestedTab))
                        {
                            var generation = panelGeneration;
                            var changed = await panelView.CoreWebView2.ExecuteScriptAsync(
                                "window.x2PanelLayout?.selectTab(" + json.Serialize(requestedTab) + ")");
                            if (generation == panelGeneration && changed == "true") panelTab = requestedTab;
                        }
                        break;
                    case "connect": if (CanStart) Connect(); break;
                    case "container": if (CanStart) RunSsh(false); break;
                    case "stopContainer": RequestContainerStop(); break;
                    case "listContainers": ListRunningContainers(); break;
                    case "stopListedContainer": RequestListedContainerStop(Field(message, "id")); break;
                    case "demo": if (CanStart) StartDemo(); break;
                    case "disconnect": if (!StoppingMainContainer && panelPort != 0 && gravityRun == null && wrenchCalibrationRun == null && teleopRun == null) ResetPanel(); break;
                    case "startTeleop": StartTeleop(CaptureSummary.Get(message, "settings")); break;
                    case "startBalanceTeleop": StartTeleop(CaptureSummary.Get(message, "settings"), balance: true); break;
                    case "restoreBalancePose":
                        RestoreBalancePose(CaptureSummary.Get(message, "angles"), CaptureSummary.Get(message, "measured"));
                        break;
                    case "selectPicoBalancePose":
                        SelectPicoBalancePose(CaptureSummary.Get(message, "angles"), CaptureSummary.Get(message, "measured"));
                        break;
                    case "cancelBalancePose": CancelBalancePose(); break;
                    case "prepareStand": RequestStand(prepare: true); break;
                    case "stableStand": RequestStand(prepare: false); break;
                    case "stopTeleop": StopTeleopFromPanel(); break;
                    case "xrReset": RequestXrReset(); break;
                    case "recordTeleop": RequestRecording("record-start"); break;
                    case "saveTeleop": RequestRecording("record-save"); break;
                    case "discardTeleop": RequestRecording("record-discard"); break;
                    case "listTeleop": StartTeleopData("list", null, null); break;
                    case "inspectTeleop": StartTeleopData("inspect", Field(message, "session"), Field(message, "file")); break;
                    case "preflightTeleop": StartTeleopData("preflight", Field(message, "session"), Field(message, "file")); break;
                    case "exportTeleop": StartTeleopData("export", Field(message, "session"), Field(message, "file")); break;
                    case "downloadTeleop": StartTeleopData("download", Field(message, "session"), Field(message, "file")); break;
                    case "downloadTeleopExport": StartTeleopData("downloadExport", Field(message, "session"), Field(message, "file")); break;
                    case "deleteTeleop": StartTeleopData("delete", Field(message, "session"), Field(message, "file")); break;
                    case "exportTeleopBatch": StartBatchExport(message); break;
                    case "downloadTeleopBatch": DownloadBatchDataset(Field(message, "name")); break;
                    case "openTeleopDownload": OpenTeleopDownload(); break;
                    case "openReplayFolder": OpenReplayFolder(); break;
                    case "openReplayPath": OpenReplayPath(Field(message, "path")); break;
                    case "loadReplayEpisode": LoadReplayEpisode(CaptureSummary.Get(message, "episode")); break;
                    case "startYolo": if (panelOnline && yoloPort == 0 && wrenchCalibrationRun == null) StartYolo(); break;
                    case "stopYolo": if (yoloPort != 0) ResetYolo(); break;
                    case "capture":
                        if (CanCapture)
                        {
                            var family = Field(message, "family");
                            var side = Field(message, "side");
                            if (!new[] { "DT2", "DT3", "DT4", "DT6", "DT8", "DT12" }.Contains(family) || (side != "left" && side != "right"))
                                throw new ArgumentException("采集的型号或插头侧无效。");
                            StartCapture(family, side, CaptureSummary.IsTrue(CaptureSummary.Get(message, "replay")));
                        }
                        break;
                    case "openCapture":
                        if (HasCapture) Process.Start("explorer.exe", "\"" + capturePath + "\"");
                        break;
                    case "startGravity": StartGravity(); break;
                    case "captureJointPose": await CaptureJointPose(); break;
                    case "openJointPose":
                        if (jointCapturePath != null) Process.Start("explorer.exe", "\"" + jointCapturePath + "\"");
                        break;
                    case "holdGravity": RequestGravityHold(); break;
                    case "openGravity":
                        if (gravityReportPath != null) Process.Start("explorer.exe", "\"" + gravityReportPath + "\"");
                        break;
                    case "copyLogs":
                        var text = Field(message, "text");
                        if (!string.IsNullOrEmpty(text) && text.Length <= 2 * 1024 * 1024) Clipboard.SetText(text);
                        break;
                    case "clearLogs":
                        logHistory.Clear();
                        Post(new { type = "logReset" });
                        break;
                    case "estop":
                        RequestTeleopStop();
                        RequestGravityHold();
                        StopWrenchCalibration();
                        await RequestStop();
                        break;
                }
            }
            catch (Exception error) { if (!closing) ShowError(error.Message); }
            finally { if (!closing) RefreshButtons(); }
        }

        private async Task<WebView2> Embed(bool isPanel, int port, Func<bool> stillCurrent)
        {
            var site = new Uri(Address(port) + "/");
            var destination = new Uri(site, "?embed=desktop&theme=" + appearance.EmbedTheme);
            // Older robot builds route the whole request target and return 404 for a query.
            // Apply the same local presentation to their original URL without restarting them.
            try
            {
                using (var response = await http.GetAsync(destination, HttpCompletionOption.ResponseHeadersRead))
                    if (!response.IsSuccessStatusCode) destination = site;
            }
            catch (HttpRequestException) { destination = site; }
            catch (TaskCanceledException) { destination = site; }
            if (closing || !stillCurrent()) return null;

            var view = new WebView2 { TabStop = true, Visible = false, DefaultBackgroundColor = appearance.Background };
            Controls.Add(view);
            try
            {
                await view.EnsureCoreWebView2Async(webEnvironment);
                if (closing || !stillCurrent()) { view.Dispose(); return null; }
                var core = view.CoreWebView2;
                ConfigureWebView(core, false);
                core.NavigationStarting += (sender, e) => {
                    Uri target;
                    e.Cancel = !Uri.TryCreate(e.Uri, UriKind.Absolute, out target) ||
                        target.Scheme != site.Scheme || target.Host != site.Host || target.Port != site.Port;
                    if (isPanel && !e.Cancel) { panelDocumentReady = false; lastWrenchCalibrationState = null; RefreshButtons(); }
                };
                core.NavigationCompleted += async (sender, e) => {
                    if (closing || !stillCurrent()) return;
                    if (isPanel) panelDocumentReady = e.IsSuccess;
                    if (!e.IsSuccess) Log(isPanel ? "面板" : "YOLO", "嵌入页面加载失败 · " + e.WebErrorStatus);
                    else await ApplyEmbeddedTheme(view);
                    if (isPanel && e.IsSuccess) ReadPanelFragment(core.Source, site);
                    RefreshButtons();
                };
                if (isPanel) core.SourceChanged += (sender, e) => {
                    if (!closing && stillCurrent() && !e.IsNewDocument) ReadPanelFragment(core.Source, site);
                };
                core.NewWindowRequested += (sender, e) => {
                    e.Handled = true;
                    if (isPanel && e.Uri == Address(8774) + "/")
                    {
                        BeginInvoke(new Action(() => {
                            if (closing || !panelOnline) return;
                            try
                            {
                                if (yoloPort == 0) StartYolo();
                                ShowView("split");
                            }
                            catch (Exception error) { ShowError(error.Message); }
                            RefreshButtons();
                        }));
                    }
                    else if (!isPanel && e.Uri == Address(RobotPort) + "/") ShowView("control");
                };
                var warmTheme = "window.x2HostEmbedTheme = " + json.Serialize(appearance.EmbedTheme) + ";\n";
                var presentation = warmTheme + embedScript;
                if (isPanel)
                    presentation += "\nwindow.x2WrenchCalibrationHost = {available:false,busy:false};\nwindow.x2HostPanelCss = " + json.Serialize(panelLayoutCss) + ";\n" + panelLayoutScript;
                await core.AddScriptToExecuteOnDocumentCreatedAsync(presentation);
                if (closing || !stillCurrent()) { view.Dispose(); return null; }
                core.Navigate(destination.AbsoluteUri);
                view.BringToFront();
                return view;
            }
            catch { view.Dispose(); throw; }
        }

        private async Task ApplyTheme(WindowAppearance theme)
        {
            var updateEmbedded = appearance.Dark != theme.Dark;
            appearance = theme;
            BackColor = theme.Background;
            theme.ApplyCaption(this);
            if (updateEmbedded)
            {
                await ApplyEmbeddedTheme(panelView);
                await ApplyEmbeddedTheme(yoloView);
            }
        }

        private static bool PanelTabAllowed(string name)
        { return name == "overview" || name == "motion" || name == "force" || name == "camera"; }

        private void ReadPanelFragment(string source, Uri site)
        {
            const string prefix = "#x2-panel-";
            Uri uri;
            if (!Uri.TryCreate(source, UriKind.Absolute, out uri) || uri.GetLeftPart(UriPartial.Path) != site.AbsoluteUri) return;
            if (uri.Fragment == "#x2-action-wrench-calibration")
            {
                if (panelView != null && panelDocumentReady)
                {
                    panelView.CoreWebView2.ExecuteScriptAsync("window.x2PanelLayout?.selectTab('force')");
                    RequestWrenchCalibration();
                }
                return;
            }
            if (!uri.Fragment.StartsWith(prefix, StringComparison.Ordinal)) return;
            var name = uri.Fragment.Substring(prefix.Length);
            if (!PanelTabAllowed(name) || panelTab == name) return;
            panelTab = name;
            RefreshButtons();
        }

        private async Task ApplyEmbeddedTheme(WebView2 view)
        {
            if (view == null || view.IsDisposed || view.CoreWebView2 == null) return;
            try { await view.CoreWebView2.ExecuteScriptAsync("window.x2DesktopEmbed?.setTheme(" + json.Serialize(appearance.EmbedTheme) + ")"); }
            catch (InvalidOperationException) { }
            catch (System.Runtime.InteropServices.COMException) { }
        }

        private void ReceiveLayout(Dictionary<string, object> message)
        {
            var width = Dimension(CaptureSummary.Get(message, "width"));
            var height = Dimension(CaptureSummary.Get(message, "height"));
            if (width <= 0 || height <= 0) return;
            slotViewport = new SizeF(width, height);
            panelSlot = ReadSlot(CaptureSummary.Get(message, "panel"));
            yoloSlot = ReadSlot(CaptureSummary.Get(message, "yolo"));
            RefreshSlots();
        }

        private static float Dimension(object value)
        { return (float)Math.Max(0, Math.Min(10000, CaptureSummary.Number(value) ?? 0)); }

        private static RectangleF ReadSlot(object value)
        {
            return new RectangleF(
                Dimension(CaptureSummary.Get(value, "x")), Dimension(CaptureSummary.Get(value, "y")),
                Dimension(CaptureSummary.Get(value, "w")), Dimension(CaptureSummary.Get(value, "h")));
        }

        private void RefreshSlots()
        {
            Place(panelView, panelOnline ? panelSlot : RectangleF.Empty);
            Place(yoloView, yoloReady ? yoloSlot : RectangleF.Empty);
        }

        private void Place(WebView2 view, RectangleF slot)
        {
            if (view == null || view.IsDisposed) return;
            var area = shell.ClientSize;
            if (!WindowVisible || slot.IsEmpty || slotViewport.Width <= 0 || slotViewport.Height <= 0)
            {
                if (view.Visible) view.Hide();
                return;
            }
            var sx = area.Width / slotViewport.Width;
            var sy = area.Height / slotViewport.Height;
            var bounds = Rectangle.Intersect(new Rectangle(Point.Empty, area),
                Rectangle.Round(new RectangleF(slot.X * sx, slot.Y * sy, slot.Width * sx, slot.Height * sy)));
            if (view.Bounds != bounds) view.Bounds = bounds;
            if (view.Visible == bounds.IsEmpty) view.Visible = !bounds.IsEmpty;
        }

        private async Task RequestStop()
        {
            if (!CanEstop || pendingStopGeneration.HasValue) return;
            var generation = panelGeneration;
            pendingStopGeneration = stopGeneration;
            stopDeadline = DateTime.UtcNow.AddSeconds(4);
            stopError = null;
            RefreshButtons();
            try
            {
                // Invoke the existing Dashboard handler. It owns timers, token,
                // client identity, and reports whether the request reached its backend.
                var clicked = await panelView.CoreWebView2.ExecuteScriptAsync(
                    "(() => { const button = document.getElementById('emergency-stop'); if (!button || button.disabled) return false; button.click(); return true; })()");
                if (generation == panelGeneration && clicked != "true") throw new InvalidOperationException("无法调用控制面板的阻尼急停。");
            }
            catch (Exception error)
            {
                if (generation != panelGeneration || closing) return;
                pendingStopGeneration = null;
                stopError = error.Message;
                ShowError(error.Message);
            }
        }

        private void UpdateStopState(Dictionary<string, object> state)
        {
            var stop = CaptureSummary.Get(state, "emergency_stop");
            stopLatched = CaptureSummary.IsTrue(CaptureSummary.Get(stop, "latched"));
            var generation = CaptureSummary.Number(CaptureSummary.Get(stop, "generation"));
            if (generation.HasValue) stopGeneration = (long)generation.Value;
            if (stopLatched && pendingStopGeneration.HasValue && stopGeneration > pendingStopGeneration.Value)
            {
                pendingStopGeneration = null;
                stopError = null;
                Log("面板", "后端已回读急停锁定。阻尼通道状态见控制面板。");
            }
        }

        private static string ControlMode(string mode)
        { return mode == "cartesian" ? "笛卡尔阻抗" : mode == "joint" ? "关节位置 / PD" : null; }

        private void RefreshButtons()
        {
            if (!shellReady || closing) return;
            var message = json.Serialize(new {
                type = "state", state = new {
                    status = statusText, panelRunning = panelPort != 0, panelOnline, realPanel, controlMode, panelTab,
                    robotHost, robotLocalPort = RobotPort,
                    endpoint = realPanel || panelPort == 0 ? RobotAddress + " · " + RobotPort : "本机演示 · " + panelPort,
                    connection = !panelOnline ? (panelPort == 0 ? "未连接" : "等待面板") :
                        feedbackConnection == "live" ? (realPanel ? "实机在线" : "演示在线") : "反馈等待 / 过期",
                    canStart = CanStart, canCapture = CanCapture, canEstop = CanEstop,
                    canRequestContainerStop = CanRequestContainerStop, stoppingContainerName, containerReleaseReady,
                    canListContainers = CanRunContainerCommand,
                    containerInventory = containerInventoryHost == robotHost ? containerInventory : null,
                    containerInventoryStatus = containerInventoryHost == robotHost ? containerInventoryStatus : null,
                    stopPending = pendingStopGeneration.HasValue, stopLatched, stopError,
                    yoloRunning = yoloPort != 0, yoloReady, yoloEnabled, yoloStatus,
                    captureBusy = captureRun != null, captureStatus, hasCapture = HasCapture,
                    gravityAutoStart = true, gravityBusy = gravityRun != null, gravityExecuting = gravityRun != null,
                    wrenchCalibrationBusy = wrenchCalibrationRun != null, gravityCount,
                    teleopBusy = teleopRun != null, teleopPhase, teleopStatus = TeleopHint,
                    teleopMetrics, teleopRecord, teleopLoggingEnabled, recordPending,
                    balancePoseTargetCapture = true, canCaptureBalancePose = CanCaptureBalancePose,
                    canRestoreBalancePose = CanRestoreBalancePose,
                    balancePoseState, balancePoseMessage, balancePoseBusy = BalancePoseBusy, picoBalancePoseReady,
                    teleopPanelReady = teleopInterlock, teleopDataBusy = teleopDataRun != null,
                    teleopDataStatus, canBrowseTeleopData = CanBrowseTeleopData, teleopClips = teleopClips.Values.ToArray(),
                    teleopDisk, teleopDatasets = teleopDatasets.Values.ToArray(),
                    teleopSessions = teleopSessions.Select(item => new { name = item.Key, clips = item.Value }).ToArray(),
                    hasTeleopDownload = lastTeleopDownload != null,
                    replayBusy = replayRun != null, replayCatalog, replayUrl, replayStatus,
                    canStartTeleop = CanStartTeleop, canStartXrReset = CanRequestPoseChange, teleopBalanceMode,
                    canRequestStand = StandBlocker == null, standBlocker = StandBlocker,
                    teleopStandStep, standRequestBusy = teleopStandStep != null && teleopRun != null,
                    xrResetBusy = teleopResetMode && teleopRun != null,
                    canStopTeleop = teleopRun != null && teleopStandStep == null && !teleopStopRequested && !teleopTerminalStatus,
                    gravityStatus = GravityHint, canStartGravity = CanStartGravity, hasGravity = gravityReportPath != null,
                    canCaptureJointPose = CanCaptureJointPose, jointCaptureBusy, jointCaptureHint = JointCaptureHint,
                    hasJointCapture = jointCapturePath != null,
                    sshPresent, demoPresent, weightPresent, visible = WindowVisible
                }
            });
            if (message == lastState) return;
            shell.CoreWebView2.PostWebMessageAsJson(message);
            lastState = message;
        }

        private void RestoreLastCapture()
        {
            if (!Directory.Exists(outputDir)) return;
            capturePath = Directory.EnumerateDirectories(outputDir, "x2_desktop_capture_*")
                .Where(path => File.Exists(Path.Combine(path, "metadata.json")))
                .OrderByDescending(path => path, StringComparer.Ordinal).FirstOrDefault();
            if (capturePath != null) LoadCaptureResult();
        }

        private void LoadCaptureResult()
        {
            captureResult = null;
            try { if (HasCapture) captureResult = CaptureSummary.Load(capturePath); }
            catch (Exception error) { Log("采集", "质检摘要无法读取 · " + error.Message); }
            PostCapture();
        }

        private void PostCapture() { Post(new { type = "captureResult", result = captureResult }); }
        private void ShowView(string view) { Post(new { type = "showView", view }); }

        private void Post(object message)
        {
            if (shellReady && !closing) shell.CoreWebView2.PostWebMessageAsJson(json.Serialize(message));
        }

        private void Log(string source, string message)
        {
            if (closing || IsDisposed || !IsHandleCreated || string.IsNullOrEmpty(message)) return;
            if (InvokeRequired)
            {
                try { BeginInvoke(new Action(() => Log(source, message))); }
                catch (InvalidOperationException) { }
                return;
            }
            if (message.Length > 3500) message = message.Substring(0, 3500) + "…";
            var line = new { time = DateTime.Now.ToString("HH:mm:ss"), source, message };
            if (logHistory.Count >= 400) logHistory.Dequeue();
            logHistory.Enqueue(line);
            Post(new { type = "log", line });
        }

        protected override void OnHandleCreated(EventArgs e)
        {
            base.OnHandleCreated(e);
            appearance.ApplyCaption(this);
        }

        protected override void OnResize(EventArgs e)
        {
            base.OnResize(e);
            RefreshSlots();
            RefreshButtons();
        }

        protected override void OnVisibleChanged(EventArgs e)
        {
            base.OnVisibleChanged(e);
            RefreshSlots();
            RefreshButtons();
        }
    }
}
