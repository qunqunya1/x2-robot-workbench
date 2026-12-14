using System;
using System.Collections.Generic;
using System.IO;
using System.Windows.Forms;
using Microsoft.Web.WebView2.Core;

namespace X2Desktop
{
    internal sealed partial class DashboardWindow
    {
        private const string ReplayHost = "x2-teleop-replay.example";
        private ProgramRun replayRun;
        private string replayCache, replayJob, replayDataset, replayUrl;
        private string replayStatus = "选择已下载的 LeRobot v3 数据集目录。";
        private Dictionary<string, object> replayCatalog;
        private int? replayEpisode;
        private bool replayCatalogJob;
        private readonly Dictionary<string, string> replayEpisodes =
            new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);

        private void MapReplayCache(CoreWebView2 core)
        {
            replayCache = Path.Combine(Path.GetTempPath(), "X2Replay-" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(replayCache);
            core.SetVirtualHostNameToFolderMapping(ReplayHost, replayCache, CoreWebView2HostResourceAccessKind.Allow);
        }

        private void OpenReplayFolder()
        {
            if (replayRun != null) return;
            using (var dialog = new FolderBrowserDialog
            {
                Description = "选择本机的 LeRobot v3 数据集目录",
                ShowNewFolderButton = false,
                SelectedPath = replayDataset ?? lastTeleopDownload ?? ""
            })
            {
                if (dialog.ShowDialog(this) != DialogResult.OK) return;
                OpenReplayPath(dialog.SelectedPath);
            }
        }

        private void OpenReplayPath(string path)
        {
            if (replayRun != null) return;
            if (string.IsNullOrWhiteSpace(path) || !Path.IsPathRooted(path) || path.StartsWith(@"\\", StringComparison.Ordinal)
                || !Directory.Exists(path))
                throw new ArgumentException("请选择一个可访问的本地数据集目录。");
            replayDataset = Path.GetFullPath(path);
            replayCatalog = null;
            replayEpisode = null;
            PrepareReplay("catalog");
        }

        private void LoadReplayEpisode(object requested)
        {
            if (replayRun != null || replayCatalog == null) return;
            var number = CaptureSummary.Number(requested);
            if (!number.HasValue || number.Value < 0 || number.Value > int.MaxValue || number.Value != Math.Floor(number.Value))
                return;
            var episodes = CaptureSummary.Get(replayCatalog, "episodes") as System.Collections.IList;
            if (episodes == null) return;
            foreach (var item in episodes)
            {
                if (CaptureSummary.Number(CaptureSummary.Get(item, "index")) != number.Value) continue;
                replayEpisode = (int)number.Value;
                string cached;
                if (replayEpisodes.TryGetValue(ReplayCacheKey(), out cached) &&
                    File.Exists(Path.Combine(replayCache, cached, "episode.json")))
                {
                    ShowReplayEpisode(cached, true);
                    return;
                }
                PrepareReplay("episode");
                return;
            }
        }

        private string ReplayCacheKey()
        {
            return replayDataset.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar) + "|" +
                replayEpisode.Value.ToString(System.Globalization.CultureInfo.InvariantCulture);
        }

        private void ShowReplayEpisode(string folder, bool cached)
        {
            replayUrl = "https://" + ReplayHost + "/" + folder + "/episode.json";
            replayStatus = cached ? "已从本机缓存打开回放。" : "回放已就绪。";
        }

        private void PrepareReplay(string mode)
        {
            var python = Path.Combine(root, "connector_registration", ".venv", "Scripts", "python.exe");
            var dependencies = Path.Combine(desktopDir, "runtime", "replay");
            if (!File.Exists(python) || !Directory.Exists(Path.Combine(dependencies, "pyarrow")))
                throw new InvalidOperationException("本机缺少回放依赖。请运行工作台的 install_replay_deps.ps1。");
            replayUrl = null;
            replayJob = Guid.NewGuid().ToString("N");
            var output = Path.Combine(replayCache, replayJob);
            Directory.CreateDirectory(output);
            replayCatalogJob = mode == "catalog";
            replayStatus = replayCatalogJob ? "正在读取本地数据集索引…" : "正在准备同步视频和动作…";
            var script = Path.Combine(desktopDir, "teleop_replay.py");
            // Add the isolated Arrow package without changing the shared simulation environment.
            var bootstrap = "import runpy,sys;sys.path.insert(0,sys.argv.pop(1));runpy.run_path(sys.argv.pop(1),run_name='replay_bootstrap').get('main')()";
            var args = new List<string> { "-X", "utf8", "-u", "-c", bootstrap, dependencies, script, mode, replayDataset, output };
            if (!replayCatalogJob) args.Add(replayEpisode.Value.ToString(System.Globalization.CultureInfo.InvariantCulture));
            replayRun = ProgramRun.Start(python, args.ToArray(), root, line => Log("遥操", line));
        }

        private void PollReplay()
        {
            if (replayRun == null || !replayRun.Exited) return;
            if (!Finish(ref replayRun, "遥操"))
            {
                replayStatus = "回放准备失败，请查看遥操日志。";
                return;
            }
            var output = Path.Combine(replayCache, replayJob);
            if (replayCatalogJob)
            {
                replayCatalog = json.Deserialize<Dictionary<string, object>>(File.ReadAllText(Path.Combine(output, "catalog.json")));
                var canonical = Field(replayCatalog, "root");
                if (!string.IsNullOrEmpty(canonical)) replayDataset = Path.GetFullPath(canonical);
                replayStatus = "已读取 " + Field(replayCatalog, "name") + "，请选择一段并加载。";
            }
            else
            {
                if (!File.Exists(Path.Combine(output, "episode.json")))
                    throw new InvalidOperationException("回放工具未生成分段结果。");
                replayEpisodes[ReplayCacheKey()] = replayJob;
                ShowReplayEpisode(replayJob, false);
            }
        }

        private void CloseReplay()
        {
            if (replayRun != null) { replayRun.Dispose(); replayRun = null; }
            if (replayCache == null) return;
            if (shell.CoreWebView2 != null) shell.CoreWebView2.ClearVirtualHostNameToFolderMapping(ReplayHost);
            shell.Dispose();
            try
            {
                var cache = Path.GetFullPath(replayCache);
                var temp = Path.GetFullPath(Path.GetTempPath()).TrimEnd(Path.DirectorySeparatorChar);
                if (string.Equals(Path.GetDirectoryName(cache), temp, StringComparison.OrdinalIgnoreCase)
                    && System.Text.RegularExpressions.Regex.IsMatch(Path.GetFileName(cache), @"\AX2Replay-[a-f0-9]{32}\z"))
                    Directory.Delete(cache, true);
            }
            catch (IOException) { }
            catch (UnauthorizedAccessException) { }
        }
    }
}
