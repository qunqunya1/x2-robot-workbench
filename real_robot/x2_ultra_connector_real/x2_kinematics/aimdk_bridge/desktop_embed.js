(() => {
  const query = new URLSearchParams(location.search);
  const theme = query.get("embed") === "desktop" ? query.get("theme") || "light" : window.x2HostEmbedTheme;
  if (!theme || window.x2DesktopEmbed) return;

  // The same presentation runs as an asset in new pages and via the desktop
  // WebView in older deployed pages. No command or session logic is installed here.
  const style = new CSSStyleSheet();
  style.replaceSync(`
    html[data-desktop-embed]:not([data-panel-layout]) {
      color-scheme: light;
      --embed-bg: #f1f5fa;
      --embed-card: #ffffff;
      --embed-raised: #eef3f9;
      --embed-ink: #132238;
      --embed-muted: #516379;
      --embed-line: #d5e0ec;
      --embed-accent: #125c62;
      --embed-warn-bg: #fff1d7;
      --embed-warn: #794915;
      --embed-stop-bg: #fff1f2;
      --embed-stop-ink: #92212c;
      background: var(--embed-bg);
      color: var(--embed-ink);
      --line: var(--embed-line);
      --muted: var(--embed-muted);
      --green: var(--embed-accent);
    }
    html[data-desktop-embed="dark"]:not([data-panel-layout]) {
      color-scheme: dark;
      --embed-bg: #0c1422;
      --embed-card: #151f31;
      --embed-raised: #101a2b;
      --embed-ink: #e8f0fc;
      --embed-muted: #a7b7d0;
      --embed-line: #303e54;
      --embed-accent: #71e3c8;
      --embed-warn-bg: #332a1b;
      --embed-warn: #ffdb95;
      --embed-stop-bg: #381c28;
      --embed-stop-ink: #ffc4ca;
    }
    [data-desktop-embed]:not([data-panel-layout]) header, [data-desktop-embed]:not([data-panel-layout]) .intro { display: none !important; }
    [data-desktop-embed]:not([data-panel-layout]) body { background: var(--embed-bg); color: var(--embed-ink); }
    [data-desktop-embed]:not([data-panel-layout]) main { max-width: none; padding: 9px; }
    [data-desktop-embed]:not([data-panel-layout]) :is(.toolbar,.card,.arm-card,.force-card,.readiness,.pose-card,.gripper-card,.drag-bar,.camera-panel,.images article,.stats>div,.results) {
      background: var(--embed-card);
      border-color: var(--embed-line);
      color: var(--embed-ink);
    }
    [data-desktop-embed]:not([data-panel-layout]) :is(.card-head,.pose-cell,.force-cell,.cartesian-row,.joint-row,.camera-result,td,th) { border-color: var(--embed-line); }
    [data-desktop-embed]:not([data-panel-layout]) :is(.force-label,.force-meta,.joint-range,.joint-meta,.pose-details,.pose-cell>span,.pose-cell>small,.camera-note,.camera-grid figcaption,.gripper-note,.gripper-meta,small,footer,p) {
      color: var(--embed-muted);
    }
    [data-desktop-embed]:not([data-panel-layout]) :is(.pose-cell strong,.force-value,.stats strong,.camera-grid figcaption b,.joint-value,.label,.camera-folder-row label) {
      color: var(--embed-ink);
    }
    [data-desktop-embed]:not([data-panel-layout]) :is(button,select,input[type=text],input[type=number],.yolo-preview-link) {
      color: var(--embed-ink);
      background: var(--embed-raised);
      border-color: var(--embed-line);
    }
    [data-desktop-embed]:not([data-panel-layout]) :is(.primary,#toggle) { background: var(--embed-accent); color: var(--embed-bg); }
    [data-desktop-embed]:not([data-panel-layout]) :is(.camera-stage,.image) { background: var(--embed-raised); color: var(--embed-muted); }
    [data-desktop-embed]:not([data-panel-layout]) :is(.warn,#notice,.notice) { background: var(--embed-warn-bg); color: var(--embed-warn); }
    [data-desktop-embed]:not([data-panel-layout]) .emergency-bar {
      position: static; background: var(--embed-stop-bg); color: var(--embed-stop-ink);
      padding: 6px 9px; gap: 7px; border-bottom-width: 1px;
    }
    [data-desktop-embed]:not([data-panel-layout]) .emergency-bar small { display: none; }
    [data-desktop-embed]:not([data-panel-layout]) .emergency-bar :is(strong,small) { color: var(--embed-stop-ink); }
    [data-desktop-embed]:not([data-panel-layout]) #emergency-stop { font-size: 12px; padding: 5px 8px; color: #fff; background: #b91c28; }
    [data-desktop-embed]:not([data-panel-layout]) #emergency-reset { padding: 4px 6px; font-size: 11px; }
    [data-desktop-embed]:not([data-panel-layout]) :is(.toolbar,.mode-toolbar) { gap: 7px 12px; padding: 8px 10px; }
    [data-desktop-embed]:not([data-panel-layout]) .mode-toolbar { margin-bottom: 6px; }
    [data-desktop-embed]:not([data-panel-layout]) .toolbar .actions { gap: 6px; flex-wrap: wrap; }
    [data-desktop-embed]:not([data-panel-layout]) :is(.images,.stats) { gap: 7px; }
    [data-desktop-embed]:not([data-panel-layout]) .images article:nth-child(2) { order: -1; }
    [data-desktop-embed]:not([data-panel-layout]) :is(.camera-grid,.camera-toolbar) { padding-inline: 10px; }
    [data-desktop-embed="dark"]:not([data-panel-layout]) :is(.pill,.neutral,.hold,.joint-state,.endpoint) { color: var(--embed-ink); background: var(--embed-raised); border-color: var(--embed-line); }
    [data-desktop-embed="dark"]:not([data-panel-layout]) :is(.readiness .ready,a) { color: var(--embed-accent); }
    [data-desktop-embed="dark"]:not([data-panel-layout]) :is(.readiness .pending,.fault,.error) { color: var(--embed-warn); }
  `);
  document.adoptedStyleSheets = [...document.adoptedStyleSheets, style];
  const api = {
    setTheme(theme) {
      const apply = () => { document.documentElement.dataset.desktopEmbed = theme === "dark" ? "dark" : "light"; };
      if (document.documentElement) apply();
      else document.addEventListener("DOMContentLoaded", apply, { once: true });
    }
  };
  window.x2DesktopEmbed = api;
  api.setTheme(theme);
})();
