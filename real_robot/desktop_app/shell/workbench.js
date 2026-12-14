(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const webview = window.chrome?.webview;
  const send = (action, data = {}) => webview?.postMessage({ action, ...data });
  const captureForm = $("captureForm");
  const topbar = document.querySelector(".topbar");
  const robotHost = $("robotHost");
  const containerChoice = $("containerChoice");
  const stopListedContainer = document.querySelector('[data-action="stopListedContainer"]');
  let containerOptionsKey = "";
  const robotHostKey = "x2-workbench-robot-host";
  const lines = [];
  let state = {};
  let view = "control";
  let logOpen = false;
  let layoutPending = false;
  let lastLayout = "";

  function setView(next) {
    if (!["control", "split", "yolo", "capture", "gravity", "drag", "teleop", "containers"].includes(next) || (state.gravityExecuting && next !== "gravity")) return;
    view = next;
    if (view !== "teleop") window.workbenchReplay.pause();
    render();
  }

  function positionViews() {
    if (layoutPending) return;
    layoutPending = true;
    requestAnimationFrame(() => {
      layoutPending = false;
      document.documentElement.style.setProperty("--topbar-height", topbar.offsetHeight + "px");
      function rect(id) {
        const slot = $(id);
        if (!slot.getClientRects().length) return null;
        const r = slot.getBoundingClientRect();
        return { x: r.left + 1, y: r.top + 1, w: r.width - 2, h: r.height - 2 };
      }
      const data = { width: innerWidth, height: innerHeight, panel: rect("controlSlot"), yolo: rect("yoloSlot") };
      const signature = JSON.stringify(data);
      if (signature !== lastLayout) {
        lastLayout = signature;
        send("layout", data);
      }
    });
  }

  function render() {
    const inSession = Boolean(state.panelRunning);
    const active = state.panelOnline;
    const split = view === "split";
    const drag = view === "drag";
    const showWelcome = view === "control" && !inSession;
    const showLive = !showWelcome && (view === "control" || view === "split" || view === "yolo" || drag);
    $("welcomeView").hidden = !showWelcome;
    $("liveView").hidden = !showLive;
    $("liveView").classList.toggle("is-split", split);
    $("liveView").classList.toggle("is-drag-capture", drag);
    $("controlPane").hidden = !showLive || view === "yolo";
    $("yoloPane").hidden = !showLive || (!split && view !== "yolo");
    $("jointPane").hidden = !drag;
    $("captureView").hidden = view !== "capture";
    $("gravityView").hidden = view !== "gravity";
    $("teleopView").hidden = view !== "teleop";
    $("containersView").hidden = view !== "containers";
    renderContainers();
    window.workbenchTeleop.render(state, send);
    $("splitButton").setAttribute("aria-pressed", String(split));
    document.querySelectorAll("[data-standby]").forEach(button => button.hidden = inSession);
    document.querySelectorAll("[data-session]").forEach(button => button.hidden = !inSession);
    document.querySelectorAll("[data-view]").forEach(button => {
      const selected = button.dataset.view === (split ? "control" : view);
      button.disabled = !!state.gravityExecuting && button.dataset.view !== "gravity";
      button.classList.toggle("active", selected);
      if (selected) button.setAttribute("aria-current", "page");
      else button.removeAttribute("aria-current");
    });
    const canStart = Boolean(state.canStart);
    for (const action of ["connect", "demo", "container"]) {
      document.querySelectorAll(`[data-action="${action}"]`).forEach(button => button.disabled = !canStart);
    }
    $("splitButton").disabled = !inSession || !!state.gravityExecuting;
    document.querySelector('[data-action="disconnect"]').disabled = !inSession || state.stoppingContainerName === "x2-xlq-dev" ||
      !!state.gravityBusy || !!state.wrenchCalibrationBusy || !!state.teleopBusy;
    document.querySelectorAll('[data-action="stopContainer"]').forEach(button => {
      button.disabled = !state.canRequestContainerStop;
      button.textContent = state.stoppingContainerName === "x2-xlq-dev" ? "正在停止 xlq 容器…" : "停止 xlq 容器";
      button.title = state.containerReleaseReady ? "停止机载面板和 xlq 容器" : "停止前需释放机载关节发布权";
    });
    const estop = document.querySelector('[data-action="estop"]');
    estop.disabled = !state.canEstop || state.stopPending;
    estop.dataset.latched = String(Boolean(state.stopLatched));
    estop.textContent = state.stopPending ? "急停请求发送中…" : state.stopLatched ? "急停已锁定 · Kp=0" : "阻尼急停 · Kp=0";
    estop.title = state.stopError || (state.stopLatched ? "请查看控制面板里的阻尼状态" : "调用控制面板的阻尼急停");
    $("panelStatus").textContent = state.status || "未连接";
    topbar.classList.toggle("is-online", Boolean(active));
    $("endpointLabel").textContent = state.endpoint || "agi@10.0.1.41 · 8765";
    robotHost.hidden = inSession || !state.robotHost;
    robotHost.disabled = !canStart;
    if (state.robotHost) {
      robotHost.value = state.robotHost;
      $("robotHostLabel").textContent = state.robotHost;
      $("robotConnectHint").textContent = `agi@${state.robotHost} · 本机 ${state.robotLocalPort}`;
    }
    $("endpointLabel").hidden = !robotHost.hidden;
    $("tunnelState").textContent = state.connection || "未连接";
    $("controlBadge").textContent = active ? "在线" : inSession ? "连接中" : "待命";
    $("panelSubnav").hidden = !state.panelTab;
    for (const button of $("panelSubnav").querySelectorAll("button")) {
      button.disabled = !active || !!state.gravityExecuting;
      const selected = (view === "control" || split || drag) && button.dataset.panelTab === state.panelTab;
      button.classList.toggle("active", selected);
      if (selected) button.setAttribute("aria-current", "page");
      else button.removeAttribute("aria-current");
    }
    $("controlMode").textContent = state.controlMode || "";
    $("controlPlaceholder").hidden = !!active;
    $("controlPlaceholder").textContent = state.status || "正在等待控制面板…";
    $("yoloBadge").textContent = state.yoloEnabled ? "检测中" : state.yoloReady ? "就绪" : state.yoloRunning ? "启动中" : "待命";
    $("yoloPlaceholder").textContent = state.yoloStatus || "先在控制面板开启相机预览，再启动检测。";
    $("yoloPlaceholder").hidden = Boolean(state.yoloReady);
    $("yoloToggle").textContent = state.yoloRunning ? "停止预览" : "启动预览";
    $("yoloToggle").dataset.action = state.yoloRunning ? "stopYolo" : "startYolo";
    $("yoloToggle").disabled = (!active && !state.yoloRunning) || !!state.gravityBusy;
    document.querySelector('[data-action="quickCapture"]').disabled = !state.canCapture;
    document.querySelector('[data-action="capture"]').disabled = !state.canCapture;
    document.querySelector('[data-action="openCapture"]').disabled = !state.hasCapture;
    $("captureStatus").textContent = state.captureStatus || "连接实机后可开始采集。";
    const legacyBlocker = state.canStartGravity === undefined && state.gravityPlan?.start_blocker;
    const gravityHint = legacyBlocker ? `路径预检通过。${legacyBlocker}` : state.gravityStatus || "连接实机后可开始采集。";
    $("gravityStatus").textContent = gravityHint;
    $("gravityProgress").value = state.gravityCount || 0;
    $("jointCaptureHint").textContent = state.jointCaptureHint || "连接面板后可采集当前姿态。";
    document.querySelector('[data-action="captureJointPose"]').disabled = !state.canCaptureJointPose;
    document.querySelector('[data-action="openJointPose"]').disabled = !state.hasJointCapture;
    const prepareGravity = document.querySelector('[data-action="prepareGravity"]');
    prepareGravity.hidden = state.gravityAutoStart || !("canPrepareGravity" in state);
    prepareGravity.disabled = !state.canPrepareGravity;
    const startGravity = document.querySelector('[data-action="startGravity"]');
    startGravity.disabled = !(state.canStartGravity ?? (state.canPrepareGravity && state.gravityPlan && !legacyBlocker));
    startGravity.title = startGravity.disabled ? gravityHint : "自动检查路径并开始六点采集";
    document.querySelector('[data-action="holdGravity"]').hidden = !state.gravityExecuting;
    document.querySelector('[data-action="openGravity"]').disabled = !state.hasGravity;
    const targets = $("gravityTargets");
    targets.replaceChildren(...(state.gravityPlan?.target_deg || []).map(deg => node("span", `${deg.toFixed(2)}°`)));
    targets.hidden = !targets.childElementCount;
    for (const el of captureForm.querySelectorAll("input")) {
      el.disabled = Boolean(state.captureBusy) || (el.name !== "replay" && !captureForm.elements.replay.checked);
    }
    $("weightCheck").textContent = state.weightPresent ? "YOLOv8n-seg v2 · 权重存在" : "未找到本机权重";
    $("demoCheck").textContent = state.demoPresent ? "Pinocchio · 环境存在" : "未找到本机演示环境";
    $("sshCheck").textContent = state.sshPresent ? "OpenSSH 已知主机 + 弹窗" : "未找到 Windows OpenSSH";
    window.workbenchAppearance.setContext({
      visible: state.visible !== false,
      busy: (state.realPanel && showLive && inSession) || state.yoloEnabled ||
        (state.yoloRunning && !state.yoloReady) || (showLive && view !== "control" && state.yoloRunning) || state.captureBusy || state.gravityBusy || state.teleopBusy
    });
    positionViews();
  }

  function startCapture() {
    if (!state.canCapture) return;
    const { family, side, replay } = captureForm.elements;
    send("capture", { family: family.value, side: side.value, replay: replay.checked });
  }

  function node(tag, content, className) {
    const el = document.createElement(tag);
    el.textContent = content;
    if (className) el.className = className;
    return el;
  }

  function showCapture(result) {
    const image = $("captureImage");
    if (result?.image) image.src = result.image;
    else image.removeAttribute("src");
    image.hidden = !result?.image;
    $("captureImagePlaceholder").hidden = !image.hidden;
    $("captureImagePlaceholder").textContent = result ? "这次采集尚无图像预览。" : "采集结果将在这里显示。";
    $("captureNote").hidden = !result?.note;
    $("captureNote").textContent = result?.note || "";
    $("captureName").textContent = result?.name || "";
    const metrics = $("qualityMetrics");
    metrics.replaceChildren();
    for (const row of result?.metrics || []) {
      const card = node("div", "", "metric");
      card.append(node("span", row.label), node("strong", row.value, "mono"));
      metrics.append(card);
    }
    metrics.hidden = !metrics.childElementCount;
    const parts = $("partMetrics");
    parts.replaceChildren();
    for (const part of result?.parts || []) {
      const card = node("article", "");
      const details = node("dl", "");
      for (const row of part.rows) details.append(node("dt", row.label), node("dd", row.value, "mono"));
      card.append(node("h3", part.name, "part-title"), details);
      parts.append(card);
    }
    parts.hidden = !parts.childElementCount;
  }

  function showGravity(result) {
    const image = $("gravityImage");
    if (result?.image) image.src = result.image;
    else image.removeAttribute("src");
    image.hidden = !result?.image;
    $("gravityPlaceholder").hidden = !image.hidden;
    const rows = $("gravityRows");
    rows.replaceChildren();
    for (const sample of result?.intervals || []) {
      const row = document.createElement("tr");
      for (const value of [sample.group, `${sample.position_deg.toFixed(2)}°`, sample.n,
        sample.mean_Nm.toFixed(3), sample.rms_Nm.toFixed(3)]) row.append(node("td", value, "mono"));
      rows.append(row);
    }
    $("gravityTable").hidden = !rows.childElementCount;
    $("gravityFailure").hidden = !result?.failure;
    $("gravityFailure").textContent = result?.failure || "";
  }

  function showJointCapture(result) {
    const jointLabels = { shoulder_pitch: "肩俯仰", shoulder_roll: "肩侧摆", shoulder_yaw: "肩偏航",
      elbow: "肘", wrist_yaw: "腕偏航", wrist_pitch: "腕俯仰", wrist_roll: "腕滚转" };
    const body = $("jointCaptureRows");
    body.replaceChildren();
    for (const [i, point] of (result?.joints || []).entries()) {
      const row = document.createElement("tr");
      const side = point.joint.startsWith("left_") ? "左" : "右";
      const key = point.joint.replace(/^(left|right)_/, "").replace(/_joint$/, "");
      if (i === 7) row.classList.add("arm-break");
      const joint = node("th", side + (jointLabels[key] || key));
      joint.scope = "row";
      joint.title = point.joint;
      row.append(joint);
      for (const value of [point.position_deg, point.model_gravity_Nm, point.effort_Nm, point.feedback_minus_model_Nm])
        row.append(node("td", value.toFixed(2), "mono"));
      body.append(row);
    }
    $("jointCaptureTable").hidden = !body.childElementCount;
    $("jointCaptureMeta").textContent = result ? [result.backend === "demo" ? "演示" : "实机",
      result.captured_at.slice(11, 19), result.moving ? "采样时检测到关节运动" : "采样瞬间关节速度较低", "力矩 · N·m（标称）"].join(" · ") : "";
  }

  function renderLogs() {
    const source = $("logFilter").value;
    const filtered = source ? lines.filter(line => line.source === source) : lines;
    const items = document.createDocumentFragment();
    for (const line of filtered) {
      const row = node("div", "", "log-row");
      row.append(node("time", line.time), node("span", line.source, "log-badge"), node("span", line.message));
      items.append(row);
    }
    $("logLines").replaceChildren(items);
    $("logLines").scrollTop = $("logLines").scrollHeight;
    $("logCount").textContent = lines.length;
    $("lastLogSource").textContent = lines.at(-1)?.source || "工作台";
    $("lastLogText").textContent = lines.at(-1)?.message || "等待启动工作会话";
    return filtered;
  }

  function renderContainers() {
    document.querySelectorAll('[data-action="listContainers"]').forEach(button => {
      button.disabled = !state.canListContainers || !!state.gravityExecuting;
    });
    if (view !== "containers") return;
    const rows = state.containerInventory || [];
    const key = JSON.stringify([state.robotHost, rows]);
    if (key !== containerOptionsKey) {
      const previous = containerChoice.value;
      containerChoice.replaceChildren(new Option("请选择在线容器", ""), ...rows.map(row =>
        new Option(row.name + " · " + (row.owner ? "dev.owner=" + row.owner : "无归属标签"), row.id)));
      containerChoice.value = rows.some(row => row.id === previous) ? previous : "";
      containerOptionsKey = key;
    }
    $("containerHost").textContent = state.robotHost ? "agi@" + state.robotHost + " · Podman" : "";
    $("containerInventoryStatus").textContent = state.containerInventoryStatus || "点击刷新列表，读取当前实机的在线容器。";
    containerChoice.disabled = rows.length === 0 || !!state.stoppingContainerName;
    const row = rows.find(item => item.id === containerChoice.value);
    const main = row?.name === "x2-xlq-dev";
    stopListedContainer.disabled = !row || !(main ? state.canRequestContainerStop : state.canListContainers);
    stopListedContainer.textContent = state.stoppingContainerName ? "正在停止容器…" : "停止所选容器";
    $("containerIdentity").hidden = !row;
    $("containerIdentity").textContent = row ? row.id.slice(0, 12) + (row.image ? " · " + row.image : "") : "";
    $("containerChoiceHint").textContent = main ? "停止前需释放机载关节发布权。" : "";
  }

  function toggleLogs() {
    logOpen = !logOpen;
    $("logDrawer").hidden = !logOpen;
    $("logToggle").setAttribute("aria-expanded", String(logOpen));
    $("logToggle").textContent = logOpen ? "收起运行日志 ▾" : "展开运行日志 ▴";
    if (logOpen) renderLogs();
    positionViews();
  }

  captureForm.addEventListener("submit", event => { event.preventDefault(); startCapture(); });
  captureForm.addEventListener("change", () => { $("familyBadge").textContent = captureForm.elements.family.value; render(); });
  robotHost.addEventListener("change", () => send("selectRobotHost", { robotHost: robotHost.value }));
  $("logFilter").addEventListener("change", renderLogs);
  containerChoice.addEventListener("change", renderContainers);
  document.addEventListener("click", event => {
    const button = event.target.closest("button");
    if (!button || button.disabled) return;
    if (button.dataset.panelTab) {
      if (!['split', 'drag'].includes(view)) setView("control");
      send("panelTab", { tab: button.dataset.panelTab });
      return;
    }
    if (button.dataset.view) {
      setView(button.dataset.view);
      if (view === "drag" && button.dataset.view === "drag" && state.panelOnline) send("panelTab", { tab: "motion" });
    }
    const action = button.dataset.action;
    if (!action || action === "capture") return;
    if (window.workbenchTeleop.action(action, send)) return;
    if (action === "listContainers") { setView("containers"); send(action); return; }
    if (action === "stopListedContainer") { send(action, { id: containerChoice.value }); return; }
    if (action === "teleopCamera") { setView("control"); send("panelTab", { tab: "camera" }); return; }
    if (action === "split") setView(view === "split" ? "control" : "split");
    else if (action === "toggleLogs") toggleLogs();
    else if (action === "teleopLogs") {
      $("logFilter").value = "遥操";
      if (!logOpen) toggleLogs();
      else renderLogs();
    }
    else if (action === "dismissError") { $("errorNotice").hidden = true; positionViews(); }
    else if (action === "copyLogs") {
      send(action, { text: renderLogs().map(line => `${line.time}  ${line.source}  ${line.message}`).join("\n") });
    } else if (action === "quickCapture") {
      setView("capture");
      startCapture();
    } else {
      if (action === "demo" || action === "connect" || action === "disconnect") setView("control");
      send(action);
    }
  });

  webview?.addEventListener("message", ({ data }) => {
    switch (data.type) {
      case "state":
        if (data.state.robotHost && data.state.robotHost !== state.robotHost) {
          try { localStorage.setItem(robotHostKey, data.state.robotHost); } catch { /* Keep the current selection. */ }
        }
        state = data.state;
        render();
        break;
      case "showView":
        setView(data.view);
        break;
      case "captureResult":
        showCapture(data.result);
        break;
      case "gravityResult":
        showGravity(data.result);
        break;
      case "jointCaptureResult":
        showJointCapture(data.result);
        break;
      case "error":
        $("errorText").textContent = data.message;
        $("errorNotice").hidden = false;
        positionViews();
        break;
      case "logReset":
        lines.length = 0;
        renderLogs();
        break;
      case "log": {
        const wasAtEnd = $("logLines").scrollHeight - $("logLines").scrollTop - $("logLines").clientHeight < 36;
        const scrollTop = $("logLines").scrollTop;
        lines.push(data.line);
        if (lines.length > 400) lines.shift();
        if (logOpen) {
          renderLogs();
          if (!wasAtEnd) $("logLines").scrollTop = scrollTop;
        } else {
          $("logCount").textContent = lines.length;
          $("lastLogSource").textContent = data.line.source;
          $("lastLogText").textContent = data.line.message;
        }
        break;
      }
    }
  });
  const observer = new ResizeObserver(positionViews);
  observer.observe(topbar);
  for (const id of ["controlSlot", "yoloSlot"]) observer.observe($(id));
  window.addEventListener("resize", positionViews);
  window.addEventListener("appearance-layout", positionViews);
  render();
  let savedRobotHost;
  try { savedRobotHost = localStorage.getItem(robotHostKey); } catch { /* Use the default address. */ }
  send("ready", { robotHost: savedRobotHost });
})();
