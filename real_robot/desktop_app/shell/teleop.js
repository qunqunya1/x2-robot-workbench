(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const button = action => document.querySelector('[data-action="' + action + '"]');
  const form = $("teleopSettings");
  const fields = form.elements;
  const profiles = {
    standard: { scale: 1.2, control_hz: 30, max_step: 1, ruckig: false, logging: true, log_hz: 30,
      camera: "all", depth: false, jpg: 85, compress: true, decode: false, diagnostics: false,
      max_velocity: 1.2, max_acceleration: 4, max_jerk: 40 },
    precision: { scale: .6, control_hz: 30, max_step: .05, ruckig: true, logging: true, log_hz: 15,
      camera: "head", depth: false, jpg: 85, compress: true, decode: false, diagnostics: false,
      max_velocity: .6, max_acceleration: 2, max_jerk: 20 },
    capture: { scale: 1.2, control_hz: 30, max_step: .1, ruckig: true, logging: true, log_hz: 30,
      camera: "all", depth: false, jpg: 90, compress: true, decode: false, diagnostics: false,
      max_velocity: 1.2, max_acceleration: 4, max_jerk: 40 },
  };
  const storageKey = "x2-workbench-teleop-settings-v1";
  const labels = {
    ssh: "连接 SSH", preflight: "检查中", "waiting-pico": "等待 Pico", handoff: "交接控制权",
    standing: "站立模式切换中", starting: "Pico 在线 · 启动中", running: "Pico 在线 · 遥操中", resetting: "XR 原生回零中", stopping: "停止中", stopped: "已停止", failed: "异常",
  };
  const recordLabels = { recording: "采集中", saving: "正在保存并校验", saved: "已保存",
    rejected: "保存未通过", discarded: "已丢弃", interrupted: "采集中断" };
  const clipSelect = $("teleopClip");
  const cameraNames = { head_front: "头部 RGB", head_depth: "头部深度", left_wrist: "左腕 RGB", right_wrist: "右腕 RGB" };
  let current = {};
  let tab = "run";
  const poseStore = "x2-workbench-balance-poses-v1";
  const poseSelectionStore = "x2-workbench-balance-pose-selection-v1";
  const poseSelect = $("balancePoseSelect");
  const poseName = $("balancePoseName");
  const walkingToggle = $("balanceWalking");
  const validPose = angles => Array.isArray(angles) && angles.length === 14 && angles.every(Number.isFinite);
  const capturePose = () => {
    if (!current.canCaptureBalancePose) return null;
    const metrics = current.teleopMetrics;
    if (!current.balancePoseTargetCapture)
      return validPose(metrics?.arm_pose) ? { angles: [...metrics.arm_pose] } : null;
    if (validPose(metrics?.arm_pose_target) && validPose(metrics?.arm_pose_measured))
      return { angles: [...metrics.arm_pose_target], measured: [...metrics.arm_pose_measured] };
    return null;
  };
  const posePayload = pose => ({ angles: pose?.angles ?? null, measured: pose?.measured ?? null });
  let poses = [], poseNotice = "", savedPoseName = "", sentPicoPose, sendPoseAction;

  try {
    const saved = JSON.parse(localStorage.getItem(poseStore) || "[]");
    savedPoseName = localStorage.getItem(poseSelectionStore) || "";
    if (Array.isArray(saved)) poses = saved.filter(p => p && typeof p.name === "string" && p.name.trim() &&
      p.name.length <= 40 && validPose(p.angles) && (p.measured == null || validPose(p.measured)));
  } catch { /* The pose list can still be created in this app profile. */ }

  const selectedPose = () => poses.find(p => p.name === poseSelect.value);
  const restorePose = () => {
    const pose = selectedPose();
    return pose && (pose.measured == null || current.balancePoseTargetCapture) ? pose : null;
  };

  function nextPoseName() {
    const used = new Set(poses.map(pose => pose.name));
    let index = 1;
    while (used.has("姿态 " + index)) index++;
    return "姿态 " + index;
  }

  function syncPicoPose() {
    if (current.teleopPhase !== "running" || !current.teleopBalanceMode) {
      sentPicoPose = undefined;
      return;
    }
    if (!sendPoseAction) return;
    const payload = posePayload(restorePose());
    const signature = JSON.stringify(payload);
    if (signature !== sentPicoPose) {
      sentPicoPose = signature;
      sendPoseAction("selectPicoBalancePose", payload);
    }
  }

  function rememberPoseSelection() {
    try { localStorage.setItem(poseSelectionStore, poseSelect.value); } catch { /* The current selection still works. */ }
    syncPicoPose();
  }

  function refreshPoseChoices(preferred) {
    const placeholder = new Option(poses.length ? "选择一组已保存姿态" : "没有已保存的姿态", "");
    poseSelect.replaceChildren(placeholder, ...poses.map(p => new Option(p.name, p.name)));
    poseSelect.value = poses.some(p => p.name === preferred) ? preferred : "";
    poseName.value = "";
  }

  function updatePoses(next, selected, notice) {
    try {
      localStorage.setItem(poseStore, JSON.stringify(next));
      poses = next;
      refreshPoseChoices(selected);
      rememberPoseSelection();
      poseNotice = notice;
    } catch {
      poseNotice = "保存到本机失败，请检查工作台存储。";
    }
    renderPoses();
  }

  function renderPoses() {
    const selected = selectedPose();
    const busy = !!current.balancePoseBusy;
    const newName = poseName.value.trim();
    const canCapture = capturePose() != null;
    const walkingPhase = current.teleopMetrics?.walking?.phase;
    const captureBlocker = !current.teleopBalanceMode || current.teleopPhase !== "running" ?
      "启动原厂平衡遥操后可保存当前姿态。" :
      walkingPhase && walkingPhase !== "arms" ? "停稳并切回双臂遥操后可保存。" :
      current.balancePoseTargetCapture ? "等待 Pico 跟踪和已发送的双臂目标后可保存。" :
        "等待 Pico 跟踪和双臂实测角度后可保存。";
    poseSelect.disabled = busy || !poses.length;
    poseName.disabled = busy;
    button("restoreBalancePose").disabled = !restorePose() || !current.canRestoreBalancePose || busy;
    const cancel = button("cancelBalancePose");
    cancel.hidden = !busy;
    cancel.disabled = current.balancePoseState === "canceling" || current.teleopPhase !== "running";
    button("saveBalancePose").disabled = !canCapture || busy;
    button("renameBalancePose").disabled = !selected || !newName || newName === selected.name || busy;
    button("deleteBalancePose").disabled = !selected || busy;
    const picoHint = "左手柄 Y 长按约半秒恢复，松开再长按取消。";
    $("picoBalancePoseStatus").textContent = current.teleopBalanceMode && current.teleopPhase === "running" && restorePose() ?
      (current.picoBalancePoseReady ? "Pico 已绑定「" + selected.name + "」。" + picoHint : "正在等待机载确认 Pico 姿态绑定。") :
      "选择一组姿态后，Pico " + picoHint;
    $("balancePoseStatus").textContent = busy ? current.balancePoseMessage || "正在恢复双臂。" :
      selected && !restorePose() ? "此姿态需要支持关节目标存档的新版工作台。" :
      !canCapture ? captureBlocker : poseNotice || current.balancePoseMessage ||
      (selected && selected.measured == null ? "旧姿态按原存档的实测角度恢复。可回到采集起点后重新保存关节目标。" :
        "保存已发送的双臂关节目标。恢复前确认路径清空，夹爪保持当前开度。");
  }

  refreshPoseChoices(savedPoseName);
  poseSelect.addEventListener("change", () => {
    poseName.value = "";
    rememberPoseSelection();
    poseNotice = "";
    renderPoses();
  });
  poseName.addEventListener("input", () => { poseNotice = ""; renderPoses(); });
  let lastClips = "", lastDatasets = "", lastSessions = "";
  const soundToggle = $("teleopSound");
  const soundKey = "x2-workbench-teleop-sound";
  let audio, soundGain, previousRecord, previousPhase, previousPose;
  const sounds = { recording: [980], saved: [720, 1080], discarded: [360], attention: [330, 260],
    poseMoving: [550], poseReached: [580, 850, 1160] };

  try { soundToggle.checked = localStorage.getItem(soundKey) !== "off"; } catch { /* Default on. */ }

  function prepareSound() {
    if (!soundToggle.checked || typeof AudioContext !== "function") return;
    try {
      if (!audio) {
        audio = new AudioContext();
        soundGain = audio.createGain();
        soundGain.connect(audio.destination);
      }
      if (audio.state === "suspended") audio.resume().catch(() => {});
    } catch { /* Audio does not affect the controls. */ }
  }
  $("teleopView").addEventListener("pointerdown", prepareSound);
  $("teleopView").addEventListener("keydown", prepareSound);
  soundToggle.addEventListener("change", () => {
    try { localStorage.setItem(soundKey, soundToggle.checked ? "on" : "off"); } catch { /* Current switch still works. */ }
    if (soundToggle.checked) prepareSound();
    if (soundGain) soundGain.gain.value = soundToggle.checked ? 1 : 0;
  });

  function playSound(kind) {
    if (!soundToggle.checked || !soundGain) return;
    sounds[kind].forEach((frequency, i) => {
      const start = audio.currentTime + .01 + i * .13;
      const end = start + (kind === "attention" ? .13 : .09);
      const tone = audio.createOscillator(), volume = audio.createGain();
      tone.type = "sine";
      tone.frequency.value = frequency;
      volume.gain.setValueAtTime(.001, start);
      volume.gain.exponentialRampToValueAtTime(.22, start + .012);
      volume.gain.exponentialRampToValueAtTime(.001, end);
      tone.connect(volume).connect(soundGain);
      tone.start(start);
      tone.stop(end);
    });
  }

  function soundFor(phase, record) {
    const newRecord = previousRecord !== record;
    if ((phase === "failed" && previousPhase !== phase) || (newRecord && ["rejected", "interrupted"].includes(record)))
      playSound("attention");
    else if (newRecord && Object.hasOwn(sounds, record)) playSound(record);
    previousPhase = phase;
    previousRecord = record;
  }

  document.addEventListener("keydown", event => {
    if (event.key !== "Escape" || event.repeat || event.defaultPrevented ||
        $("teleopView").hidden || !current.canStopTeleop || document.querySelector("dialog[open], #themePopover.open")) return;
    event.preventDefault();
    button(current.xrResetBusy ? "xrReset" : "stopTeleop").click();
  }, true);
  let byId = new Map();

  function settings() {
    return Object.fromEntries(Object.entries(profiles.standard).map(([key, fallback]) => [
      key, typeof fallback === "boolean" ? fields[key].checked :
        typeof fallback === "number" ? fields[key].valueAsNumber : fields[key].value,
    ]));
  }

  function writeSettings(options) {
    for (const [key, fallback] of Object.entries(profiles.standard)) {
      const val = options[key];
      if (typeof fallback === "boolean") fields[key].checked = typeof val === "boolean" ? val : fallback;
      else fields[key].value = val ?? fallback;
    }
    if (!form.checkValidity()) {
      for (const [key, val] of Object.entries(profiles.standard)) {
        if (typeof val === "boolean") fields[key].checked = val;
        else fields[key].value = val;
      }
    }
  }

  function storeSettings() {
    if (!form.checkValidity()) return;
    if (fields.camera.value === "off") fields.depth.checked = false;
    try { localStorage.setItem(storageKey, JSON.stringify(settings())); } catch { /* Keep the current settings. */ }
    render(current);
  }

  function selectTab(value) {
    tab = value;
    if (tab !== "replay") window.workbenchReplay.pause();
    document.querySelectorAll("[data-teleop-tab]").forEach(el => {
      const selected = el.dataset.teleopTab === tab;
      el.classList.toggle("active", selected);
      el.setAttribute("aria-pressed", String(selected));
    });
    document.querySelectorAll("[data-teleop-section]").forEach(el => el.hidden = el.dataset.teleopSection !== tab);
  }

  let saved = {};
  try { saved = JSON.parse(localStorage.getItem(storageKey) || "{}") || {}; } catch { /* Use defaults. */ }
  writeSettings(saved);
  form.addEventListener("submit", event => event.preventDefault());
  form.addEventListener("change", storeSettings);
  selectTab("run");
  document.querySelectorAll("[data-teleop-tab]").forEach(el => el.addEventListener("click", () => selectTab(el.dataset.teleopTab)));
  document.querySelectorAll("[data-teleop-profile]").forEach(el => el.addEventListener("click", () => {
    if (current.teleopBusy) return;
    writeSettings(profiles[el.dataset.teleopProfile]);
    storeSettings();
  }));

  function fillSelect(select, values, empty) {
    const selected = new Set(Array.from(select.selectedOptions, option => option.value));
    select.replaceChildren(...(values.length ? values : [["", empty]]).map(([value, label]) => {
      const node = new Option(label, value);
      node.selected = selected.has(value);
      return node;
    }));
  }

  function readClips(clips) {
    const signature = JSON.stringify(clips);
    if (signature === lastClips) return;
    lastClips = signature;
    const selected = clipSelect.value;
    byId = new Map(clips.map(item => [item.session + "/" + item.file, item]));
    const options = Array.from(byId, ([id, item]) => [id,
      item.file + " · " + (item.size / 1048576).toFixed(1) + " MiB" + (item.exported ? " · 有导出" : "")]);
    fillSelect(clipSelect, options, "暂无已加载的采集记录");
    if (byId.has(selected)) clipSelect.value = selected;
    fillSelect($("teleopBatchClips"), options.map(([id, label]) => [id, byId.get(id).session + " · " + label]), "暂无采集段");
    
  }

  function renderData() {
    const row = byId.get(clipSelect.value);
    const canBrowse = !!current.canBrowseTeleopData;
    button("listTeleop").disabled = !canBrowse;
    clipSelect.disabled = !canBrowse || !row;
    for (const action of ["inspectTeleop", "preflightTeleop", "exportTeleop", "downloadTeleop", "downloadTeleopExport", "deleteTeleop"]) {
      button(action).disabled = !canBrowse || !row ||
        (action === "exportTeleop" && row.exported) || (action === "downloadTeleopExport" && !row.exported);
    }
    button("openTeleopDownload").disabled = !current.hasTeleopDownload;
    const disk = current.teleopDisk;
    $("teleopDisk").hidden = !Number.isFinite(disk?.free) || !Number.isFinite(disk?.total);
    if (!$("teleopDisk").hidden)
      $("teleopDisk").textContent = "机载采集分区剩余 " + (disk.free / 2 ** 30).toFixed(1) + " / " + (disk.total / 2 ** 30).toFixed(1) + " GiB";
    const sessions = (current.teleopSessions || []).slice().sort((a, b) => b.name.localeCompare(a.name));
    const sessionSignature = JSON.stringify(sessions);
    if (sessionSignature !== lastSessions) {
      lastSessions = sessionSignature;
      fillSelect($("teleopBatchSession"), sessions.map(({ name, clips }) => [name, name + " · " + clips + " 段"]), "暂无采集会话");
    }
    const bySession = $("teleopBatchScope").value === "session";
    $("teleopBatchSessionField").hidden = !bySession;
    $("teleopBatchClipsField").hidden = bySession;
    $("teleopBatchScope").disabled = !canBrowse || !(sessions.length || byId.size);
    $("teleopBatchSession").disabled = !canBrowse || !sessions.length;
    $("teleopBatchClips").disabled = !canBrowse || !byId.size;
    $("teleopBatchTask").disabled = !canBrowse || (bySession ? !sessions.length : !byId.size);
    button("exportTeleopBatch").disabled = !canBrowse || (bySession ? !$("teleopBatchSession").value : !selectedClips().length);
    const datasets = (current.teleopDatasets || []).slice().sort((a, b) => b.name.localeCompare(a.name));
    const signature = JSON.stringify(datasets);
    if (signature !== lastDatasets) {
      lastDatasets = signature;
      fillSelect($("teleopBatchDataset"), datasets.map(item => [item.name,
        (item.task ? item.task + " · " : "") + item.episodes + " 段 · " + item.name]), "暂无合并数据集");
    }
    $("teleopBatchDataset").disabled = !canBrowse || !datasets.length;
    button("downloadTeleopBatch").disabled = $("teleopBatchDataset").disabled;
    const quality = row?.quality;
    $("teleopQuality").hidden = !quality;
    if (quality) {
      const timing = Number.isFinite(quality.hz) ? quality.hz.toFixed(1) + " Hz" : "无有效频率";
      const cameras = quality.cameras?.map(name => cameraNames[name] || name).join("、") || "无图像";
      $("teleopQuality").textContent = [
        quality.frames + " 帧", timing, cameras, quality.errors + " 个错误", quality.warnings + " 个警告",
      ].join(" · ");
    }
    $("teleopDataStatus").textContent = current.teleopDataStatus || "连接实机面板后可查看专属容器的采集记录。";
  }

  function selectedClips() {
    return Array.from($("teleopBatchClips").selectedOptions, option => option.value).filter(id => byId.has(id));
  }
  for (const id of ["teleopClip", "teleopBatchScope", "teleopBatchSession", "teleopBatchClips"])
    $(id).addEventListener("change", renderData);

  function render(state, send) {
    current = state;
    sendPoseAction = send;
    syncPicoPose();
    if (previousPose !== state.balancePoseState) {
      const poseSound = { moving: "poseMoving", reached: "poseReached", rejected: "attention", canceled: "discarded" };
      if (poseSound[state.balancePoseState]) playSound(poseSound[state.balancePoseState]);
      previousPose = state.balancePoseState;
    }
    const phase = state.teleopPhase;
    const standMode = state.teleopStandStep === "prepare" ? "站姿预备" : "稳定站立";
    const label = state.teleopStandStep && phase === "stopped" ? standMode + "已确认" : labels[phase] || "待命";
    const metrics = state.teleopMetrics || {};
    const walking = phase === "running" ? metrics.walking : null;
    const walkMode = {arms: "双臂遥操", "to-walk": "切换走路", walking: "走路模式", stopping: "正在停步",
      "to-arms": "切回双臂", aligning: "双臂对齐"}[walking?.phase];
    $("teleopBadge").textContent = walkMode || (phase === "running" ? "运行中" : phase === "starting" ? "启动中" : label);
    $("teleopConnection").textContent = label;
    $("teleopConnection").dataset.phase = phase || "idle";
    $("teleopStatus").textContent = walking?.status || state.teleopStatus || "连接 xlq 的实机面板后可启动遥操。";
    button("startTeleop").disabled = !state.canStartTeleop;
    const standHint = $("stableStandHint");
    standHint.hidden = !state.standBlocker || state.standRequestBusy;
    standHint.textContent = standHint.hidden ? "" : "站立模式 · " + state.standBlocker;
    for (const [action, step, text, detail] of [
      ["prepareStand", "prepare", "站姿预备", "从零力矩切换到原厂位控站立"],
      ["stableStand", "stable", "稳定站立", "从站姿预备切换到原厂力控稳定站立"],
    ]) {
      const control = button(action);
      control.disabled = !state.canRequestStand;
      control.textContent = state.standRequestBusy && state.teleopStandStep === step ? "正在确认" + text + "…" : "进入" + text;
      control.title = standHint.hidden ? detail : state.standBlocker;
    }
    const balance = button("startBalanceTeleop");
    balance.disabled = !state.canStartTeleop;
    balance.title = "原厂稳定站立下，通过 AimDK 上肢接口遥操双臂和夹爪";
    const resetBusy = !!state.xrResetBusy;
    const reset = button("xrReset");
    reset.textContent = resetBusy ? "停止 XR 回零" : "XR 原生回零";
    reset.disabled = resetBusy ? !state.canStopTeleop : !state.canStartXrReset;
    reset.classList.toggle("teleop-stop-running", resetBusy && !!state.canStopTeleop);
    if (resetBusy) reset.setAttribute("aria-keyshortcuts", "Escape");
    else reset.removeAttribute("aria-keyshortcuts");
    reset.title = resetBusy ? "遥操页快捷键 Esc" : "使用 XRoboToolkit 预设回零双臂、头、腰和腿";
    button("stopTeleop").disabled = resetBusy || !state.canStopTeleop;
    button("stopTeleop").classList.toggle("teleop-stop-running", phase === "running");
    button("teleopCamera").disabled = !state.panelOnline;
    $("teleopPanelCheck").textContent = state.realPanel && state.panelOnline ? "已连接 · 8765" : state.panelOnline ? "离线演示" : "未连接";
    $("teleopLockCheck").textContent = state.standRequestBusy ? standMode + "切换" : phase === "resetting" ? "XR 回零" :
      phase === "running" ? (state.teleopBalanceMode ? "原厂平衡遥操" : "遥操") :
      phase === "handoff" || phase === "starting" ? "交接中" :
      state.teleopPanelReady ? "面板互锁可用" : "待机";
    walkingToggle.disabled = !!state.teleopBusy;
    const measuredSpeed = Number.isFinite(walking?.base_speed) ? " · 底座 " + walking.base_speed.toFixed(2) + " m/s" : "";
    $("balanceWalkingStatus").textContent = walking?.status ?
      walking.status + measuredSpeed : "左手柄 X 切换走路，再按一次停稳并切回双臂。";
    const warning = phase === "running" && metrics.warning;
    $("teleopXRCheck").textContent = warning || (metrics.fresh ? "跟踪更新中" : phase === "waiting-pico" ? "等待跟踪" : "—");
    $("teleopXRCheck").classList.toggle("teleop-warning", Boolean(warning));
    $("teleopConnection").classList.toggle("teleop-warning", Boolean(warning));
    if (warning) {
      $("teleopConnection").textContent = warning;
      $("teleopStatus").textContent = "等待跟踪恢复，当前采集保留。";
    }
    $("teleopXRAge").textContent = metrics.age_ms == null ? "—" : metrics.age_ms + " ms";
    document.querySelectorAll("[data-teleop-input]").forEach(el => {
      const value = metrics.inputs?.[Number(el.dataset.teleopInput)];
      el.querySelector("meter").value = Number.isFinite(value) ? value : 0;
      el.querySelector("output").textContent = Number.isFinite(value) ? Math.round(value * 100) + "%" : "—";
    });
    const configured = state.teleopBusy ? Object.keys(metrics.cameras || {}) :
      fields.camera.value === "all" ? ["head_front", "left_wrist", "right_wrist"] : fields.camera.value === "head" ? ["head_front"] : [];
    if (!state.teleopBusy && configured.length && fields.depth.checked) configured.push("head_depth");
    const items = configured.map(name => {
      const item = document.createElement("span");
      const count = metrics.cameras?.[name];
      item.textContent = cameraNames[name] + " · " + (count == null ? "待检测" : count ? "有 ROS 发布端" : "无发布端");
      item.dataset.available = count > 0 ? "true" : "false";
      return item;
    });
    $("teleopCameras").replaceChildren(...items);
    $("teleopCameras").hidden = !items.length;

    const record = state.teleopRecord || {};
    soundFor(phase, record.state);
    const recording = record.state === "recording";
    const saving = record.state === "saving";
    const canRecord = phase === "running" && state.teleopLoggingEnabled && !state.recordPending;
    button("recordTeleop").disabled = !canRecord || recording || saving || !!state.balancePoseBusy;
    for (const action of ["saveTeleop", "discardTeleop"]) button(action).disabled = !canRecord || !recording;
    $("teleopRecordState").textContent = state.recordPending ? "等待确认" :
      recordLabels[record.state] || (phase === "running" && !state.teleopLoggingEnabled ? "本次采集已关闭" : "待命");
    const frames = record.samples != null ? record.samples + " 帧" : null;
    const duration = Number.isFinite(record.elapsed_s) ? " · " + record.elapsed_s.toFixed(1) + " 秒" : "";
    $("teleopRecordDetail").textContent = record.file || record.message ||
      (frames ? frames + duration : "使用 App 或 Pico 手柄 B 键开始采集。");
    for (const input of form.querySelectorAll("input, select, button")) input.disabled = !!state.teleopBusy;
    fields.depth.disabled = !!state.teleopBusy || fields.camera.value === "off";
    for (const name of ["log_hz", "decode"]) fields[name].disabled = !!state.teleopBusy || !fields.logging.checked;
    fields.compress.disabled = !!state.teleopBusy || fields.camera.value === "off";
    fields.jpg.disabled = fields.compress.disabled || !fields.compress.checked;
    for (const name of ["max_velocity", "max_acceleration", "max_jerk"])
      fields[name].disabled = !!state.teleopBusy || !fields.ruckig.checked;
    renderPoses();
    readClips(state.teleopClips || []);
    renderData();
    window.workbenchReplay.render(state);
  }

  function action(name, send) {
    if (window.workbenchReplay.action(name, send)) return true;
    if (name === "startTeleop" || name === "startBalanceTeleop") {
      if (!form.checkValidity()) { selectTab("settings"); form.reportValidity(); return true; }
      storeSettings();
      const options = settings();
      if (name === "startBalanceTeleop" && walkingToggle.checked) options.walking_switch = true;
      send(name, { settings: options });
      return true;
    }
    if (name === "restoreBalancePose" || name === "cancelBalancePose") {
      poseNotice = "";
      const pose = restorePose();
      if (name === "restoreBalancePose" && pose && current.canRestoreBalancePose) send(name, posePayload(pose));
      if (name === "cancelBalancePose" && current.balancePoseBusy) send(name);
      return true;
    }
    if (["saveBalancePose", "renameBalancePose", "deleteBalancePose"].includes(name)) {
      if (current.balancePoseBusy) return true;
      const selected = selectedPose();
      if (name === "deleteBalancePose") {
        if (selected && window.confirm("删除「" + selected.name + "」？"))
          updatePoses(poses.filter(p => p !== selected), "", "已删除「" + selected.name + "」。");
        return true;
      }
      const typedName = poseName.value.trim();
      const nextName = name === "saveBalancePose" && !typedName ? nextPoseName() : typedName;
      if (!nextName || nextName.length > 40) return true;
      if (poses.some(p => p.name.toLocaleLowerCase() === nextName.toLocaleLowerCase() &&
          (name === "saveBalancePose" || p !== selected))) {
        poseNotice = "这组名称已存在，请换一个名称。";
        renderPoses();
      } else if (name === "renameBalancePose" && selected) {
        updatePoses(poses.map(p => p === selected ? { ...p, name: nextName } : p), nextName, "已重命名。");
      } else if (name === "saveBalancePose") {
        const snapshot = capturePose();
        if (snapshot)
          updatePoses([...poses, { name: nextName, ...snapshot }], nextName, "已保存「" + nextName + "」。");
      }
      return true;
    }
    if (name === "exportTeleopBatch") {
      const task = $("teleopBatchTask").value.trim();
      const selection = $("teleopBatchScope").value === "session" ? { session: $("teleopBatchSession").value } : { clips: selectedClips() };
      send(name, { task, ...selection });
      return true;
    }
    if (name === "downloadTeleopBatch") {
      if ($("teleopBatchDataset").value) send(name, { name: $("teleopBatchDataset").value });
      return true;
    }
    if (["inspectTeleop", "preflightTeleop", "exportTeleop", "downloadTeleop", "downloadTeleopExport", "deleteTeleop"].includes(name)) {
      const row = byId.get(clipSelect.value);
      if (row) send(name, { session: row.session, file: row.file });
      return true;
    }
    return false;
  }

  window.workbenchTeleop = { render, action };
})();
