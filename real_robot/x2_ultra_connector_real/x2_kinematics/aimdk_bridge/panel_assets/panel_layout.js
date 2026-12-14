(() => {
  "use strict";
  if (window.x2PanelLayout) return;
  const id = name => document.getElementById(name);
  const text = element => element?.textContent.trim() || "";
  const tabs = [
    ["overview", "总览 · 位姿与夹爪", "总览"],
    ["motion", "运动控制", "运动控制"],
    ["force", "六维力监测", "六维力"],
    ["camera", "机载 RGB-D 相机", "RGB-D"]
  ];
  let mounted = false, active = "", bubble, anchor, describe, pinned = false;
  const pages = new Map(), buttons = new Map();
  let sources, alerts, alertText, alertDetails, alertHelp, readyDetails, readyChip, motionKind, stateChip, bodyChip;
  let publisherButton, publisherPending = false;
  let forceStatus, tareButton, clearTareButton, fitButton, forceStamp, filtered, zero, pendingTare, zeroScope;
  let calibrationProgress = "";
  const displayedHistory = {left: [], right: []}, rawHistory = {left: [], right: []};
  const forcePreview = {left: null, right: null};
  const forcePreviewMaxAge = 1000;
  const forceSides = ["left", "right"];
  const forceSummary = [];
  const cartActual = [];

  function add(tag, className, ...children) {
    const node = document.createElement(tag);
    if (className) node.className = className;
    node.append(...children.filter(child => child != null));
    return node;
  }

  function keep(...nodes) {
    sources.append(...nodes.filter(Boolean));
  }

  function put(node, value) {
    if (node && node.textContent !== value) node.textContent = value;
  }

  function place(trigger, popup) {
    if (popup.hidden || !trigger.getClientRects().length) return;
    const bounds = trigger.getBoundingClientRect(), margin = 8;
    popup.style.maxHeight = Math.max(32, innerHeight - 2 * margin) + "px";
    const w = popup.offsetWidth, naturalHeight = popup.offsetHeight;
    const below = innerHeight - bounds.bottom - 16, above = bounds.top - 16;
    const top = naturalHeight > below && above > below;
    popup.style.maxHeight = Math.max(36, top ? above : below) + "px";
    popup.style.left = Math.max(margin, Math.min(innerWidth - w - margin, bounds.left + bounds.width / 2 - w / 2)) + "px";
    popup.style.top = Math.max(margin, top ? bounds.top - popup.offsetHeight - margin : bounds.bottom + margin) + "px";
  }

  function refreshHelp() {
    if (!anchor) return;
    if (!anchor.getClientRects().length) { closeHelp(); return; }
    const message = describe().filter(Boolean).join("\n\n");
    if (text(bubble) !== message) { put(bubble, message); place(anchor, bubble); }
  }

  function openHelp(button, content, lock = false) {
    if (anchor && anchor !== button) anchor.removeAttribute("aria-describedby");
    anchor = button;
    describe = content;
    pinned = lock;
    button.setAttribute("aria-describedby", bubble.id);
    bubble.hidden = false;
    refreshHelp();
    place(button, bubble);
  }

  function closeHelp() {
    if (anchor) anchor.removeAttribute("aria-describedby");
    anchor = null; describe = null; pinned = false;
    if (bubble) bubble.hidden = true;
  }

  function keepHelpWhileHovered() {
    setTimeout(() => {
      if (anchor && !pinned && document.activeElement !== anchor &&
          !anchor.matches(":hover") && !bubble.matches(":hover")) closeHelp();
    }, 130);
  }

  function tip(label, ...notes) {
    const button = add("button", "help-tip", "?");
    button.type = "button";
    button.setAttribute("aria-label", label + "说明");
    const content = () => [label, ...notes.flatMap(note =>
      typeof note === "function" ? note() : typeof note === "string" ? note : text(note))];
    button.addEventListener("pointerenter", () => openHelp(button, content));
    button.addEventListener("pointerleave", keepHelpWhileHovered);
    button.addEventListener("focus", () => openHelp(button, content));
    button.addEventListener("blur", keepHelpWhileHovered);
    button.addEventListener("click", () => pinned && anchor === button ? closeHelp() : openHelp(button, content, true));
    return button;
  }

  function selectTab(name, updateUrl = true) {
    if (!pages.has(name)) return false;
    if (name !== active) {
      closeHelp();
      readyDetails.open = false;
      const moveFocus = pages.get(active)?.contains(document.activeElement);
      active = name;
      for (const [key, page] of pages) {
        const yes = name === key, button = buttons.get(key);
        page.hidden = !yes;
        button.setAttribute("aria-selected", String(yes));
        button.tabIndex = yes ? 0 : -1;
      }
      if (moveFocus) buttons.get(name).focus();
    }
    const fragment = "#x2-panel-" + name;
    if (updateUrl && location.hash !== fragment) history.replaceState(history.state, "", fragment);
    return true;
  }

  function title(label, ...nodes) {
    return add("div", "compact-heading", add("h2", "", label), ...nodes);
  }

  function commandBar() {
    const stop = document.querySelector(".emergency-bar");
    const stopNote = stop.querySelector("small"), modeHelp = id("mode-help"), limit = id("limit-note"), hold = id("hold-explanation");
    const bodyNote = id("body-state").parentElement.querySelector("p");
    const dragHelp = id("drag-status");
    stateChip = add("span", "compact-state pill");
    bodyChip = add("span", "compact-body");
    const originalState = id("control-state"), originalBody = id("body-state");
    const feedback = id("connection");
    const readiness = id("readiness"), summary = add("summary", "compact-readiness");
    keep(id("readiness-title"));
    readiness.prepend(summary);
    readyDetails = readiness;
    readyChip = add("span", "readiness-chip", "预检 —");
    summary.append(readyChip);
    const checklist = id("startup-checks");
    readiness.addEventListener("toggle", () => {
      if (readiness.open) { closeHelp(); place(summary, checklist); }
    });
    summary.addEventListener("pointerenter", () => {
      if (!readiness.open) openHelp(summary, () => [text(id("readiness-title")), ...Array.from(checklist.children, text)]);
    });
    summary.addEventListener("pointerleave", keepHelpWhileHovered);

    const drag = id("drag-panel");
    drag.append(tip("笛卡尔拖拽", dragHelp));
    const armTip = tip("双臂控制", originalState, limit, hold, id("notice"));
    const bodyTip = tip("腰腿控制", originalBody, bodyNote);
    const stopTip = tip("阻尼急停", id("emergency-status"), stopNote);
    keep(originalState, originalBody, modeHelp, limit, hold, bodyNote, dragHelp, stopNote);
    const mode = id("control-mode");
    mode.setAttribute("aria-label", "控制模式");
    for (const [name, label] of Object.entries({sync:"对齐", arm:"启动", hold:"保持", "body-zero":"腰腿回零",
      "body-hold":"腰腿保持", "emergency-stop":"急停", "emergency-reset":"解锁"})) {
      id(name).dataset.short = label;
    }
    const modeUnit = add("div", "cmd-unit mode-unit", mode, tip("控制模式", modeHelp,
      "切换前先保持，新模式接管时会捕获当前位置。", () => drag.hidden ? "" : text(dragHelp)));
    const primary = add("div", "cmd-unit arm-unit", id("sync"), id("arm"), id("hold"), armTip);
    const body = add("div", "cmd-unit body-unit", id("body-zero"), id("body-hold"), bodyTip, bodyChip);
    const safety = add("div", "cmd-unit stop-unit", id("emergency-stop"), id("emergency-reset"), stopTip);
    keep(id("emergency-status"));
    stop.remove();
    return add("div", "command-strip", modeUnit, stateChip, readiness, drag, primary, body, safety, feedback);
  }

  function createPoseCards() {
    const poses = id("current-poses");
    const poseNote = poses.parentElement.querySelector(".tuning-note");
    for (const card of poses.children) {
      const details = card.querySelector(".pose-details");
      card.querySelector("h3").after(tip("法兰位姿", poseNote,
        ...details.querySelectorAll("p"), id("pose-status")));
      keep(details);
    }
    return poses;
  }

  function createGripperCards() {
    const grippers = id("grippers");
    for (const card of grippers.children) {
      const notes = card.querySelector(".gripper-meta"), header = card.querySelector(".gripper-heading");
      header.querySelector("h3").after(tip("夹爪开合与力度", id("gripper-note"),
        "力度为归一化上限，单位不是 N·m。开度 0% 为全闭，100% 为全开。", notes));
      keep(card.querySelector(".joint-range"));
    }
    return grippers;
  }

  function createForceSummary() {
    const details = add("button", "compact-link", "详情 →");
    details.type = "button";
    details.addEventListener("click", () => selectTab("force"));
    const card = add("article", "summary-card", title("六维力速览", details));
    for (const [index, side] of ["left", "right"].entries()) {
      const axes = add("div", "summary-axes");
      for (const [axis, name] of ["Fx", "Fy", "Fz"].entries()) {
        const value = add("strong", "", "—");
        forceSummary.push([value, id("value-" + side + "-" + axis)]);
        axes.append(add("div", "", add("span", "", name), value));
      }
      const validity = add("span", "pill neutral", "等待数据");
      forceSummary.push([validity, id("force-status-" + side)]);
      card.append(add("div", "summary-side", add("div", "summary-label", index ? "右臂 · N" : "左臂 · N", validity), axes));
    }
    return card;
  }

  function motionPanel(poses) {
    const joint = id("joint-section"), cart = id("cartesian-panel"), pd = id("pd-status"), status = id("cartesian-status");
    const rebase = id("cartesian-rebase");
    const cartNotes = [...cart.querySelectorAll(".tuning-note")];
    const rebaseNote = rebase.parentElement.querySelector("span");
    const jointGrid = id("arms"), cartGrid = id("cartesian-arms");
    const jointBar = title("双臂 14 关节 PD", tip("关节目标与增益", pd,
      "关节滑条显示目标角。每个关节下方显示模型限位，可从关节名称提示查看已下发的 P / D。"), id("apply-pd"));
    const cartBar = title("双臂 6D 笛卡尔阻抗", tip("末端增量、参考与增益", ...cartNotes, rebaseNote,
      "旋转实测列为 torso_link 下的 RPY，旋转目标列为法兰局部系的旋转向量增量。"),
      add("div", "compact-actions", rebase, id("apply-cartesian-gains")));
    keep(pd, ...cartNotes, rebaseNote);
    joint.replaceChildren(jointBar, jointGrid);
    cart.replaceChildren(cartBar, cartGrid);
    for (const row of jointGrid.querySelectorAll(".joint-row")) {
      const inputs = row.querySelector(".pd-inputs"), slider = row.querySelector("input[type=range]");
      const actualGains = row.querySelector(".pd-actual"), names = row.querySelector(".joint-heading");
      const target = row.querySelector(".target-value"), limits = row.querySelector(".joint-range");
      names.firstElementChild.append(tip("关节限位与已下发参数", actualGains, limitLabel(limits)));
      row.replaceChildren(names, add("div", "row-slider", slider, limits), target, inputs);
      keep(actualGains);
    }
    for (const [armIndex, card] of [...cartGrid.children].entries()) {
      const side = armIndex ? "right" : "left";
      const position = id("cartesian-position-" + side);
      card.querySelector("h3").after(tip("当前法兰位置", position, status));
      keep(position);
      for (const [j, row] of [...card.querySelectorAll(".cartesian-row")].entries()) {
        const axis = row.querySelector(".cartesian-axis"), target = axis.lastElementChild;
        const actual = add("small", "joint-actual", "实测 —");
        cartActual.push([actual, poses.querySelector("#pose-actual-" + side + "-" + j), j < 3 ? " mm" : "°"]);
        axis.append(actual);
        row.replaceChildren(axis, row.querySelector("input[type=range]"), target, row.querySelector(".pd-inputs"));
      }
    }
    return [joint, cart];
  }

  function limitLabel(node) {
    return () => "模型范围 " + [...node.children].map(text).join(" ～ ");
  }

  function cameraPanel() {
    const camera = id("camera-panel");
    if (!camera) return add("div", "camera-stage camera-unavailable", "当前机载面板未启用 RGB-D 相机预览。");
    const toolbar = camera.querySelector(".camera-toolbar"),
      grid = camera.querySelector(".camera-grid");
    const cameraNote = camera.querySelector(".camera-note"), cameraStatus = id("camera-status"), folderStatus = id("camera-folder-status");
    const buttons = toolbar.querySelector(".actions");
    const folderName = id("camera-folder-name");
    const strip = add("div", "compact-camera-bar", id("camera-source"), tip("相机预览和单帧采集", cameraStatus, cameraNote, folderStatus, () => folderName.value),
      folderName, id("camera-folder-pick"), id("camera-folder-clear"), buttons);
    keep(cameraNote, cameraStatus, folderStatus);
    const result = id("camera-capture-result");
    const resultLabel = add("details", "capture-detail", add("summary", "", "采集详情"), result);
    resultLabel.addEventListener("toggle", () => {
      if (resultLabel.open) place(resultLabel.querySelector("summary"), result);
    });
    const compactResult = add("div", "camera-result-line");
    const last = add("span", "camera-last");
    const updateCapture = () => {
      const message = text(result);
      put(last, message);
      last.classList.toggle("capture-warning", /未完成|失败|无法|已过期/.test(message));
    };
    new MutationObserver(updateCapture).observe(result, { childList: true, subtree: true, characterData: true });
    updateCapture();
    compactResult.append(last, resultLabel, tip("最近一次 RGB 采集", result));
    // Legacy pages used a details wrapper with an intrinsic-height content box.
    // Keep the public ID and all controls, using a viewport-sized section instead.
    const root = camera.tagName === "DETAILS" ? add("section", "camera-panel") : camera;
    if (root !== camera) camera.replaceWith(root);
    root.id = "camera-panel";
    root.classList.add("compact-camera");
    root.replaceChildren(strip, grid, compactResult);
    return root;
  }

  function modelOptions() {
    const payload = id("apply-payload")?.closest("section");
    const waist = id("waist-gravity")?.closest("section");
    if (!payload && !waist) return null;
    if (payload) {
      const note = payload.querySelector("p");
      if (note) {
        payload.append(tip("夹爪载荷选择", note, id("payload-status")));
        keep(note);
      }
    }
    const summary = add("summary", "", "载荷与腰部");
    const content = add("div", "model-popup", payload, waist);
    const details = add("details", "panel-model-options", summary, content);
    details.addEventListener("toggle", () => { if (details.open) place(summary, content); });
    document.addEventListener("pointerdown", event => { if (details.open && !details.contains(event.target)) details.open = false; });
    document.addEventListener("keydown", event => { if (event.key === "Escape") details.open = false; });
    window.addEventListener("resize", () => { if (details.open) place(summary, content); });
    return details;
  }

  function publisherControl() {
    const button = add("button", "", "关闭发布");
    button.id = "publisher-control";
    button.type = "button";
    button.hidden = true;
    button.title = "关闭后释放工作台的双臂、腰腿、夹爪和头部急停发布器";
    button.addEventListener("click", async () => {
      const publishing = state?.publisher_control;
      if (!publishing?.available || publisherPending) return;
      const enabled = !publishing.enabled && !publishing.groups.length;
      if (!enabled && state.backend === "robot" && !window.confirm(
        "关闭发布会停止工作台的双臂和腰腿保持及重力补偿，并停用软件急停。确认机器人已有独立支撑、活动区域已清空，再释放给其他程序。"
      )) return;
      publisherPending = true;
      button.disabled = true;
      try {
        await command("publisher_control", { enabled, confirmed: !enabled });
        toast(enabled ? "已请求开启发布权限，等待后端状态更新" : "已请求释放，等待面板显示发布已关闭");
      } catch (error) {
        toast(error.message);
      } finally {
        setTimeout(() => { publisherPending = false; refresh(); }, 600);
      }
    });
    return button;
  }

  function forceTools() {
    tareButton = add("button", "", "当前姿态去零");
    tareButton.type = "button";
    tareButton.addEventListener("click", () => {
      if (pendingTare) { pendingTare = null; calibrationProgress = "已取消去零"; refresh(); return; }
      const anchor = forceAnchor(state);
      if (!anchor || !window.confirm("请确认双臂空载、无人触碰且保持静止。确认后采集有效力估计用于当前姿态去零。")) return;
      pendingTare = {deadline: performance.now() + 12000, start: null, last: null, anchor, rows: []};
      calibrationProgress = "等待有效静止数据…";
      refresh();
    });
    clearTareButton = add("button", "", "清除去零");
    clearTareButton.type = "button";
    clearTareButton.title = "恢复去零前的六维力显示";
    clearTareButton.addEventListener("click", () => {
      pendingTare = null;
      zero = null;
      const saved = storeForceZero();
      resetForcePreview();
      calibrationProgress = saved ? "已清除去零" : "已清除当前显示的去零，保存记录清除失败";
      refresh();
    });
    fitButton = add("button", "", "关节摩擦标定");
    fitButton.type = "button";
    fitButton.addEventListener("click", () => {
      location.hash = "x2-action-wrench-calibration";
    });
    forceStatus = add("span", "force-tool-status");
    forceStatus.setAttribute("role", "status");
    forceStatus.title = "实线为当前显示，虚线为原始估计";
    return add("div", "force-toolbar", tareButton, clearTareButton, fitButton, forceStatus);
  }

  function forceAnchor(current) {
    const waist = current?.waist_feedback;
    const values = current?.q_rad;
    if (!values || values.length !== 14 || !values.every(Number.isFinite) || !waist?.fresh || !waist.stationary ||
        waist.q_rad?.length !== 3 || !waist.q_rad.every(Number.isFinite)) return null;
    return { instance: current.instance_id, q: values, waist: waist.q_rad,
      load: JSON.stringify(current.gripper_payload?.active || null),
      hands: current.gripper_commands_sent,
      calibrated: current.wrench_calibration?.profile_id ?? null,
      openings: forceSides.map(side => current.grippers?.sides?.[side]?.position ?? null) };
  }

  function sameForceAnchor(first, next) {
    const close = (a, b, limit) => a?.length && b?.length === a.length && a.every((v, i) => Math.abs(v - b[i]) <= limit);
    return next && first.instance === next.instance && first.load === next.load && first.hands === next.hands &&
      first.calibrated === next.calibrated && close(first.q, next.q, .012) && close(first.waist, next.waist, .012) &&
      first.openings.every((v, i) => v === null ? next.openings[i] === null : next.openings[i] !== null && Math.abs(v - next.openings[i]) <= .03);
  }

  function tareBlock(current, anchor, disconnected, busy) {
    if (disconnected || current?.connection !== "live") return "等待实机反馈";
    if (current.emergency_stop?.latched) return "急停已锁定";
    if (busy) return "关节摩擦标定正在运行";
    if (!anchor) return "等待有效的双臂和腰部姿态";
    const arm = current.joint_capture_sample?.velocity_rad_s;
    const waist = current.waist_feedback?.dq_rad_s;
    if (arm?.length !== 14 || waist?.length !== 3 || ![...arm, ...waist].every(Number.isFinite))
      return "等待关节速度反馈";
    if ([...arm, ...waist].some(value => Math.abs(value) >= .04)) return "双臂或腰部尚未停稳";
    return "";
  }

  function median(values) {
    const sorted = [...values].sort((a, b) => a - b), k = Math.floor(sorted.length / 2);
    return sorted.length % 2 ? sorted[k] : (sorted[k - 1] + sorted[k]) / 2;
  }

  function storeForceZero() {
    if (!zeroScope?.key) return !zero;
    try {
      if (zero) window.localStorage.setItem(zeroScope.key, JSON.stringify(zero));
      else window.localStorage.removeItem(zeroScope.key);
      return true;
    } catch {
      return false;
    }
  }

  function restoreForceZero(current) {
    if (!current?.backend || current.connection !== "live") return false;
    const robot = current.backend === "robot" && current.wrench_calibration?.identity?.robot;
    const key = robot ? `x2.force.zero.v1.${robot}` : null;
    const scope = key || `${current.backend}:${current.instance_id}`;
    if (zeroScope?.scope === scope) return false;
    zeroScope = {scope, key};
    zero = null;
    if (key) {
      try {
        const saved = JSON.parse(window.localStorage.getItem(key));
        if (Array.isArray(saved) && saved.length === 2 && saved.every(row =>
          Array.isArray(row) && row.length === 6 && row.every(Number.isFinite))) zero = saved;
      } catch {
        // A stored zero is optional when browser storage is unavailable.
      }
    }
    return true;
  }

  function resetForcePreview() {
    filtered = forceStamp = null;
    for (const side of forceSides) {
      forcePreview[side] = null;
      displayedHistory[side].length = rawHistory[side].length = 0;
    }
  }

  function updateForce(current, disconnected) {
    const wrench = current?.wrench;
    const anchorSample = forceAnchor(current);
    const cal = current?.wrench_calibration;
    const frameValid = !disconnected && current?.connection === "live" && Number.isFinite(current.wrench_age_ms) &&
      current.wrench_age_ms <= 150 && Number.isFinite(wrench?.available_at_s);
    const validSides = forceSides.map(side => frameValid && wrench.arms?.[side]?.valid &&
      wrench.arms[side].wrench?.length === 6 && wrench.arms[side].wrench.every(Number.isFinite));
    const valid = validSides.some(Boolean);
    const now = performance.now();
    const native = window.x2WrenchCalibrationHost;
    const tareReason = tareBlock(current, anchorSample, disconnected, native?.busy);
    const canTare = !tareReason;
    fitButton.disabled = !native || (!native.busy && (disconnected || !native.available));
    put(fitButton, native?.busy ? "停止标定" : "关节摩擦标定");
    fitButton.title = native && !native.available && !native.busy ? "需要支持摩擦标定的机载面板" : "";
    const newEpoch = forceStamp && forceStamp.instance !== current?.instance_id;
    const profile = cal?.profile_id ?? null;
    const newProfile = forceStamp && forceStamp.profile !== profile;
    const newZeroScope = !disconnected && restoreForceZero(current);
    if (newEpoch || newProfile || newZeroScope || disconnected) resetForcePreview();
    const stamp = wrench?.available_at_s;
    if (pendingTare) {
      if (newEpoch || newZeroScope || native?.busy || current?.emergency_stop?.latched) {
        pendingTare = null;
        calibrationProgress = current?.emergency_stop?.latched ? "急停已锁定，去零已取消" : "会话变化，去零已取消";
      } else if (anchorSample && !sameForceAnchor(pendingTare.anchor, anchorSample)) {
        pendingTare = null;
        calibrationProgress = "姿态或载荷变化，去零已取消";
      } else if (performance.now() >= pendingTare.deadline) {
        pendingTare = null;
        calibrationProgress = "有效六维力帧不足，去零未完成";
      }
    }
    const correction = cal?.applied_at_s === stamp ? cal?.correction : null;
    const mask = (cal?.profile_id || "") + ":" + forceSides.map((side, i) =>
      validSides[i] ? Number(!!correction?.[side]) : "-").join("");
    const tareFrame = pendingTare && canTare && validSides.every(Boolean) &&
      (!pendingTare.anchor.calibrated || forceSides.every(side => correction?.[side]));
    if (pendingTare && !tareFrame) {
      calibrationProgress = tareReason || `等待有效六维力数据（${pendingTare.rows.length}/15 帧）`;
    }
    if (valid && (!forceStamp || newEpoch || stamp !== forceStamp.time || mask !== forceStamp.mask ||
        (tareFrame && pendingTare.last === null))) {
      const values = forceSides.map((side, i) => validSides[i]
        ? wrench.arms[side].wrench.map((v, j) => v + (correction?.[side]?.[j] ?? 0)) : []);
      const dt = stamp - (forceStamp?.time ?? stamp);
      if (tareFrame && (pendingTare.last === null || stamp > pendingTare.last)) {
        const sample = pendingTare;
        sample.start ??= stamp;
        sample.last = stamp;
        sample.rows.push(values);
        const elapsed = stamp - sample.start;
        calibrationProgress = `正在去零（${Math.min(elapsed, 4).toFixed(1)} / 4 秒，${sample.rows.length} 帧）`;
        if (elapsed >= 4 && sample.rows.length >= 15) {
          zero = values.map((v, side) => v.map((_, i) => median(sample.rows.map(row => row[side][i]))));
          const saved = storeForceZero();
          resetForcePreview();
          pendingTare = null;
          calibrationProgress = saved ? "" : "去零仅保留在当前页面";
        }
      }
      const zeroBias = (side, axis) => zero?.[side][axis] ?? 0;
      if (!filtered || !forceStamp || newEpoch || mask !== forceStamp.mask || !(dt > 0 && dt <= .35)) {
        filtered = values.map((v, side) => v.map((x, i) => x - zeroBias(side, i)));
      } else {
        const gain = 1 - Math.exp(-2 * Math.PI * 4 * dt);
        filtered = filtered.map((v, side) => v.map((x, i) => x + gain * (values[side][i] - zeroBias(side, i) - x)));
      }
      forceStamp = {time: stamp, instance: current.instance_id, profile, mask};
      forceSides.forEach((side, i) => {
        if (!validSides[i]) return;
        const arm = wrench.arms[side], raw = arm.raw_wrench;
        const previous = forcePreview[side], rawValue = raw?.length === 6 && raw.every(Number.isFinite) ? [...raw] : [...arm.wrench];
        if (previous && stamp < previous.stamp) return;
        const at = now - Math.max(0, current.wrench_age_ms);
        forcePreview[side] = {stamp, at: previous?.stamp === stamp ? Math.min(previous.at, at) : at, values: filtered[i]};
        if (previous && stamp === previous.stamp) {
          displayedHistory[side][displayedHistory[side].length - 1] = filtered[i];
          rawHistory[side][rawHistory[side].length - 1] = rawValue;
          return;
        }
        displayedHistory[side].push(filtered[i]);
        rawHistory[side].push(rawValue);
        if (displayedHistory[side].length > 80) { displayedHistory[side].shift(); rawHistory[side].shift(); }
      });
    }
    forceSides.forEach((side, i) => {
      const last = forcePreview[side], recent = last && now - last.at <= forcePreviewMaxAge;
      const fresh = validSides[i] && last?.stamp === stamp;
      const held = !fresh && recent && !current?.emergency_stop?.latched;
      const badge = id(`force-status-${side}`);
      const confirmed = fresh && current?.quality?.physical_assumptions_confirmed;
      put(badge, fresh ? confirmed ? current.backend === "demo" ? "仿真有效" : "有效" : "诊断预览" :
        held ? "上次读数" : "等待估计");
      if (badge) {
        badge.className = "pill " + (confirmed ? "" : "warn");
        badge.title = held ? "暂未收到新估计，显示最近一个有效读数" : "";
      }
      for (let axis = 0; axis < 6; axis++) {
        put(id(`value-${side}-${axis}`), fresh || held ? last.values[axis].toFixed(2) : "—");
        const line = id(`line-${side}-${axis}`);
        if (!line) continue;
        const points = displayedHistory[side].map(row => row[axis]);
        const raw = rawHistory[side].map(row => row[axis]);
        let background = line.parentElement.querySelector(".raw-force-line");
        if (!background) {
          background = document.createElementNS("http://www.w3.org/2000/svg", "polyline");
          background.setAttribute("class", "raw-force-line");
          line.before(background);
        }
        const low = points.length ? Math.min(...points, ...raw) : 0;
        const range = points.length ? Math.max(.1, Math.max(...points, ...raw) - low) : 1;
        const plot = series => series.map((x, k) => `${k*100/79},${20-(x-low)*16/range}`).join(" ");
        line.setAttribute("points", plot(points));
        background.setAttribute("points", plot(raw));
      }
    });
    const saved = cal?.friction_active ? "已应用关节摩擦修正" : cal?.saved
      ? cal?.correction ? "已加载摩擦标定 · 当前无滑动修正" : "摩擦标定已保存，等待有效的力估计"
      : "当前显示未校正估计";
    const rms = forceSides.map((side, i) => {
      const result = cal?.metrics?.[side];
      const before = result?.joint_rms_before_Nm, after = result?.joint_rms_after_Nm;
      return Number.isFinite(before) && Number.isFinite(after)
        ? `${i === 0 ? "左" : "右"} ${before.toFixed(3)}→${after.toFixed(3)}` : "";
    }).filter(Boolean).join(" / ");
    tareButton.disabled = !pendingTare && !canTare;
    put(tareButton, pendingTare ? "取消去零" : zero ? "重新去零" : "当前姿态去零");
    tareButton.title = tareButton.disabled ? tareReason : "";
    clearTareButton.disabled = !zero;
    const message = [calibrationProgress, zero && "去零已应用", saved, native?.message,
      rms && `留出档摩擦 RMS ${rms} N·m`].filter(Boolean).join(" · ");
    put(forceStatus, message);
    forceStatus.title = message;
  }

  function refresh() {
    if (!mounted) return;
    // The old Dashboard also declares this readback object; this presenter never writes it.
    const current = typeof state === "undefined" ? null : state;
    const checks = id("startup-checks");
    const pending = checks.querySelectorAll(".pending").length, total = checks.children.length;
    put(readyChip, total ? "预检 " + (total - pending) + "/" + total : "预检 —");
    readyChip.classList.toggle("pending", pending > 0);
    const faulted = id("control-state").textContent.includes("故障");
    const modeState = current?.control_state;
    const publishing = current?.publisher_control;
    const released = publishing?.available && !publishing.enabled;
    const releaseIncomplete = released && publishing.groups.length > 0;
    const shortState = { observe: "只读", idle: "待机", armed: "已接管", holding: "保持", damping: "阻尼", fault: "故障", released: "发布已关闭" };
    put(stateChip, faulted ? "故障" : releaseIncomplete ? "释放未完成" : (shortState[modeState] || "等待"));
    stateChip.classList.toggle("warn", faulted || releaseIncomplete);
    const body = current?.body_zero;
    put(bodyChip, text(id("body-state")));
    const cart = id("control-mode").value === "cartesian";
    put(motionKind, cart ? "6D 阻抗" : "14 关节 PD");
    updateForce(current, id("connection").classList.contains("warn"));
    for (const [dst, source] of forceSummary) {
      put(dst, text(source));
      if (source.classList.contains("pill")) dst.className = source.className;
    }
    for (const [dst, source, unit] of cartActual) {
      const value = text(source) || "—";
      put(dst, "实测 " + value + (value === "—" ? "" : unit));
    }

    const warnings = [], details = [];
    const warn = (summary, detail) => {
      warnings.push(summary);
      if (detail) details.push(detail);
    };
    const disconnected = id("connection").classList.contains("warn");
    publisherButton.hidden = !publishing?.available;
    publisherButton.disabled = publisherPending || disconnected || !!current?.emergency_stop?.latched ||
      (!!current?.control_owner && current.control_owner !== clientId);
    put(publisherButton, releaseIncomplete ? "重试释放" : released ? "开启发布" : "关闭发布");
    publisherButton.classList.toggle("released", !!released);
    if (publishing?.available) id("emergency-stop").disabled = !!released;
    if (current?.emergency_stop?.latched) warn("急停已锁定", text(id("emergency-status")));
    if (released) warn(releaseIncomplete ? "发布器释放未完成" : "请使用实体急停",
      publishing.release_error || "发布已关闭，软件急停不可用");
    if (disconnected) warn("反馈断开", text(id("notice")));
    else if (current && current.connection !== "live") warn("等待反馈", text(id("connection")));
    if (faulted || current?.fault) warn("双臂控制故障", text(id("notice")));
    else if (current?.last_request_error || (modeState !== "damping" && (current?.error || current?.arm_blocked))) {
      warn("双臂控制请求未完成", text(id("notice")) || current.last_request_error);
    }
    if (body?.fault || body?.feedback_error) warn("腰腿反馈异常", text(id("body-state")));
    if (current?.waist_gravity?.reason) warn("腰部补偿异常", text(id("waist-gravity-status")));
    if (current?.gripper_error) warn("夹爪控制异常", text(id("gripper-note")));
    const cameraStatus = text(id("camera-status"));
    if (cameraStatus && !/^(独立于手臂控制|实时预览)/.test(cameraStatus)) warn("相机状态异常", cameraStatus);
    const message = [...new Set(warnings)].join(" · ");
    put(alertText, message);
    put(alertDetails, [...new Set(details)].join(" ｜ "));
    alerts.hidden = !message;
    alerts.classList.toggle("critical", current?.emergency_stop?.latched || faulted || disconnected);
    alertHelp.hidden = !message;
    refreshHelp();
  }

  function install() {
    if (mounted || !id("joint-0") || !id("emergency-stop")) return;
    const main = document.querySelector("main");
    const legacy = !document.body.hasAttribute("data-panel-document");
    if (legacy && !window.x2HostPanelCss) return;
    sources = add("div", "panel-explanations");
    sources.hidden = true;
    bubble = add("div", "panel-bubble");
    bubble.id = "panel-help-bubble";
    bubble.setAttribute("role", "tooltip");
    bubble.hidden = true;
    bubble.addEventListener("pointerleave", keepHelpWhileHovered);
    document.body.append(sources, bubble);

    const intro = main.querySelector(".intro"), header = document.querySelector("body > header");
    const forceNotes = main.querySelector(".explain"), forceNote = main.querySelector(".force-note");
    keep(id("gripper-note"), id("notice"), id("pose-status"), header, forceNotes, forceNote);
    const endpoint = id("endpoint"), mode = id("mode");
    const connection = id("connection");
    keep(connection);
    const command = commandBar();
    alertText = add("span", "panel-warning-text");
    alertText.setAttribute("role", "status");
    alertDetails = add("span");
    keep(alertDetails);
    alertHelp = tip("状态与告警", alertText, alertDetails);
    alerts = add("div", "panel-warning", add("span", "warning-mark", "⚠"), alertText, alertHelp);
    alerts.hidden = true;

    const tabBar = add("div", "panel-tabs");
    tabBar.setAttribute("role", "tablist");
    tabBar.setAttribute("aria-label", "控制面板子页");
    publisherButton = publisherControl();
    const navigation = add("div", "panel-nav", tabBar, add("div", "panel-nav-actions", publisherButton, modelOptions()));
    const stage = add("div", "panel-pages");
    for (const [key, full, short] of tabs) {
      const button = add("button", "panel-tab", add("span", "tab-full", full), add("span", "tab-short", short));
      button.type = "button";
      if (key === "motion") { motionKind = add("small", "tab-mode"); button.append(motionKind); }
      button.id = "panel-tab-" + key;
      button.setAttribute("role", "tab");
      button.setAttribute("aria-controls", "panel-page-" + key);
      button.setAttribute("aria-label", full);
      button.addEventListener("click", () => selectTab(key));
      const page = add("section", "panel-page page-" + key);
      page.id = "panel-page-" + key;
      page.setAttribute("role", "tabpanel");
      page.setAttribute("aria-labelledby", button.id);
      pages.set(key, page); buttons.set(key, button);
      tabBar.append(button); stage.append(page);
    }
    tabBar.addEventListener("keydown", event => {
      const index = tabs.findIndex(tab => buttons.get(tab[0]) === event.target);
      const offsets = { ArrowRight: 1, ArrowLeft: -1 };
      if (index < 0 || !(event.key in offsets) && !["Home", "End"].includes(event.key)) return;
      const next = event.key === "Home" ? 0 : event.key === "End" ? tabs.length - 1 : (index + offsets[event.key] + tabs.length) % tabs.length;
      event.preventDefault();
      selectTab(tabs[next][0]); buttons.get(tabs[next][0]).focus();
    });

    const poses = createPoseCards(), grippers = createGripperCards(), force = id("forces");
    pages.get("overview").append(poses, add("div", "overview-bottom", grippers, createForceSummary()));
    pages.get("motion").append(...motionPanel(poses));
    pages.get("force").append(forceTools(), force);
    for (const card of force.children) {
      const head = card.querySelector(".card-head");
      head.querySelector("h3").after(tip("法兰六维力", forceNote, forceNotes.querySelector("p"),
        "Fx / Fy / Fz 为 N，Mx / My / Mz 为 N·m。",
        card.querySelector(".force-meta")));
    }
    pages.get("camera").append(cameraPanel());
    const footer = add("footer", "panel-telemetry", id("feedback-age"), id("display-age"), id("force-age"),
      id("command-count"), mode, add("span", "telemetry-end", "本地 ", endpoint));
    keep(intro);
    document.documentElement.dataset.panelLayout = "v4";
    if (legacy) {
      const style = new CSSStyleSheet();
      style.replaceSync(window.x2HostPanelCss);
      document.adoptedStyleSheets = [...document.adoptedStyleSheets, style];
      document.querySelectorAll('link[rel="stylesheet"][href="/styles.css"]').forEach(link => { link.disabled = true; });
    }
    main.replaceChildren(command, navigation, alerts, stage, footer);
    mounted = true;
    const requested = location.hash.match(/^#x2-panel-(\w+)$/)?.[1];
    selectTab(pages.has(requested) ? requested : "overview");
    // A legacy backend keeps updating the old IDs; observe only the relevant text nodes.
    const observer = new MutationObserver(refresh);
    for (const node of [id("notice"), id("emergency-status"), id("connection"), id("readiness-title"), id("camera-status")]) {
      if (node) observer.observe(node, {childList: true, characterData: true, subtree: true});
    }
    document.addEventListener("keydown", event => {
      if (event.key === "Escape") { closeHelp(); readyDetails.open = false; }
    });
    window.addEventListener("resize", () => {
      if (anchor) place(anchor, bubble);
      if (readyDetails.open) place(readyDetails.querySelector("summary"), id("startup-checks"));
    });
    window.addEventListener("hashchange", () => selectTab(location.hash.slice("#x2-panel-".length), false));
    refresh();
  }

  window.x2PanelLayout = { install, selectTab, refresh };
  if (document.readyState === "complete") install();
  else document.addEventListener("DOMContentLoaded", install, {once: true});
})();
