(() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const cameras = $("replayCameras");
  const cameraSelect = $("replayCamera");
  const cameraNames = { head_front: "头部", left_wrist: "左腕", right_wrist: "右腕" };
  const slider = $("replayFrame");
  const selector = $("replayEpisode");
  const poseTrack = $("replayTrack");
  const valueTrack = $("replayJoint");
  const play = $("replayPlay");
  let result, requestUrl, media = [], curves = [];
  const trackColors = { action: "#5596ff", "observation.state": "#35c6a2" };
  let time = 0, frame = 0, lastFrame = -1, playing = false, previousTick = null, animation = 0;
  let catalogKey = "", loadError = "";

  function indexAt(seconds, times) {
    let left = 0, right = times.length;
    while (left + 1 < right) {
      const mid = (left + right) >> 1;
      if (times[mid] <= seconds + 1e-8) left = mid;
      else right = mid;
    }
    return left;
  }

  function populate(select, values) {
    select.replaceChildren(...values.map(([value, label]) => {
      const el = document.createElement("option");
      el.value = value;
      el.textContent = label;
      return el;
    }));
    select.disabled = !values.length;
  }

  function render(state) {
    const catalog = state.replayCatalog;
    const key = JSON.stringify(catalog || null);
    if (key !== catalogKey) {
      catalogKey = key;
      populate(selector, (catalog?.episodes || []).map(item => [item.index, `第 ${item.index} 段 · ${item.frames} 帧`]));
    }
    $("replayOpen").disabled = !!state.replayBusy;
    $("replayPath").disabled = !!state.replayBusy;
    $("replayOpenPath").disabled = !!state.replayBusy;
    selector.disabled = !!state.replayBusy || !selector.options.length;
    $("replayLoad").disabled = selector.disabled;
    if ((state.replayUrl || null) !== requestUrl) load(state.replayUrl || null);
    $("replayStatus").textContent = loadError || state.replayStatus || "选择已下载的 LeRobot v3 数据集目录。";
  }

  function pause() {
    playing = false;
    for (const entry of media) entry.video.pause();
    cancelAnimationFrame(animation);
    previousTick = null;
    play.textContent = "播放";
  }

  function alignCamera(entry, force = false) {
    const { video } = entry;
    if (!entry.ready) return;
    const target = Math.min(time, video.duration);
    const limit = Math.max(.04, 1.35 / result.fps);
    if (force || (!video.seeking && Math.abs(video.currentTime - target) > limit))
      video.currentTime = target;
  }

  function seek(seconds) {
    if (!result) return;
    time = Math.max(0, Math.min(result.duration, seconds));
    for (const entry of media) alignCamera(entry, true);
    update();
  }

  function tick(now) {
    if (!playing || !result) return;
    const clock = media.find(({ ready, video }) => ready && !video.paused && !video.ended);
    if (clock) {
      if (!clock.video.seeking) time = Math.min(result.duration, clock.video.currentTime);
    } else if (previousTick !== null) {
      time = Math.min(result.duration, time + (now - previousTick) * Number($("replaySpeed").value) / 1000);
    }
    for (const entry of media) if (entry !== clock) alignCamera(entry);
    previousTick = now;
    update();
    if (time >= result.duration) { pause(); return; }
    animation = requestAnimationFrame(tick);
  }

  function startCamera(entry) {
    const { video } = entry;
    if (entry.ready && time < video.duration) video.play().catch(error => {
      if (error.name === "AbortError" || !media.includes(entry)) return;
      entry.ready = false;
      entry.label.textContent = entry.name + " · 无法播放";
    });
  }

  function toggle() {
    if (!result) return;
    if (playing) { pause(); return; }
    if (time >= result.duration) seek(0);
    for (const entry of media) {
      alignCamera(entry, true);
      startCamera(entry);
    }
    playing = true;
    play.textContent = "暂停";
    previousTick = null;
    animation = requestAnimationFrame(tick);
  }

  function showCameraFocus() {
    const focus = cameraSelect.value;
    for (const [index, entry] of media.entries()) {
      entry.tile.hidden = focus !== "all" && focus !== String(index);
      entry.tile.setAttribute("aria-pressed", String(focus === String(index)));
      entry.tile.title = focus === "all" ? "点击放大 " + entry.name : "点击返回多视角";
    }
    cameras.classList.toggle("replay-cameras-single", media.length < 2 || focus !== "all");
  }

  function mountCameras(entries, url) {
    for (const { video } of media) {
      video.removeAttribute("src");
      video.load();
    }
    media = entries.map((camera, index) => {
      const tile = document.createElement("button");
      tile.type = "button";
      tile.className = "replay-camera";
      const label = document.createElement("span");
      const video = document.createElement("video");
      video.muted = video.playsInline = true;
      video.preload = "metadata";
      const name = cameraNames[camera.name] || camera.name;
      video.dataset.camera = camera.name;
      video.setAttribute("aria-label", name);
      label.textContent = name;
      tile.append(video, label);
      const entry = { video, tile, label, name, ready: false };
      tile.addEventListener("click", () => {
        if (entries.length < 2) return;
        cameraSelect.value = cameraSelect.value === "all" ? String(index) : "all";
        showCameraFocus();
      });
      video.addEventListener("loadedmetadata", () => {
        if (!media.includes(entry) || !Number.isFinite(video.duration) || video.duration <= 0) return;
        entry.ready = true;
        video.playbackRate = Number($("replaySpeed").value);
        alignCamera(entry, true);
        if (playing) startCamera(entry);
      });
      video.addEventListener("error", () => {
        if (!media.includes(entry)) return;
        entry.ready = false;
        label.textContent = name + " · 视频无法读取";
      });
      video.src = new URL(camera.file, url).href;
      return entry;
    });
    cameras.replaceChildren(...media.map(entry => entry.tile));
    populate(cameraSelect, entries.length ?
      [["all", "全部相机"], ...media.map(({ name }, i) => [i, name])] : []);
    cameraSelect.disabled = entries.length < 2;
    $("replayVideoNote").textContent = entries.length ? "" : "这段没有本地视频，可单独回放动作。";
    showCameraFocus();
  }

  async function load(url) {
    requestUrl = url;
    loadError = "";
    pause();
    result = null;
    mountCameras([], url);
    $("replayContent").hidden = true;
    if (!url) return;
    try {
      const response = await fetch(url, { cache: "no-store" });
      if (!response.ok) throw Error("回放结果读取失败。");
      const data = await response.json();
      if (requestUrl !== url) return;
      result = data;
      frame = time = 0;
      lastFrame = -1;
      slider.value = 0;
      slider.max = data.times.length - 1;
      populate(poseTrack, ["action", "observation.state"].filter(key => data.tracks[key]).map(key => [key, data.tracks[key].label]));
      curves = makeCurves(data.tracks);
      populate(valueTrack, curves.map((curve, i) => [i, curve.label]));
      $("replayContent").hidden = false;
      $("replayWarnings").textContent = data.warnings.join(" ");
      $("replayWarnings").hidden = !data.warnings.length;
      mountCameras(data.cameras, url);
      update();
    } catch {
      if (requestUrl !== url) return;
      loadError = "无法读取本机回放结果，请重新加载该采集段。";
      $("replayStatus").textContent = loadError;
    }
  }

  function makeCurves(tracks) {
    const items = new Map();
    for (const [key, track] of Object.entries(tracks)) {
      const position = key === "action" || key === "observation.state";
      for (const [column, field] of track.names.entries()) {
        const name = field.replace(/\.(pos|position)$/, "");
        const comparable = position && !name.startsWith("分量 ");
        const id = comparable ? name : key + ":" + column;
        if (!items.has(id)) items.set(id, { label: position ? name : track.label + " · " + field, lines: [] });
        items.get(id).lines.push({
          key, column, values: track.values, color: trackColors[key] || "#c69cf9",
        });
      }
    }
    return Array.from(items.values());
  }

  function canvasFor(id) {
    const canvas = $(id);
    const { width, height } = canvas.getBoundingClientRect();
    if (width < 2 || height < 2) return null;
    const ratio = Math.min(2, devicePixelRatio || 1);
    const pixels = [Math.round(width * ratio), Math.round(height * ratio)];
    if (canvas.width !== pixels[0] || canvas.height !== pixels[1]) [canvas.width, canvas.height] = pixels;
    const ctx = canvas.getContext("2d");
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    return { ctx, width, height };
  }

  function drawPose(track) {
    const points = track?.points?.[frame];
    $("replayModelNote").textContent = points ? "固定机身 · 双臂运动学" : "此段没有完整的 X2 双臂关节名。可查看动作曲线。";
    const canvas = canvasFor("replayPose");
    if (!canvas || !points) return;
    const { ctx, width, height } = canvas;
    const yaw = Number($("replayView").value);
    const project = ([x, y, z]) => [
      x * Math.sin(yaw) + y * Math.cos(yaw),
      z + (x * Math.cos(yaw) - y * Math.sin(yaw)) * .28,
    ];
    if (extentTrack !== track || extentYaw !== yaw) {
      extentTrack = track;
      extentYaw = yaw;
      extent = [Infinity, -Infinity, Infinity, -Infinity];
      for (const sample of track.points)
        for (const point of sample) {
          const [x, y] = project(point);
          extent[0] = Math.min(extent[0], x); extent[1] = Math.max(extent[1], x);
          extent[2] = Math.min(extent[2], y); extent[3] = Math.max(extent[3], y);
        }
    }
    const [lo, hi, low, high] = extent;
    const scale = Math.max(1, Math.min((width - 38) / Math.max(.15, hi - lo), (height - 38) / Math.max(.15, high - low)));
    const screen = points.map(point => {
      const [x, y] = project(point);
      return [width / 2 + (x - (lo + hi) / 2) * scale, height / 2 - (y - (low + high) / 2) * scale];
    });
    function line(indices, color, weight) {
      ctx.strokeStyle = color;
      ctx.lineWidth = weight;
      ctx.lineCap = "round";
      ctx.lineJoin = "round";
      ctx.beginPath();
      ctx.moveTo(...screen[indices[0]]);
      for (const index of indices.slice(1)) ctx.lineTo(...screen[index]);
      ctx.stroke();
    }
    line([0, 7], "#8794aa", 8);
    for (const [first, tip, mark, color] of [[0, 14, 16, "#5596ff"], [7, 15, 17, "#3fb8a2"]]) {
      const joints = Array.from({ length: 7 }, (_, i) => first + i);
      line([...joints, tip, mark], color, 6);
      for (const index of joints) {
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(...screen[index], index === first + 3 ? 5 : 3, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }

  let extentTrack, extentYaw, extent;
  let plotCurve, plotLimits;
  function drawCurve(curve) {
    const canvas = canvasFor("replayCurve");
    if (!canvas || !curve) return;
    const { ctx, width, height } = canvas;
    if (plotCurve !== curve) {
      plotCurve = curve;
      let low = Infinity, high = -Infinity;
      for (const line of curve.lines)
        for (const row of line.values) {
          const value = row[line.column];
          if (!Number.isFinite(value)) continue;
          low = Math.min(low, value);
          high = Math.max(high, value);
        }
      plotLimits = [low, high];
    }
    const [low, high] = plotLimits;
    if (!Number.isFinite(low)) return;
    const range = Math.max(high - low, .00001);
    const x = index => 12 + (width - 24) * result.times[index] / result.duration;
    const y = value => high === low ? height / 2 : height - 10 - (height - 20) * (value - low) / range;
    for (const { column, color, values, key } of curve.lines) {
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.setLineDash(key === "observation.state" ? [5, 3] : []);
      ctx.beginPath();
      let connected = false;
      const step = Math.max(1, Math.ceil(values.length / Math.max(2, width)));
      for (let i = 0; i < values.length; i = Math.min(i + step, values.length - 1)) {
        const value = values[i][column];
        if (!Number.isFinite(value)) connected = false;
        else if (connected) ctx.lineTo(x(i), y(value));
        else { ctx.moveTo(x(i), y(value)); ctx.lineTo(x(i) + .5, y(value)); connected = true; }
        if (i === values.length - 1) break;
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.strokeStyle = "#db9165";
    ctx.lineWidth = 1;
    ctx.beginPath();
    const cursor = 12 + (width - 24) * time / result.duration;
    ctx.moveTo(cursor, 0); ctx.lineTo(cursor, height); ctx.stroke();
  }

  function showValues(curve) {
    const values = curve?.lines.map(line => {
      const value = line.values[frame]?.[line.column];
      return { value, color: line.color, label: result.tracks[line.key].label };
    }) || [];
    const labels = values.map(({ label, value, color }) => {
      const item = document.createElement("span");
      item.textContent = label + " " + (Number.isFinite(value) ? value.toFixed(4) : "—");
      item.style.color = color;
      return item;
    });
    if (values.length === 2 && values.every(item => Number.isFinite(item.value))) {
      const delta = document.createElement("span");
      delta.textContent = "指令 − 实测 " + (values[0].value - values[1].value).toFixed(4);
      labels.push(delta);
    }
    $("replayValue").replaceChildren(...labels);
  }

  function update() {
    if (!result) return;
    frame = indexAt(time, result.times);
    slider.value = frame;
    $("replayTime").textContent = time.toFixed(2) + " / " + result.duration.toFixed(2) + " 秒";
    $("replayFrameLabel").textContent = "第 " + (frame + 1) + " / " + result.times.length + " 帧";
    const curve = curves[Number(valueTrack.value)];
    if (frame !== lastFrame) {
      lastFrame = frame;
      drawPose(result.tracks[poseTrack.value]);
      showValues(curve);
    }
    drawCurve(curve);
  }

  $("replayPathForm").addEventListener("submit", event => {
    event.preventDefault();
    const path = $("replayPath").value.trim().replace(/^"|"$/g, "");
    if (path) window.chrome?.webview?.postMessage({ action: "openReplayPath", path });
  });
  slider.addEventListener("input", () => { pause(); seek(result.times[Number(slider.value)]); });
  for (const [id, direction] of [["replayPrev", -1], ["replayNext", 1]]) {
    $(id).addEventListener("click", () => {
      if (!result) return;
      pause();
      seek(result.times[Math.max(0, Math.min(result.times.length - 1, frame + direction))]);
    });
  }
  play.addEventListener("click", toggle);
  $("replaySpeed").addEventListener("change", () => {
    for (const { video } of media) video.playbackRate = Number($("replaySpeed").value);
  });
  cameraSelect.addEventListener("change", showCameraFocus);
  for (const select of [$("replayView"), poseTrack])
    select.addEventListener("change", () => { lastFrame = -1; update(); });
  valueTrack.addEventListener("change", () => { lastFrame = -1; update(); });
  const observer = new ResizeObserver(() => { lastFrame = -1; update(); });
  observer.observe($("replayPose"));
  observer.observe($("replayCurve"));

  function action(name, send) {
    if (name !== "loadReplayEpisode") return false;
    if (selector.value !== "") send(name, { episode: Number(selector.value) });
    return true;
  }

  window.workbenchReplay = { render, action, pause };
})();
