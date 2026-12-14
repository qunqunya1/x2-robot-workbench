(() => {
  // =========================================================================
  // 1. Curated Themes & Color Math (Google / Gemini Aesthetic + Auto-Contrast)
  // =========================================================================
  const PRESETS = [
    {
      id: "gemini",
      name: "Gemini 星海",
      mode: "深空蓝紫",
      bg: "#080c16",
      wave: ["#4285f4", "#8b5cf6", "#2dd4bf"],
      accent: "#4f8cff",
      accent2: "#2dd4bf",
      thumb: "linear-gradient(135deg, #080c16 0%, #172554 55%, #3b2d7a 100%)"
    },
    {
      id: "aurora",
      name: "X2 极光青",
      mode: "深岩薄荷",
      bg: "#07121a",
      wave: ["#0ea5e9", "#14b8a6", "#67e8f9"],
      accent: "#14b8a6",
      accent2: "#38bdf8",
      thumb: "linear-gradient(135deg, #07121a 0%, #0d3b46 55%, #115e59 100%)"
    },
    {
      id: "obsidian",
      name: "曜石极简",
      mode: "谷歌暗墨",
      bg: "#0d0f14",
      wave: ["#64748b", "#60a5fa", "#cbd5e1"],
      accent: "#60a5fa",
      accent2: "#94a3b8",
      thumb: "linear-gradient(135deg, #0d0f14 0%, #1e2430 60%, #334155 100%)"
    },
    {
      id: "porcelain",
      name: "谷歌瓷白",
      mode: "亮色清透",
      bg: "#f5f8fd",
      wave: ["#2563eb", "#6366f1", "#0d9488"],
      accent: "#2563eb",
      accent2: "#0d9488",
      thumb: "linear-gradient(135deg, #f8fbff 0%, #dbeafe 55%, #ccfbf1 100%)"
    },
    {
      id: "daymint",
      name: "晴空薄荷",
      mode: "亮色护眼",
      bg: "#f2f9f8",
      wave: ["#0d9488", "#0284c7", "#6366f1"],
      accent: "#0d9488",
      accent2: "#0284c7",
      thumb: "linear-gradient(135deg, #f2f9f8 0%, #ccf2ec 55%, #dbeafe 100%)"
    },
    {
      id: "nebula",
      name: "暮光紫境",
      mode: "深紫霓虹",
      bg: "#100a1d",
      wave: ["#a855f7", "#ec4899", "#38bdf8"],
      accent: "#a855f7",
      accent2: "#38bdf8",
      thumb: "linear-gradient(135deg, #100a1d 0%, #3b1963 55%, #1e3a8a 100%)"
    }
  ];

  const QUICK_BG_SWATCHES = [
    "#080c16", "#07121a", "#0d0f14", "#121024", "#131b26",
    "#f5f8fd", "#f2f9f8", "#faf8f5", "#eef2f9"
  ];

  function hexToRgb(hex) {
    const clean = hex.replace("#", "").trim();
    const n = parseInt(clean.length === 3 ? clean.split("").map(c => c + c).join("") : clean, 16);
    return { r: (n >> 16) & 255, g: (n >> 8) & 255, b: n & 255 };
  }
  function rgbToHex(r, g, b) {
    return "#" + [r, g, b].map(v => Math.max(0, Math.min(255, Math.round(v))).toString(16).padStart(2, "0")).join("");
  }
  function rgbToHsl(r, g, b) {
    r /= 255; g /= 255; b /= 255;
    const max = Math.max(r, g, b), min = Math.min(r, g, b);
    let h = 0, s = 0, l = (max + min) / 2;
    if (max !== min) {
      const d = max - min;
      s = l > 0.5 ? d / (2 - max - min) : d / (max + min);
      switch (max) {
        case r: h = (g - b) / d + (g < b ? 6 : 0); break;
        case g: h = (b - r) / d + 2; break;
        case b: h = (r - g) / d + 4; break;
      }
      h /= 6;
    }
    return { h: h * 360, s: s * 100, l: l * 100 };
  }
  function hslToHex(h, s, l) {
    h = ((h % 360) + 360) % 360;
    s /= 100; l /= 100;
    const a = s * Math.min(l, 1 - l);
    const f = n => {
      const k = (n + h / 30) % 12;
      const color = l - a * Math.max(Math.min(k - 3, 9 - k, 1), -1);
      return Math.round(255 * color);
    };
    return rgbToHex(f(0), f(8), f(4));
  }
  function relLuminance(hex) {
    const { r, g, b } = hexToRgb(hex);
    return (0.2126 * r + 0.7152 * g + 0.0722 * b) / 255;
  }
  function rgba(hex, a) {
    const { r, g, b } = hexToRgb(hex);
    return `rgba(${r}, ${g}, ${b}, ${a})`;
  }
  function mixHex(hexA, hexB, t) {
    const a = hexToRgb(hexA), b = hexToRgb(hexB);
    return rgbToHex(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t);
  }
  function deriveTriad(baseHex) {
    const { r, g, b } = hexToRgb(baseHex);
    const hsl = rgbToHsl(r, g, b);
    const sat = Math.max(58, Math.min(92, hsl.s || 78));
    const lig = Math.max(46, Math.min(64, hsl.l));
    return [
      hslToHex(hsl.h, sat, lig),
      hslToHex(hsl.h + 38, Math.min(92, sat + 4), Math.min(68, lig + 4)),
      hslToHex(hsl.h - 46, Math.min(90, sat), Math.min(66, lig + 2))
    ];
  }

  // =========================================================================
  // 2. State & Theme Application (Auto-adapts light/dark surfaces for ANY color)
  // =========================================================================
  const state = {
    presetId: "gemini",
    bgHex: "#080c16",
    waveColors: ["#4285f4", "#8b5cf6", "#2dd4bf"],
    accent: "#4f8cff",
    accent2: "#2dd4bf",
    motion: "flow",     // flow | calm | static | off
    intensity: 0.85,
    autoPause: true,
    isLight: false
  };
  const storageKey = "x2_workbench_theme_v1";
  const colorPattern = /^#[0-9a-f]{6}$/i;

  function loadSettings() {
    try {
      const saved = JSON.parse(localStorage.getItem(storageKey) || "null");
      if (!saved) return;
      for (const key of ["bgHex", "accent", "accent2"]) {
        if (colorPattern.test(saved[key])) state[key] = saved[key];
      }
      if (Array.isArray(saved.waveColors) && saved.waveColors.length === 3 && saved.waveColors.every(color => colorPattern.test(color))) {
        state.waveColors = saved.waveColors;
      }
      if (saved.presetId === "custom" || PRESETS.some(p => p.id === saved.presetId)) state.presetId = saved.presetId;
      if (["flow", "calm", "static", "off"].includes(saved.motion)) state.motion = saved.motion;
      if (Number.isFinite(saved.intensity)) state.intensity = Math.max(0.2, Math.min(1.3, saved.intensity));
      if (typeof saved.autoPause === "boolean") state.autoPause = saved.autoPause;
    } catch { /* Continue with the built-in defaults when storage is unavailable. */ }
  }

  function saveSettings() {
    try { localStorage.setItem(storageKey, JSON.stringify(state)); } catch { /* The current session still uses the selected appearance. */ }
  }

  function applyTheme() {
    const root = document.documentElement;
    const isLight = relLuminance(state.bgHex) > 0.52;
    state.isLight = isLight;
    document.body.classList.toggle("is-light", isLight);

    root.style.setProperty("--bg-canvas", state.bgHex);
    root.style.setProperty("--accent", state.accent);
    root.style.setProperty("--accent-2", state.accent2);
    root.style.setProperty("--accent-glow", rgba(state.accent, isLight ? 0.22 : 0.30));
    root.style.setProperty("--accent-soft", rgba(state.accent, isLight ? 0.10 : 0.15));
    root.style.setProperty("--accent-border", rgba(state.accent, isLight ? 0.32 : 0.40));
    const accentBrightness = (relLuminance(state.accent) + relLuminance(state.accent2)) / 2;
    root.style.setProperty("--accent-btn-text", accentBrightness > 0.59 ? "#071323" : "#ffffff");

    if (isLight) {
      const glassBase = mixHex("#ffffff", state.bgHex, 0.20);
      root.style.setProperty("--bg-titlebar", rgba(mixHex("#ffffff", state.bgHex, 0.35), 0.86));
      root.style.setProperty("--bg-sidebar", rgba(glassBase, 0.72));
      root.style.setProperty("--bg-topbar", rgba(glassBase, 0.68));
      root.style.setProperty("--bg-card", rgba("#ffffff", 0.74));
      root.style.setProperty("--bg-card-strong", rgba("#ffffff", 0.86));
      root.style.setProperty("--bg-popover", rgba("#ffffff", 0.94));
      root.style.setProperty("--bg-pill", "rgba(15, 23, 42, 0.045)");
      root.style.setProperty("--bg-hover", "rgba(15, 23, 42, 0.08)");
      root.style.setProperty("--border-subtle", "rgba(15, 23, 42, 0.09)");
      root.style.setProperty("--border-strong", "rgba(15, 23, 42, 0.16)");
      root.style.setProperty("--specular-top", "rgba(255, 255, 255, 0.92)");
      root.style.setProperty("--text-primary", "#0f172a");
      root.style.setProperty("--text-secondary", "#475569");
      root.style.setProperty("--text-muted", "#64748b");
      root.style.setProperty("--shadow-card", "0 14px 36px rgba(15, 35, 75, 0.075), 0 1px 0 rgba(255,255,255,0.92) inset");
      root.style.setProperty("--shadow-popover", "0 20px 56px rgba(15, 35, 75, 0.16), 0 1px 0 rgba(255,255,255,0.95) inset");
    } else {
      const lifted = mixHex(state.bgHex, "#ffffff", 0.06);
      const liftedStrong = mixHex(state.bgHex, "#ffffff", 0.10);
      root.style.setProperty("--bg-titlebar", rgba(state.bgHex, 0.88));
      root.style.setProperty("--bg-sidebar", rgba(lifted, 0.66));
      root.style.setProperty("--bg-topbar", rgba(lifted, 0.56));
      root.style.setProperty("--bg-card", rgba(lifted, 0.62));
      root.style.setProperty("--bg-card-strong", rgba(liftedStrong, 0.78));
      root.style.setProperty("--bg-popover", rgba(mixHex(state.bgHex, "#0f172a", 0.45), 0.92));
      root.style.setProperty("--bg-pill", "rgba(255, 255, 255, 0.055)");
      root.style.setProperty("--bg-hover", "rgba(255, 255, 255, 0.095)");
      root.style.setProperty("--border-subtle", "rgba(255, 255, 255, 0.09)");
      root.style.setProperty("--border-strong", "rgba(255, 255, 255, 0.17)");
      root.style.setProperty("--specular-top", "rgba(255, 255, 255, 0.14)");
      root.style.setProperty("--text-primary", "#f1f5fd");
      root.style.setProperty("--text-secondary", "#a7b8d4");
      root.style.setProperty("--text-muted", "#7386a6");
      root.style.setProperty("--shadow-card", "0 20px 50px rgba(0, 0, 0, 0.36), 0 1px 0 rgba(255,255,255,0.12) inset");
      root.style.setProperty("--shadow-popover", "0 24px 64px rgba(0, 0, 0, 0.55), 0 1px 0 rgba(255,255,255,0.14) inset");
    }

    // Sync controls
    document.getElementById("bgColorInput").value = state.bgHex;
    document.getElementById("bgHexText").textContent = state.bgHex.toUpperCase();
    document.getElementById("waveColorInput").value = state.waveColors[0];
    document.getElementById("waveHexText").textContent = state.waveColors[0].toUpperCase();
    document.querySelectorAll(".preset-card").forEach(el => {
      el.classList.toggle("active", el.dataset.id === state.presetId);
    });
    const presetObj = PRESETS.find(p => p.id === state.presetId);
    document.getElementById("activePresetName").textContent = presetObj ? presetObj.name : "自定义配色";

    // Notify WebView2 host (C#) if embedded, so Windows 11 titlebar syncs automatically
    if (window.chrome && window.chrome.webview) {
      window.chrome.webview.postMessage({
        action: "themeChanged",
        bgHex: state.bgHex,
        isDark: !isLight
      });
    }
    saveSettings();
    redraw();
  }

  function selectPreset(id) {
    const p = PRESETS.find(x => x.id === id);
    if (!p) return;
    state.presetId = p.id;
    state.bgHex = p.bg;
    state.waveColors = [...p.wave];
    state.accent = p.accent;
    state.accent2 = p.accent2;
    applyTheme();
  }

  // =========================================================================
  // 3. Gemini-Style 3D Perspective Dot-Wave + Ambient Aurora Canvas Engine
  // =========================================================================
  const canvas = document.getElementById("bg-canvas");
  const ctx = canvas.getContext("2d");

  let width = 0, height = 0, dpr = 1;
  let mouseX = 0, mouseY = 0, targetMouseX = 0, targetMouseY = 0;
  let currentT = 4.35;

  function resize() {
    dpr = Math.min(window.devicePixelRatio || 1, 2);
    width = window.innerWidth;
    height = window.innerHeight;
    canvas.width = Math.floor(width * dpr);
    canvas.height = Math.floor(height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    redraw();
  }
  window.addEventListener("resize", resize);
  window.addEventListener("load", resize);

  window.addEventListener("pointermove", (e) => {
    targetMouseX = (e.clientX / Math.max(1, width) - 0.5) * 2;
    targetMouseY = (e.clientY / Math.max(1, height) - 0.5) * 2;
  });

  function lerpColorRGB(c1, c2, t) {
    return [
      c1.r + (c2.r - c1.r) * t,
      c1.g + (c2.g - c1.g) * t,
      c1.b + (c2.b - c1.b) * t
    ];
  }

  function samplePalette(colorsRGB, u) {
    const t = Math.max(0, Math.min(1, u));
    if (t < 0.5) {
      return lerpColorRGB(colorsRGB[0], colorsRGB[1], t * 2);
    }
    return lerpColorRGB(colorsRGB[1], colorsRGB[2], (t - 0.5) * 2);
  }

  function renderFrame(timeSec) {
    const bg = state.bgHex;
    const isLight = state.isLight;
    const intensity = state.intensity;
    const pal = state.waveColors.map(hexToRgb);

    // 1) Solid base fill
    ctx.globalCompositeOperation = "source-over";
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, width, height);

    if (state.motion === "off") return;

    // 2) Soft drifting Gemini Aurora mesh glow behind the wave
    const glowAlpha = (isLight ? 0.17 : 0.26) * intensity;
    const blobs = [
      {
        x: width * (0.26 + Math.sin(timeSec * 0.22) * 0.05),
        y: height * (0.28 + Math.cos(timeSec * 0.18) * 0.04),
        r: Math.max(width, height) * 0.44,
        c: pal[0],
        a: glowAlpha
      },
      {
        x: width * (0.76 + Math.cos(timeSec * 0.19) * 0.06),
        y: height * (0.36 + Math.sin(timeSec * 0.24) * 0.05),
        r: Math.max(width, height) * 0.42,
        c: pal[1],
        a: glowAlpha * 0.92
      },
      {
        x: width * (0.55 + Math.sin(timeSec * 0.15 + 1.4) * 0.06),
        y: height * (0.76 + Math.cos(timeSec * 0.21) * 0.04),
        r: Math.max(width, height) * 0.46,
        c: pal[2],
        a: glowAlpha * 0.85
      }
    ];
    for (const b of blobs) {
      const grad = ctx.createRadialGradient(b.x, b.y, 0, b.x, b.y, b.r);
      grad.addColorStop(0, `rgba(${b.c.r}, ${b.c.g}, ${b.c.b}, ${b.a})`);
      grad.addColorStop(0.5, `rgba(${b.c.r}, ${b.c.g}, ${b.c.b}, ${b.a * 0.26})`);
      grad.addColorStop(1, `rgba(${b.c.r}, ${b.c.g}, ${b.c.b}, 0)`);
      ctx.fillStyle = grad;
      ctx.fillRect(0, 0, width, height);
    }

    // 3) Layer A: Wide 3D Perspective Dot-Wave Ocean sweeping across mid & lower canvas
    const COLS = 90;
    const ROWS = 30;
    const fov = Math.min(width, height) * 0.98;
    const camY = 0.28 + mouseY * 0.06;
    const camPitch = 0.14;
    const cosP = Math.cos(camPitch);
    const sinP = Math.sin(camPitch);
    const centerX = width * 0.56 + mouseX * 22;
    const centerY = height * 0.55;

    for (let row = ROWS - 1; row >= 0; row--) {
      const v = row / (ROWS - 1); // 0 = near, 1 = far
      const wz = 1.05 + Math.pow(v, 1.24) * 4.2;

      const nearFade = Math.min(1, v / 0.10);
      const farFade = Math.pow(1 - v, 0.92);
      const zFade = nearFade * farFade;
      if (zFade <= 0.01) continue;

      for (let col = 0; col < COLS; col++) {
        const u = col / (COLS - 1);
        const wx = (u - 0.5) * 9.8;
        const edgeFade = Math.sin(u * Math.PI);
        if (edgeFade < 0.03) continue;

        // Multi-harmonic organic wave topography with graceful diagonal swell
        const swell = Math.sin(wx * 0.72 + timeSec * 0.70) * Math.cos(wz * 0.85 - timeSec * 0.44) * 0.36;
        const ribbon = Math.sin(wx * 0.38 - wz * 0.62 + timeSec * 0.50) * 0.28;
        const ripple = Math.cos(wx * 1.32 + wz * 1.10 - timeSec * 0.88) * 0.085;
        const tilt = (0.42 - u) * 0.24 + Math.sin(u * Math.PI * 1.15) * 0.14;
        const wy = swell + ribbon + ripple + tilt;

        const dy = wy - camY;
        const ry = dy * cosP - wz * sinP;
        const rz = dy * sinP + wz * cosP + 1.25;
        if (rz <= 0.25) continue;

        const scale = fov / rz;
        const sx = centerX + wx * scale;
        const sy = centerY - ry * scale;

        if (sx < -24 || sx > width + 24 || sy < -24 || sy > height + 24) continue;

        const crest = Math.max(0, Math.min(1, (wy + 0.56) / 1.18));
        const colorPos = (u * 0.72 + crest * 0.34 + Math.sin(timeSec * 0.18 + v * 1.8) * 0.08) % 1;
        const [cr, cg, cb] = samplePalette(pal, Math.abs(colorPos));

        const baseRadius = (1.1 + crest * 1.8) * (scale / 305);
        const radius = Math.max(0.85, Math.min(4.4, baseRadius));

        const baseAlpha = (isLight ? 0.68 : 0.92) * intensity;
        const alpha = Math.min(0.96, zFade * Math.pow(edgeFade, 0.45) * (0.32 + 0.68 * crest) * baseAlpha);
        if (alpha < 0.025) continue;

        if (crest > 0.48 && radius > 1.2) {
          ctx.fillStyle = `rgba(${cr|0}, ${cg|0}, ${cb|0}, ${(alpha * (isLight ? 0.20 : 0.32)).toFixed(3)})`;
          ctx.beginPath();
          ctx.arc(sx, sy, radius * 2.9, 0, Math.PI * 2);
          ctx.fill();
        }

        const boost = !isLight && crest > 0.65 ? (crest - 0.65) * 175 : 0;
        const fr = Math.min(255, (cr + boost) | 0);
        const fg = Math.min(255, (cg + boost) | 0);
        const fb = Math.min(255, (cb + boost) | 0);

        ctx.fillStyle = `rgba(${fr}, ${fg}, ${fb}, ${alpha.toFixed(3)})`;
        ctx.beginPath();
        ctx.arc(sx, sy, radius, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // 4) Layer B: Signature Google/Gemini Upper Silk Dot-Ribbon flowing behind the Hero
    const R_COLS = 84;
    const R_ROWS = 15;
    for (let r = 0; r < R_ROWS; r++) {
      const rv = r / (R_ROWS - 1) - 0.5;
      const bandFade = Math.cos(rv * Math.PI);
      for (let c = 0; c < R_COLS; c++) {
        const u = c / (R_COLS - 1);
        const edgeFade = Math.pow(Math.sin(u * Math.PI), 0.6);

        const sx = width * (0.14 + u * 0.88) + mouseX * 12;
        const waveMain = Math.sin(u * 5.2 + timeSec * 0.65 + rv * 1.4) * (height * 0.088);
        const waveSec = Math.cos(u * 3.1 - timeSec * 0.48 - rv * 2.2) * (height * 0.056);
        const ribbonSpread = rv * height * (0.15 + 0.06 * Math.sin(u * 4.0 + timeSec * 0.5));
        const slope = (0.31 - u * 0.09) * height;
        const sy = slope + waveMain + waveSec + ribbonSpread + mouseY * 10;

        const crest = 0.5 + 0.5 * Math.sin(u * 5.2 + timeSec * 0.65 + rv * 1.4);
        const [cr, cg, cb] = samplePalette(pal, Math.min(1, Math.max(0, u * 0.85 + rv * 0.25 + 0.08)));
        const radius = (0.95 + crest * 1.45) * (0.68 + 0.52 * bandFade);
        const alpha = edgeFade * bandFade * (0.28 + 0.62 * crest) * (isLight ? 0.64 : 0.88) * intensity;
        if (alpha < 0.03) continue;

        if (crest > 0.58) {
          ctx.fillStyle = `rgba(${cr|0}, ${cg|0}, ${cb|0}, ${(alpha * (isLight ? 0.18 : 0.30)).toFixed(3)})`;
          ctx.beginPath();
          ctx.arc(sx, sy, radius * 2.7, 0, Math.PI * 2);
          ctx.fill();
        }
        const boost = !isLight && crest > 0.70 ? (crest - 0.70) * 150 : 0;
        ctx.fillStyle = `rgba(${Math.min(255,(cr+boost)|0)}, ${Math.min(255,(cg+boost)|0)}, ${Math.min(255,(cb+boost)|0)}, ${alpha.toFixed(3)})`;
        ctx.beginPath();
        ctx.arc(sx, sy, radius, 0, Math.PI * 2);
        ctx.fill();
      }
    }
  }

  // =========================================================================
  // 4. UI Wiring (Preset Cards, Pickers, Motion Modes, URL Shot Mode)
  // =========================================================================
  const presetGrid = document.getElementById("presetGrid");
  PRESETS.forEach(p => {
    const btn = document.createElement("button");
    btn.className = "preset-card";
    btn.type = "button";
    btn.dataset.id = p.id;
    btn.innerHTML = `
      <div class="preset-thumb" style="background:${p.thumb}"></div>
      <span class="preset-name">${p.name}</span>
      <span class="preset-mode">${p.mode}</span>
    `;
    btn.addEventListener("click", () => selectPreset(p.id));
    presetGrid.appendChild(btn);
  });

  const quickWrap = document.getElementById("quickSwatches");
  QUICK_BG_SWATCHES.forEach(hex => {
    const dot = document.createElement("button");
    dot.className = "q-swatch";
    dot.type = "button";
    dot.style.background = hex;
    dot.title = hex;
    dot.addEventListener("click", () => {
      state.presetId = "custom";
      state.bgHex = hex;
      applyTheme();
    });
    quickWrap.appendChild(dot);
  });

  document.getElementById("bgColorInput").addEventListener("input", (e) => {
    state.presetId = "custom";
    state.bgHex = e.target.value;
    applyTheme();
  });
  document.getElementById("waveColorInput").addEventListener("input", (e) => {
    state.presetId = "custom";
    const triad = deriveTriad(e.target.value);
    state.waveColors = triad;
    state.accent = triad[0];
    state.accent2 = triad[2];
    applyTheme();
  });

  const popover = document.getElementById("themePopover");
  const themeButton = document.getElementById("themeBtn");
  function setPopover(open) {
    popover.classList.toggle("open", open);
    document.body.classList.toggle("appearance-open", open);
    themeButton.setAttribute("aria-expanded", String(open));
    if (open) document.getElementById("popClose").focus();
    else if (popover.contains(document.activeElement) || document.activeElement === document.body) themeButton.focus();
    window.dispatchEvent(new Event("appearance-layout"));
  }
  themeButton.addEventListener("click", () => setPopover(!popover.classList.contains("open")));
  document.getElementById("popClose").addEventListener("click", () => setPopover(false));
  document.addEventListener("keydown", e => { if (e.key === "Escape" && popover.classList.contains("open")) setPopover(false); });
  document.addEventListener("click", e => {
    if (popover.classList.contains("open") && !popover.contains(e.target) && !themeButton.contains(e.target)) setPopover(false);
  });

  document.querySelectorAll("#motionGroup .seg-btn").forEach(btn => {
    btn.addEventListener("click", () => {
      state.motion = btn.dataset.motion;
      syncMotionControls();
      saveSettings();
      redraw();
      schedule();
    });
  });

  document.getElementById("intensityRange").addEventListener("input", (e) => {
    const val = parseInt(e.target.value, 10);
    state.intensity = val / 100;
    syncMotionControls();
    saveSettings();
    redraw();
  });

  const autoPauseEl = document.getElementById("autoPauseToggle");
  autoPauseEl.addEventListener("click", () => {
    state.autoPause = !state.autoPause;
    syncMotionControls();
    saveSettings();
    schedule();
  });

  let frame = 0;
  let lastDraw = 0;
  let hostVisible = true;
  let liveActivity = false;
  const reduceMotion = matchMedia("(prefers-reduced-motion: reduce)");

  function syncMotionControls() {
    document.querySelectorAll("#motionGroup .seg-btn").forEach(button => {
      const selected = button.dataset.motion === state.motion;
      button.classList.toggle("active", selected);
      button.setAttribute("aria-pressed", String(selected));
    });
    autoPauseEl.classList.toggle("off", !state.autoPause);
    autoPauseEl.setAttribute("aria-checked", String(state.autoPause));
    const intensity = Math.round(state.intensity * 100);
    document.getElementById("intensityRange").value = intensity;
    document.getElementById("intensityVal").textContent = intensity + "%";
  }

  function animate() {
    return hostVisible && !document.hidden && !reduceMotion.matches &&
      (!state.autoPause || !liveActivity) && (state.motion === "flow" || state.motion === "calm");
  }

  function redraw() {
    if (width && height && hostVisible && !document.hidden) renderFrame(currentT);
  }

  function schedule() {
    document.body.classList.toggle("wave-animating", animate());
    if (animate()) {
      if (!frame) { lastDraw = performance.now(); frame = requestAnimationFrame(tick); }
    } else if (frame) {
      cancelAnimationFrame(frame);
      frame = 0;
    }
  }

  function tick(now) {
    frame = 0;
    if (!animate()) return;
    if (now - lastDraw >= 31) {
      const dt = Math.min(0.08, (now - lastDraw) / 1000);
      lastDraw = now;
      mouseX += (targetMouseX - mouseX) * 0.06;
      mouseY += (targetMouseY - mouseY) * 0.06;
      currentT += dt * (state.motion === "flow" ? 0.85 : 0.28);
      renderFrame(currentT);
    }
    frame = requestAnimationFrame(tick);
  }

  window.workbenchAppearance = {
    setContext({ visible, busy }) {
      const becameVisible = visible && !hostVisible;
      hostVisible = visible;
      liveActivity = busy;
      if (becameVisible) redraw();
      schedule();
    }
  };
  document.addEventListener("visibilitychange", () => { if (!document.hidden) redraw(); schedule(); });
  reduceMotion.addEventListener("change", schedule);
  loadSettings();
  syncMotionControls();
  applyTheme();
  resize();
  schedule();
})();

