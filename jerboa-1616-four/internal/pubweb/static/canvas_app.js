// canvas_app.js - 1500x800 Spartan Brush-First Canvas UI for pubweb (Chrome Web Serial).
(function () {
  "use strict";

  const CANVAS_W = 1500;
  const CANVAS_H = 800;

  const canvas = document.getElementById("jerboa-canvas");
  const ctx = canvas.getContext("2d");

  const serialMgr = window.JerboaWebSerial.createManager({
    hexBaseUrl: "hex/",
    onDisconnect: function (remainingBoards) {
      state.boards = remainingBoards;
      state.lastActivity = "USB board disconnected.";
      state.lastActivityUntil = performance.now() + 4000;
      requestRender();
    }
  });

  const state = {
    catalog: [],
    catalogById: {},
    boards: [],
    addingUsb: false,
    scanning: false,
    visitingLeds: false,
    visitingPort: "",
    errorMsg: "",
    selectedBrush: null,
    hovered: null,
    queue: [],
    nextJobId: 1,
    drainingPorts: {},
    recentStatus: {},
    lastActivity: "",
    lastActivityUntil: 0
  };

  let hitRegions = [];
  let animFrameId = null;

  function setupHiDPI() {
    const dpr = Math.max(1, window.devicePixelRatio || 1);
    const targetW = Math.round(CANVAS_W * dpr);
    const targetH = Math.round(CANVAS_H * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  function roundRectPath(x, y, w, h, r) {
    const rr = Math.min(r, w / 2, h / 2);
    ctx.beginPath();
    ctx.moveTo(x + rr, y);
    ctx.arcTo(x + w, y, x + w, y + h, rr);
    ctx.arcTo(x + w, y + h, x, y + h, rr);
    ctx.arcTo(x, y + h, x, y, rr);
    ctx.arcTo(x, y, x + w, y, rr);
    ctx.closePath();
  }

  function fillStrokeRoundRect(x, y, w, h, r, fill, stroke, lineWidth) {
    roundRectPath(x, y, w, h, r);
    if (fill) {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke) {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = lineWidth || 1;
      ctx.stroke();
    }
  }

  function truncateText(text, maxWidth) {
    const str = String(text === undefined || text === null ? "" : text);
    if (!str || maxWidth <= 8) return "";
    if (ctx.measureText(str).width <= maxWidth) return str;
    const ell = "…";
    let lo = 0;
    let hi = str.length;
    while (lo < hi) {
      const mid = Math.ceil((lo + hi) / 2);
      if (ctx.measureText(str.slice(0, mid) + ell).width <= maxWidth) {
        lo = mid;
      } else {
        hi = mid - 1;
      }
    }
    return str.slice(0, lo) + ell;
  }

  function drawOctalRYGDots(rightX, centerY, octalMode, radius, spacing) {
    const rad = radius || 3.8;
    const sp = spacing || 11;
    const rOn = (octalMode & 4) !== 0;
    const yOn = (octalMode & 2) !== 0;
    const gOn = (octalMode & 1) !== 0;
    const dots = [
      { on: rOn, fill: "#ff5c57", stroke: "#ff8580", offFill: "#251a1d", offStroke: "#3c292e" },
      { on: yOn, fill: "#f4bf4f", stroke: "#ffd97d", offFill: "#262319", offStroke: "#3e3826" },
      { on: gOn, fill: "#3fb950", stroke: "#7ee787", offFill: "#19261e", offStroke: "#283e30" }
    ];
    const startX = rightX - sp * 2;
    for (let idx = 0; idx < dots.length; idx++) {
      const d = dots[idx];
      const cx = startX + idx * sp;
      ctx.beginPath();
      ctx.arc(cx, centerY, rad, 0, Math.PI * 2);
      ctx.fillStyle = d.on ? d.fill : d.offFill;
      ctx.fill();
      ctx.strokeStyle = d.on ? d.stroke : d.offStroke;
      ctx.lineWidth = d.on ? 1.1 : 0.9;
      ctx.stroke();
    }
  }

  function findModeSpec(entry, octal) {
    if (!entry || !Array.isArray(entry.modes)) return null;
    return entry.modes.find(function (m) { return m.octal === octal; }) || null;
  }

  function brushSupportsTarget(brush, targetName) {
    if (!brush || !brush.entry) return false;
    if (brush.entry.role === "any") return true;
    return targetName === "D"
      ? brush.entry.role === "display"
      : brush.entry.role === "voice";
  }

  function slotMatchesBrush(slot, brush) {
    if (!slot || !brush || !brush.entry || slot.flashBlank || slot.error) return false;
    if (slot.detectedFirmwareId !== brush.entry.id) return false;
    if (brush.entry.generation === 3 && brush.mode > 0) {
      const curMode = slot.detectedMode || brush.entry.defaultMode || 1;
      return curMode === brush.mode;
    }
    return true;
  }

  function resolveSlotPresentation(slot) {
    if (!slot) return { topTag: "", mainLabel: "—", subLabel: "", octal: 0, entry: null, modeSpec: null };
    if (slot.error) return { topTag: "", mainLabel: "UPDI Error", subLabel: "", octal: 0, entry: null, modeSpec: null };
    if (slot.flashBlank) return { topTag: "", mainLabel: "Blank", subLabel: "", octal: 0, entry: null, modeSpec: null };

    const entry = slot.detectedFirmwareId ? state.catalogById[slot.detectedFirmwareId] : null;
    if (entry && entry.generation === 3) {
      const oct = slot.detectedMode || entry.defaultMode || 1;
      const ms = findModeSpec(entry, oct);
      return {
        topTag: entry.shortTitle || entry.id,
        mainLabel: (ms && ms.label) || slot.detectedModeLabel || ("MODE " + oct),
        subLabel: (ms && ms.ledSpec) ? ("[" + ms.ledSpec + "]") : "",
        octal: oct,
        entry: entry,
        modeSpec: ms
      };
    }

    if (entry) {
      const isIdle = entry.id === "single/idle.hex";
      return {
        topTag: isIdle ? "" : (entry.generation === 2 ? "GEN 2" : (entry.role === "display" ? "" : "GEN 1")),
        mainLabel: entry.shortTitle || entry.id,
        subLabel: isIdle ? "" : entry.id,
        octal: (!isIdle && slot.target !== "D" && entry.singleMode) ? 1 : 0,
        entry: entry,
        modeSpec: null
      };
    }

    return {
      topTag: "",
      mainLabel: slot.detectedShortTitle || slot.detectedFirmwareId || "Custom",
      subLabel: slot.detectedFirmwareId || "",
      octal: 0,
      entry: null,
      modeSpec: null
    };
  }

  function paletteGroups() {
    const groups = [];
    for (let i = 0; i < state.catalog.length; i++) {
      const e = state.catalog[i];
      if (e.generation === 3 && (e.role === "voice" || e.role === "any") && Array.isArray(e.modes) && e.modes.length) {
        groups.push({
          title: e.shortTitle || e.id,
          headerColor: "#79c0ff",
          accent: "#4cc9f0",
          showRYG: true,
          monoLabel: true,
          tiles: e.modes.map(function (m) {
            return {
              entry: e,
              mode: m.octal,
              modeSpec: m,
              label: m.label,
              octalLeds: m.octal
            };
          })
        });
      }
    }

    const idle = state.catalog.find(function (e) { return e.id === "single/idle.hex"; });
    if (idle) {
      groups.push({
        title: "STANDBY (X Y Z T D)",
        headerColor: "#778291",
        accent: "#4cc9f0",
        showRYG: true,
        monoLabel: true,
        tiles: [{
          entry: idle,
          mode: 0,
          modeSpec: null,
          label: idle.shortTitle || "IDLE",
          octalLeds: 0
        }]
      });
    }

    const dispEntries = state.catalog.filter(function (e) { return e.role === "display"; });
    if (dispEntries.length) {
      groups.push({
        title: "DISPLAY (D)",
        headerColor: "#c77dff",
        accent: "#c77dff",
        showRYG: false,
        monoLabel: false,
        tiles: dispEntries.map(function (e) {
          return {
            entry: e,
            mode: 0,
            modeSpec: null,
            label: e.shortTitle || e.id,
            octalLeds: 0
          };
        })
      });
    }
    return groups;
  }

  function jobsForSlot(port, target) {
    const out = [];
    let qPos = 0;
    for (let i = 0; i < state.queue.length; i++) {
      const j = state.queue[i];
      if (j.status === "queued") qPos++;
      if (j.port === port && j.target === target) {
        out.push({ job: j, queueRank: j.status === "queued" ? qPos : 0 });
      }
    }
    return out;
  }

  function needsAnimation() {
    if (state.addingUsb || state.scanning || state.visitingLeds) return true;
    if (state.queue.length > 0) return true;
    const now = performance.now();
    if (state.lastActivityUntil > now) return true;
    const keys = Object.keys(state.recentStatus);
    for (let i = 0; i < keys.length; i++) {
      const k = keys[i];
      if (state.recentStatus[k].until > now) return true;
      delete state.recentStatus[k];
    }
    return false;
  }

  function requestRender() {
    if (animFrameId !== null) return;
    animFrameId = requestAnimationFrame(function (ts) {
      animFrameId = null;
      drawCanvas(ts);
      if (needsAnimation()) {
        requestRender();
      }
    });
  }

  function formatJobLabel(entry, modeSpec) {
    if (!entry) return "";
    if (modeSpec) {
      return (entry.shortTitle || entry.id) + " · " + modeSpec.label;
    }
    return entry.shortTitle || entry.id;
  }

  function sameBrush(a, b) {
    if (!a || !b) return false;
    return a.entry.id === b.entry.id && (a.mode || 0) === (b.mode || 0);
  }

  function enqueueFlash(board, target, entry, mode, modeSpec) {
    if (!board || !entry) return;
    const label = formatJobLabel(entry, modeSpec);
    const existingQueued = state.queue.find(function (j) {
      return j.port === board.port && j.target === target && j.status === "queued";
    });
    if (existingQueued) {
      existingQueued.firmwareId = entry.id;
      existingQueued.mode = mode || 0;
      existingQueued.shortTitle = label;
    } else {
      state.queue.push({
        id: state.nextJobId++,
        port: board.port,
        target: target,
        firmwareId: entry.id,
        mode: mode || 0,
        shortTitle: label,
        status: "queued"
      });
    }

    state.lastActivity = "Queued " + target + " <- " + label;
    state.lastActivityUntil = performance.now() + 2000;
    delete state.recentStatus[board.port + "::" + target];
    requestRender();
    drainPortQueue(board.port);
  }

  async function drainPortQueue(port) {
    if (state.drainingPorts[port]) return;
    state.drainingPorts[port] = true;

    try {
      for (;;) {
        const job = state.queue.find(function (j) {
          return j.port === port && j.status === "queued";
        });
        if (!job) break;

        job.status = "flashing";
        state.lastActivity = "Applying " + job.target + " <- " + job.shortTitle + "...";
        state.lastActivityUntil = performance.now() + 15000;
        requestRender();

        try {
          const assignment = { target: job.target, firmwareId: job.firmwareId };
          if (job.mode > 0) {
            assignment.mode = job.mode;
          }
          const data = await serialMgr.programTargets(job.port, [assignment]);
          const r = Array.isArray(data.results) ? data.results[0] : null;
          state.boards = serialMgr.getBoards();

          if (r) {
            state.recentStatus[job.port + "::" + job.target] = {
              kind: "ok",
              text: r.modeOnly ? ("Mode [" + r.ledSpec + "]") : "Verified",
              until: performance.now() + 1800
            };
            if (r.modeOnly) {
              state.lastActivity =
                "Switched " + job.target + " -> " + job.shortTitle +
                " [" + r.ledSpec + "] via UPDI (" + r.durationMs + " ms)";
            } else {
              state.lastActivity =
                "Verified " + job.target + " <- " + job.shortTitle +
                " (" + r.bytes + " B in " + r.durationMs + " ms)";
            }
            state.lastActivityUntil = performance.now() + 1800;
          }
        } catch (err) {
          state.recentStatus[job.port + "::" + job.target] = {
            kind: "err",
            text: "Error",
            until: performance.now() + 6000
          };
          state.lastActivity = "Error on " + job.target + ": " + (err.message || String(err));
          state.lastActivityUntil = performance.now() + 6000;
        } finally {
          const idx = state.queue.findIndex(function (j) { return j.id === job.id; });
          if (idx >= 0) state.queue.splice(idx, 1);
          requestRender();
        }
      }
    } finally {
      state.drainingPorts[port] = false;
      requestRender();
    }
  }

  async function addUsbBoard(allowAnyVendor) {
    if (state.addingUsb || state.scanning || state.visitingLeds || state.queue.length > 0) {
      return;
    }
    state.addingUsb = true;
    state.errorMsg = "";
    state.lastActivity = "Select a jerboa-1616-four CH340 USB port in Chrome's dialog...";
    state.lastActivityUntil = performance.now() + 30000;
    requestRender();

    try {
      const res = await serialMgr.addBoard({ filterCH340: !allowAnyVendor });
      state.boards = res.boards || [];
      state.lastActivity = "Connected board " + (res.addedBoard ? res.addedBoard.boardId : "") +
        ". Choose a module on the left, then click board regions.";
      state.lastActivityUntil = performance.now() + 3500;
    } catch (err) {
      if (err && (err.name === "NotFoundError" || /No port selected/i.test(err.message || ""))) {
        state.lastActivity = state.boards.length
          ? "Port selection cancelled."
          : "Click '+ Add USB' to connect a jerboa-1616-four USB board.";
        state.lastActivityUntil = performance.now() + 2500;
      } else {
        state.errorMsg = err.message || String(err);
        state.lastActivity = "USB connect error: " + state.errorMsg;
        state.lastActivityUntil = performance.now() + 8000;
      }
    } finally {
      state.addingUsb = false;
      requestRender();
    }
  }

  async function scanBoards(promptIfEmpty) {
    if (state.scanning || state.addingUsb) return;
    if (!serialMgr.isSupported()) {
      state.errorMsg = serialMgr.isSecure()
        ? "Web Serial API is not supported in this browser. Open in desktop Chrome or Chromium."
        : "Chrome requires HTTPS (or http://localhost) to enable Web Serial USB access.";
      state.lastActivity = state.errorMsg;
      requestRender();
      return;
    }

    state.scanning = true;
    state.errorMsg = "";
    state.lastActivity = "Scanning authorized USB boards...";
    state.lastActivityUntil = performance.now() + 30000;
    requestRender();

    let needPrompt = false;
    try {
      const data = await serialMgr.scanBoards();
      state.boards = data.boards || [];
      if (state.boards.length === 0 && promptIfEmpty) {
        needPrompt = true;
      } else {
        state.lastActivity = state.boards.length > 0
          ? "Choose a firmware module on the left, then click one or more board regions."
          : "Click '+ Add USB' to authorize a jerboa-1616-four CH340 USB port in Chrome.";
        state.lastActivityUntil = 0;
      }
    } catch (err) {
      state.errorMsg = err.message || String(err);
      state.lastActivity = "Scan error: " + state.errorMsg;
      state.lastActivityUntil = performance.now() + 8000;
    } finally {
      state.scanning = false;
      requestRender();
    }

    if (needPrompt) {
      await addUsbBoard(false);
    }
  }

  async function visitAllBoardLeds() {
    if (state.visitingLeds || state.scanning || state.addingUsb || state.queue.length > 0 || !state.boards.length) {
      return;
    }
    state.visitingLeds = true;
    state.lastActivity = "Visiting LEDs...";
    state.lastActivityUntil = performance.now() + 30000;
    requestRender();

    try {
      const snapshot = state.boards.slice();
      for (let i = 0; i < snapshot.length; i++) {
        const b = snapshot[i];
        state.visitingPort = b.port;
        requestRender();
        await serialMgr.identifyLEDs(b.port, "ALL");
      }
      state.lastActivity = "Finished visiting LEDs.";
      state.lastActivityUntil = performance.now() + 2000;
    } catch (err) {
      state.lastActivity = "Visit LEDs error: " + (err.message || String(err));
      state.lastActivityUntil = performance.now() + 5000;
    } finally {
      state.visitingPort = "";
      state.visitingLeds = false;
      requestRender();
    }
  }

  // ---------------------------------------------------------------------------
  // 1500 x 800 Canvas Renderer
  // ---------------------------------------------------------------------------

  function drawTopButton(rect, label, busy, activeGold, hovered) {
    fillStrokeRoundRect(
      rect.x,
      rect.y,
      rect.w,
      rect.h,
      6,
      busy ? "#161d29" : (hovered ? "#263349" : "#1c2637"),
      activeGold ? "#ffd166" : (hovered && !busy ? "#4cc9f0" : "#34455f"),
      1.2
    );
    ctx.fillStyle = activeGold ? "#ffd166" : (busy ? "#6e7681" : "#e6edf3");
    ctx.font = "600 12px -apple-system, BlinkMacSystemFont, sans-serif";
    const lw = ctx.measureText(label).width;
    ctx.fillText(label, rect.x + (rect.w - lw) / 2, rect.y + 18.5);
  }

  function drawLeftSidebar(x, y, w, h) {
    fillStrokeRoundRect(x, y, w, h, 9, "#131a24", "#273347", 1.5);

    const padX = 12;
    const innerX = x + padX;
    const innerW = w - padX * 2; // 346 px

    const topBusy = state.addingUsb || state.scanning || state.visitingLeds || state.queue.length > 0;
    const btnGap = 8;
    const btnW = Math.floor((innerW - btnGap * 2) / 3); // 110 px

    // 1. [+ Add USB]
    const addDisabled = topBusy || !serialMgr.isSupported();
    const addHover = state.hovered && state.hovered.kind === "add_usb";
    const addRect = { x: innerX, y: y + 10, w: btnW, h: 28 };
    drawTopButton(addRect, state.addingUsb ? "Adding..." : "+ Add USB", addDisabled, state.addingUsb, addHover);
    if (!addDisabled) {
      hitRegions.push({ kind: "add_usb", rect: addRect });
    }

    // 2. [Scan USB]
    const scanDisabled = topBusy || !serialMgr.isSupported();
    const scanHover = state.hovered && state.hovered.kind === "scan";
    const scanRect = { x: innerX + btnW + btnGap, y: y + 10, w: btnW, h: 28 };
    drawTopButton(scanRect, state.scanning ? "Scanning..." : "Scan USB", scanDisabled, false, scanHover);
    if (!scanDisabled) {
      hitRegions.push({ kind: "scan", rect: scanRect });
    }

    // 3. [Visit LEDs]
    const visitDisabled = topBusy || state.boards.length === 0;
    const visitHover = state.hovered && state.hovered.kind === "visit_leds";
    const visitRect = { x: innerX + (btnW + btnGap) * 2, y: y + 10, w: innerW - (btnW + btnGap) * 2, h: 28 };
    drawTopButton(visitRect, state.visitingLeds ? "Visiting..." : "Visit LEDs", visitDisabled, state.visitingLeds, visitHover);
    if (!visitDisabled) {
      hitRegions.push({ kind: "visit_leds", rect: visitRect });
    }

    ctx.strokeStyle = "#233044";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(innerX, y + 43);
    ctx.lineTo(innerX + innerW, y + 43);
    ctx.stroke();

    const groups = paletteGroups();
    if (!groups.length) return;

    const listTop = y + 48;
    const listBottom = y + h - 5;
    const availH = listBottom - listTop;

    const totalRows = groups.reduce(function (acc, g) {
      return acc + Math.ceil(g.tiles.length / 2);
    }, 0);
    const denseSideHeaders = totalRows >= 37;
    const sideHeaders = totalRows >= 32;
    const megaDense = totalRows >= 29;
    const extremeDense = totalRows >= 25;
    const hyperDense = totalRows >= 21;
    const ultraDense = totalRows >= 18;
    const dense = totalRows >= 14;
    const hdrH = sideHeaders ? 0 : (megaDense ? 10 : (extremeDense ? 11 : (hyperDense ? 12 : (ultraDense ? 13 : (dense ? 15 : 17)))));
    const groupGap = denseSideHeaders ? 3.5 : (sideHeaders ? 5 : (megaDense ? 2.5 : (extremeDense ? 3 : (hyperDense ? 3.5 : (ultraDense ? 4.5 : (dense ? 5.5 : 8))))));
    const rowGap = denseSideHeaders ? 1.5 : (sideHeaders ? 2 : (megaDense ? 1.6 : (extremeDense ? 2 : (hyperDense ? 2.5 : (ultraDense ? 3 : (dense ? 3.5 : 4.5))))));
    const fixedOverhead =
      groups.length * hdrH +
      Math.max(0, groups.length - 1) * groupGap +
      Math.max(0, totalRows - groups.length) * rowGap;
    const tileH = Math.max(denseSideHeaders ? 14 : 15, Math.min(34, Math.floor((availH - fixedOverhead) / Math.max(1, totalRows))));
    const sideGutterW = sideHeaders ? 68 : 0;
    const tilesX = innerX + sideGutterW;
    const tilesW = innerW - sideGutterW;
    const colGap = sideHeaders ? 6 : 8;
    const colW = Math.floor((tilesW - colGap) / 2);

    let cy = listTop;
    for (let gi = 0; gi < groups.length; gi++) {
      const g = groups[gi];
      if (sideHeaders) {
        if (gi > 0) {
          ctx.strokeStyle = "#1d2736";
          ctx.lineWidth = 1;
          ctx.beginPath();
          ctx.moveTo(innerX, Math.round(cy - groupGap / 2) + 0.5);
          ctx.lineTo(innerX + innerW, Math.round(cy - groupGap / 2) + 0.5);
          ctx.stroke();
        }
        const sideTitle = g.title.split(" ")[0];
        ctx.fillStyle = g.headerColor;
        ctx.font = "800 10.5px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
        ctx.fillText(truncateText(sideTitle, sideGutterW - 5), innerX, cy + Math.round(tileH / 2) + 3.5);
      } else {
        ctx.fillStyle = g.headerColor;
        ctx.font = megaDense
          ? "800 9.5px ui-monospace, monospace"
          : (extremeDense ? "800 10px ui-monospace, monospace" : "800 11px ui-monospace, monospace");
        ctx.fillText(truncateText(g.title, innerW), innerX, cy + (megaDense ? 8.5 : (extremeDense ? 9.5 : 11)));
        cy += hdrH;
      }

      for (let i = 0; i < g.tiles.length; i++) {
        const t = g.tiles[i];
        const col = i % 2;
        const rect = {
          x: tilesX + col * (colW + colGap),
          y: cy,
          w: colW,
          h: tileH
        };

        const isSelected = sameBrush(state.selectedBrush, t);
        const isHovered =
          state.hovered &&
          state.hovered.kind === "brush" &&
          sameBrush(state.hovered.brush, t);

        let fill = isHovered ? "#1f2b3e" : "#17202e";
        let stroke = isHovered ? g.accent : "#29374d";
        let lw = 1.2;

        if (isSelected) {
          fill = g.accent === "#c77dff"
            ? "rgba(199, 125, 255, 0.20)"
            : "rgba(76, 201, 240, 0.19)";
          stroke = g.accent;
          lw = 2.6;
        }

        fillStrokeRoundRect(rect.x, rect.y, rect.w, rect.h, rect.h <= 17 ? 4.5 : (rect.h <= 19 ? 5 : 6), fill, stroke, lw);

        const ultraCompactTile = rect.h <= 17;
        const veryCompactTile = rect.h <= 19;
        const compactTile = rect.h <= 23;
        const maxLabelW = g.showRYG ? rect.w - (sideHeaders ? 39 : 46) : rect.w - (sideHeaders ? 16 : 20);
        ctx.font = g.monoLabel
          ? (ultraCompactTile ? "700 11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace" : (veryCompactTile ? "700 11.5px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace" : (compactTile ? "700 12px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace" : "700 13px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace")))
          : (ultraCompactTile ? "600 10.5px -apple-system, BlinkMacSystemFont, sans-serif" : (veryCompactTile ? "600 11px -apple-system, BlinkMacSystemFont, sans-serif" : (compactTile ? "600 11.5px -apple-system, BlinkMacSystemFont, sans-serif" : "600 12.5px -apple-system, BlinkMacSystemFont, sans-serif")));
        ctx.fillStyle = isSelected ? "#ffffff" : "#e6edf3";
        ctx.fillText(
          truncateText(t.label, maxLabelW),
          rect.x + (sideHeaders ? 7.5 : 9),
          rect.y + Math.round(rect.h / 2) + (ultraCompactTile ? 3.6 : (veryCompactTile ? 3.8 : (compactTile ? 4 : 4.5)))
        );

        if (g.showRYG) {
          drawOctalRYGDots(rect.x + rect.w - (sideHeaders ? 7.5 : 9), rect.y + rect.h / 2, t.octalLeds, ultraCompactTile ? 2.4 : (veryCompactTile ? 2.6 : (compactTile ? 2.9 : 3.2)), ultraCompactTile ? 8.0 : (veryCompactTile ? 9.0 : 9.5));
        }

        hitRegions.push({
          kind: "brush",
          rect: rect,
          brush: t
        });

        if (col === 1 || i === g.tiles.length - 1) {
          cy += tileH + rowGap;
        }
      }
      cy += groupGap - rowGap;
    }
  }

  function drawBoardsArea(areaX, areaY, areaW, areaH, pulse, now) {
    if (!state.boards.length) {
      fillStrokeRoundRect(areaX, areaY, areaW, areaH, 9, "#111720", "#253145", 1.5);

      if (!serialMgr.isSupported()) {
        ctx.fillStyle = "#ff7b72";
        ctx.font = "600 16px -apple-system, BlinkMacSystemFont, sans-serif";
        const headline = serialMgr.isSecure()
          ? "Chrome Web Serial API is not available in this browser."
          : "HTTPS (or http://localhost) is required for Chrome Web Serial USB access.";
        ctx.fillText(truncateText(headline, areaW - 56), areaX + 28, areaY + 46);

        ctx.fillStyle = "#8b949e";
        ctx.font = "400 14px -apple-system, BlinkMacSystemFont, sans-serif";
        const sub = serialMgr.isSecure()
          ? "Open this page in desktop Google Chrome, Chromium, or Microsoft Edge to connect USB boards."
          : "Serve this page over https:// (or ssh -L 8080:localhost:8080) so Chrome exposes navigator.serial.";
        ctx.fillText(truncateText(sub, areaW - 56), areaX + 28, areaY + 74);
        return;
      }

      ctx.fillStyle = state.errorMsg ? "#ff7b72" : "#c9d1d9";
      ctx.font = "600 16px -apple-system, BlinkMacSystemFont, sans-serif";
      const msg = state.addingUsb
        ? "Waiting for Chrome USB serial port selection..."
        : (state.scanning
          ? "Scanning authorized USB boards..."
          : (state.errorMsg || "No USB boards connected yet."));
      ctx.fillText(truncateText(msg, areaW - 56), areaX + 28, areaY + 46);

      ctx.fillStyle = "#8b949e";
      ctx.font = "400 14px -apple-system, BlinkMacSystemFont, sans-serif";
      ctx.fillText(
        "Click '+ Add USB' to pick each jerboa-1616-four CH340 port (ttyUSB* / COM*) in Chrome. Shift+Click lists all serial adapters.",
        areaX + 28,
        areaY + 74
      );

      if (!state.addingUsb && !state.scanning) {
        const ctaHover = state.hovered && state.hovered.kind === "add_usb_cta";
        const ctaRect = { x: areaX + 28, y: areaY + 96, w: 190, h: 36 };
        fillStrokeRoundRect(
          ctaRect.x,
          ctaRect.y,
          ctaRect.w,
          ctaRect.h,
          7,
          ctaHover ? "#23364f" : "#1a283b",
          "#4cc9f0",
          1.5
        );
        ctx.fillStyle = "#e6fcff";
        ctx.font = "600 14px -apple-system, BlinkMacSystemFont, sans-serif";
        const label = "+ Add USB Board";
        const lw = ctx.measureText(label).width;
        ctx.fillText(label, ctaRect.x + (ctaRect.w - lw) / 2, ctaRect.y + 23);
        hitRegions.push({ kind: "add_usb_cta", rect: ctaRect });
      }
      return;
    }

    const n = state.boards.length;
    const gap = n >= 4 ? 14 : 24;
    const maxWByWidth = Math.floor((areaW - gap * (n - 1)) / n);
    const boardW = Math.max(180, Math.min(524, maxWByWidth));
    const pcbH = n <= 2 ? areaH : Math.min(areaH, Math.round(boardW * 1.32));
    const compact = boardW < 330;

    for (let i = 0; i < n; i++) {
      const bx = areaX + i * (boardW + gap);
      drawSingleBoard(state.boards[i], bx, areaY, boardW, pcbH, compact, pulse, now);
    }
  }

  function drawSingleBoard(board, pcbX, pcbY, bw, pcbH, compact, pulse, now) {
    const isVisiting = state.visitingPort === board.port;
    fillStrokeRoundRect(
      pcbX,
      pcbY,
      bw,
      pcbH,
      11,
      "#101822",
      isVisiting ? "#ffd166" : "#2b3b54",
      isVisiting ? 2.5 : 2
    );

    const pad = 14;
    const gutter = 10;
    const innerX = pcbX + pad;
    const innerY = pcbY + pad;
    const innerW = bw - pad * 2;
    const innerH = pcbH - pad * 2;

    const dH = Math.round((innerH - gutter * 2) * 0.34);
    const rowH = Math.floor((innerH - gutter * 2 - dH) / 2);
    const colW = Math.floor((innerW - gutter) / 2);

    const yD = innerY;
    const yRow1 = yD + dH + gutter;
    const yRow2 = yRow1 + rowH + gutter;

    const regionRects = {
      D: { x: innerX, y: yD, w: innerW, h: dH },
      X: { x: innerX, y: yRow1, w: colW, h: rowH },
      Y: { x: innerX + colW + gutter, y: yRow1, w: innerW - colW - gutter, h: rowH },
      Z: { x: innerX, y: yRow2, w: colW, h: rowH },
      T: { x: innerX + colW + gutter, y: yRow2, w: innerW - colW - gutter, h: rowH }
    };

    const slotMap = {};
    const targets = board.targets || [];
    for (let i = 0; i < targets.length; i++) {
      slotMap[targets[i].target] = targets[i];
    }

    const order = ["D", "X", "Y", "Z", "T"];
    for (let i = 0; i < order.length; i++) {
      const targetName = order[i];
      const rect = regionRects[targetName];
      const slot = slotMap[targetName] || { target: targetName };
      drawBoardRegion(board, targetName, slot, rect, compact, pulse, now);
    }
  }

  function drawBoardRegion(board, targetName, slot, rect, compact, pulse, now) {
    const isDisplay = targetName === "D";
    const hasBrush = Boolean(state.selectedBrush);
    const compatible = !hasBrush || brushSupportsTarget(state.selectedBrush, targetName);
    const matchesBrush = hasBrush && slotMatchesBrush(slot, state.selectedBrush);

    const isHovered =
      state.hovered &&
      state.hovered.kind === "section" &&
      state.hovered.port === board.port &&
      state.hovered.target === targetName;

    const slotJobs = jobsForSlot(board.port, targetName);
    let flashingJob = null;
    for (let i = 0; i < slotJobs.length; i++) {
      if (slotJobs[i].job.status === "flashing") {
        flashingJob = slotJobs[i].job;
        break;
      }
    }
    const queuedList = slotJobs.filter(function (s) { return s.job.status === "queued"; });
    const nextQueued = queuedList.length ? queuedList[queuedList.length - 1] : null;
    const recent = state.recentStatus[board.port + "::" + targetName];
    const activeRecent = recent && recent.until > now ? recent : null;

    const accent = isDisplay ? "#c77dff" : "#4cc9f0";

    ctx.save();
    if (hasBrush && !compatible && !flashingJob && !nextQueued) {
      ctx.globalAlpha = 0.42;
    }

    let fill = isDisplay ? "#171c2b" : "#151f2d";
    let stroke = isDisplay ? "#393456" : "#29384e";
    let lw = 1.5;

    if (flashingJob) {
      fill = "rgba(76, 201, 240, " + (0.13 + 0.09 * pulse) + ")";
      stroke = "#4cc9f0";
      lw = 2.6;
    } else if (nextQueued) {
      fill = "rgba(224, 159, 62, 0.13)";
      stroke = "#e09f3e";
      lw = 2.2;
    } else if (hasBrush && compatible && isHovered) {
      fill = isDisplay ? "rgba(199, 125, 255, 0.17)" : "rgba(76, 201, 240, 0.16)";
      stroke = accent;
      lw = 2.6;
    } else if (matchesBrush) {
      fill = "rgba(46, 160, 67, 0.12)";
      stroke = "#3fb950";
      lw = 2;
    } else if (isHovered && compatible) {
      fill = isDisplay ? "#20263a" : "#1c293b";
      stroke = accent;
      lw = 2;
    }

    if (slot.error) {
      stroke = "#f85149";
    }

    fillStrokeRoundRect(rect.x, rect.y, rect.w, rect.h, 8, fill, stroke, lw);

    ctx.fillStyle = (isHovered && compatible) ? accent : (isDisplay ? "#b48ef0" : "#68b5d6");
    ctx.font = compact ? "800 15px ui-monospace, monospace" : "800 18px ui-monospace, monospace";
    ctx.fillText(targetName, rect.x + 14, rect.y + (compact ? 25 : 30));

    const pres = resolveSlotPresentation(slot);

    if (!isDisplay) {
      drawOctalRYGDots(
        rect.x + rect.w - 14,
        rect.y + (compact ? 20 : 23),
        pres.octal,
        compact ? 3.4 : 4.2,
        compact ? 10 : 12.5
      );
    }

    const textX = rect.x + 14;
    const textMaxW = rect.w - 28;

    if (pres.entry && pres.entry.generation === 3) {
      const modY = rect.y + Math.round(rect.h * 0.44);
      ctx.fillStyle = "#79c0ff";
      ctx.font = compact ? "700 11px ui-monospace, monospace" : "700 13px ui-monospace, monospace";
      ctx.fillText(truncateText(pres.topTag, textMaxW), textX, modY);

      const modeY = modY + (compact ? 20 : 25);
      ctx.fillStyle = "#f0f6fc";
      ctx.font = compact
        ? "800 17px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace"
        : "800 22px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace";
      ctx.fillText(truncateText(pres.mainLabel, textMaxW), textX, modeY);
    } else {
      const nameY = rect.y + Math.round(rect.h * 0.56);
      ctx.fillStyle = slot.flashBlank || (pres.entry && pres.entry.id === "single/idle.hex")
        ? "#8b949e"
        : (slot.error ? "#ff7b72" : "#f0f6fc");
      ctx.font = compact
        ? "700 14.5px -apple-system, BlinkMacSystemFont, sans-serif"
        : "700 18px -apple-system, BlinkMacSystemFont, sans-serif";
      ctx.fillText(truncateText(pres.mainLabel, textMaxW), textX, nameY);

      if (pres.subLabel) {
        ctx.fillStyle = "#7d8897";
        ctx.font = compact ? "400 10.5px ui-monospace, monospace" : "400 12px ui-monospace, monospace";
        ctx.fillText(
          truncateText(slot.detectedFirmwareId || pres.subLabel, textMaxW),
          textX,
          nameY + (compact ? 17 : 21)
        );
      }
    }

    const pillH = compact ? 22 : 24;
    const pillRect = {
      x: rect.x + 10,
      y: rect.y + rect.h - pillH - 10,
      w: rect.w - 20,
      h: pillH
    };

    if (flashingJob) {
      fillStrokeRoundRect(
        pillRect.x,
        pillRect.y,
        pillRect.w,
        pillRect.h,
        5,
        "rgba(76, 201, 240, " + (0.20 + 0.14 * pulse) + ")",
        "#4cc9f0",
        1.2
      );
      ctx.fillStyle = "#e6fcff";
      ctx.font = "700 11px ui-monospace, monospace";
      ctx.fillText(
        truncateText("Applying " + flashingJob.shortTitle + "...", pillRect.w - 14),
        pillRect.x + 8,
        pillRect.y + 15.5
      );
    } else if (nextQueued) {
      fillStrokeRoundRect(
        pillRect.x,
        pillRect.y,
        pillRect.w,
        pillRect.h,
        5,
        "rgba(224, 159, 62, 0.22)",
        "#e09f3e",
        1.2
      );
      ctx.fillStyle = "#ffd166";
      ctx.font = "700 11px ui-monospace, monospace";
      ctx.fillText(
        truncateText("Queued #" + nextQueued.queueRank + " -> " + nextQueued.job.shortTitle, pillRect.w - 14),
        pillRect.x + 8,
        pillRect.y + 15.5
      );
    } else if (activeRecent) {
      const ok = activeRecent.kind === "ok";
      fillStrokeRoundRect(
        pillRect.x,
        pillRect.y,
        pillRect.w,
        pillRect.h,
        5,
        ok ? "rgba(46, 160, 67, 0.20)" : "rgba(248, 81, 73, 0.20)",
        ok ? "#3fb950" : "#f85149",
        1.1
      );
      ctx.fillStyle = ok ? "#aff5b4" : "#ffa198";
      ctx.font = "700 11px ui-monospace, monospace";
      ctx.fillText(
        truncateText(activeRecent.text, pillRect.w - 14),
        pillRect.x + 8,
        pillRect.y + 15.5
      );
    }

    ctx.restore();

    hitRegions.push({
      kind: "section",
      rect: rect,
      port: board.port,
      board: board,
      target: targetName,
      compatible: compatible
    });
  }

  function formatPinBrief(entry) {
    if (!entry || !entry.pins) return "";
    const p = entry.pins;
    const pairs = [["K", p.k], ["A", p.a], ["B", p.b], ["C", p.c], ["F", p.f], ["L", p.l], ["M", p.m]];
    const parts = [];
    for (let i = 0; i < pairs.length; i++) {
      const k = pairs[i][0];
      const v = pairs[i][1];
      if (v) {
        parts.push(k + ":" + v.split("(")[0].trim());
      }
    }
    return parts.join(" | ");
  }

  function describeEntryAndMode(entry, modeSpec, prefix) {
    if (!entry) return "";
    const pfx = prefix || "";
    const pins = formatPinBrief(entry);
    const pinSuffix = pins ? ("  •  " + pins) : "";
    if (modeSpec) {
      return pfx + entry.shortTitle + " · " + modeSpec.label + " [" + modeSpec.ledSpec + "] — " +
        modeSpec.title + ": " + modeSpec.summary + pinSuffix;
    }
    return pfx + (entry.shortTitle || entry.id) + " (" + entry.id + ") — " + entry.summary + pinSuffix;
  }

  function describeSlot(slot) {
    if (!slot) return "";
    const pres = resolveSlotPresentation(slot);
    if (pres.entry) {
      return describeEntryAndMode(pres.entry, pres.modeSpec, "[" + slot.target + "] ");
    }
    if (slot.flashBlank) {
      return "[" + slot.target + "] Blank (unprogrammed)";
    }
    if (slot.error) {
      return "[" + slot.target + "] UPDI error: " + slot.error;
    }
    return "[" + slot.target + "] Custom firmware";
  }

  function drawBottomBar(x, y, w, h, now) {
    fillStrokeRoundRect(x, y, w, h, 7, "#121822", "#253246", 1);

    let text = "";
    let color = "#9aa4b2";

    if (state.hovered && (state.hovered.kind === "add_usb" || state.hovered.kind === "add_usb_cta")) {
      text = "Open Chrome's USB serial picker (filtered to CH340 VID 0x1a86). Hold Shift while clicking to show all serial ports.";
      color = "#e6edf3";
    } else if (state.hovered && state.hovered.kind === "brush") {
      text = describeEntryAndMode(state.hovered.brush.entry, state.hovered.brush.modeSpec);
      color = "#e6edf3";
    } else if (state.hovered && state.hovered.kind === "section") {
      const b = state.boards.find(function (bd) { return bd.port === state.hovered.port; });
      const slot = b && (b.targets || []).find(function (t) { return t.target === state.hovered.target; });
      if (state.selectedBrush && state.hovered.compatible) {
        const brushLabel = formatJobLabel(state.selectedBrush.entry, state.selectedBrush.modeSpec);
        text = "Click [" + state.hovered.target + "] to set " + brushLabel + "  •  Currently " + describeSlot(slot);
        color = "#e6edf3";
      } else {
        text = describeSlot(slot);
        color = "#c9d1d9";
      }
    } else if (state.lastActivity && state.lastActivityUntil > now) {
      text = state.lastActivity;
      color = "#c9d1d9";
    } else if (state.selectedBrush) {
      text = describeEntryAndMode(state.selectedBrush.entry, state.selectedBrush.modeSpec);
      color = "#c9d1d9";
    } else {
      text = state.lastActivity;
    }

    ctx.fillStyle = color;
    ctx.font = "400 12px ui-monospace, monospace";
    ctx.fillText(truncateText(text, w - 24), x + 12, y + 20);
  }

  function drawCanvas(now) {
    const ts = now !== undefined ? now : performance.now();
    setupHiDPI();
    hitRegions = [];

    const pulse = 0.5 + 0.5 * Math.sin(ts / 180);

    ctx.fillStyle = "#0d1219";
    ctx.fillRect(0, 0, CANVAS_W, CANVAS_H);

    drawLeftSidebar(14, 14, 384, 734);
    drawBoardsArea(420, 14, 1066, 734, pulse, ts);
    drawBottomBar(14, 756, 1472, 32, ts);
  }

  // ---------------------------------------------------------------------------
  // Pointer & Keyboard Events
  // ---------------------------------------------------------------------------

  function pointerToCanvas(evt) {
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return { x: -1, y: -1 };
    return {
      x: (evt.clientX - rect.left) * (CANVAS_W / rect.width),
      y: (evt.clientY - rect.top) * (CANVAS_H / rect.height)
    };
  }

  function findHit(pt) {
    for (let i = hitRegions.length - 1; i >= 0; i--) {
      const hr = hitRegions[i];
      const r = hr.rect;
      if (pt.x >= r.x && pt.x <= r.x + r.w && pt.y >= r.y && pt.y <= r.y + r.h) {
        return hr;
      }
    }
    return null;
  }

  function sameHit(a, b) {
    if (a === b) return true;
    if (!a || !b || a.kind !== b.kind) return false;
    if (a.kind === "brush") return sameBrush(a.brush, b.brush);
    if (a.kind === "section") return a.port === b.port && a.target === b.target;
    return true;
  }

  canvas.addEventListener("mousemove", function (evt) {
    const hit = findHit(pointerToCanvas(evt));
    if (!hit) {
      canvas.style.cursor = "default";
    } else if (hit.kind === "section" && state.selectedBrush && !hit.compatible) {
      canvas.style.cursor = "not-allowed";
    } else {
      canvas.style.cursor = "pointer";
    }
    if (!sameHit(hit, state.hovered)) {
      state.hovered = hit;
      requestRender();
    }
  });

  canvas.addEventListener("mouseleave", function () {
    canvas.style.cursor = "default";
    if (state.hovered) {
      state.hovered = null;
      requestRender();
    }
  });

  canvas.addEventListener("click", function (evt) {
    const hit = findHit(pointerToCanvas(evt));
    if (!hit) return;

    if (hit.kind === "add_usb" || hit.kind === "add_usb_cta") {
      addUsbBoard(Boolean(evt.shiftKey));
    } else if (hit.kind === "scan") {
      scanBoards(true);
    } else if (hit.kind === "visit_leds") {
      visitAllBoardLeds();
    } else if (hit.kind === "brush") {
      state.selectedBrush = sameBrush(state.selectedBrush, hit.brush) ? null : hit.brush;
      state.lastActivityUntil = 0;
      requestRender();
    } else if (hit.kind === "section") {
      if (!state.selectedBrush) {
        state.lastActivity = "Choose a firmware module on the left first, then click one or more board regions.";
        state.lastActivityUntil = performance.now() + 3500;
        requestRender();
        return;
      }
      if (!hit.compatible) {
        const where = state.selectedBrush.entry.role === "display" ? "D" : "X, Y, Z, or T";
        state.lastActivity =
          formatJobLabel(state.selectedBrush.entry, state.selectedBrush.modeSpec) +
          " applies only to " + where + ".";
        state.lastActivityUntil = performance.now() + 3000;
        requestRender();
        return;
      }
      enqueueFlash(
        hit.board,
        hit.target,
        state.selectedBrush.entry,
        state.selectedBrush.mode,
        state.selectedBrush.modeSpec
      );
    }
  });

  window.addEventListener("keydown", function (evt) {
    if (evt.key === "Escape" && state.selectedBrush) {
      state.selectedBrush = null;
      requestRender();
    }
  });

  window.addEventListener("resize", function () {
    requestRender();
  });

  // ---------------------------------------------------------------------------
  // Initialization
  // ---------------------------------------------------------------------------

  function applyInitialBrushFromQuery() {
    if (state.selectedBrush) return;
    const q = new URLSearchParams(window.location.search).get("brush");
    if (!q) return;
    const upper = q.trim().toUpperCase();
    const groups = paletteGroups();
    for (let gi = 0; gi < groups.length; gi++) {
      const tiles = groups[gi].tiles;
      for (let ti = 0; ti < tiles.length; ti++) {
        const t = tiles[ti];
        if (
          t.label.toUpperCase() === upper ||
          t.entry.id.toUpperCase() === upper ||
          (t.entry.id + ":" + t.mode).toUpperCase() === upper
        ) {
          state.selectedBrush = t;
          return;
        }
      }
    }
  }

  async function initApp() {
    requestRender();
    try {
      const res = await fetch("api/catalog", { cache: "no-cache" });
      const data = await res.json();
      if (!res.ok) {
        throw new Error(data.error || "Failed to load firmware catalog");
      }
      state.catalog = data.entries || [];
      state.catalogById = {};
      for (let i = 0; i < state.catalog.length; i++) {
        state.catalogById[state.catalog[i].id] = state.catalog[i];
      }
      serialMgr.setCatalog(state.catalog);
      applyInitialBrushFromQuery();
      await scanBoards(false);
    } catch (err) {
      state.errorMsg = err.message || String(err);
      state.lastActivity = "Initialization failed: " + state.errorMsg;
      state.lastActivityUntil = performance.now() + 10000;
      requestRender();
    }
  }

  initApp();
})();
