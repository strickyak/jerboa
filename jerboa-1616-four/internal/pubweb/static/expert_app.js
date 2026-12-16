// expert_app.js - Expert multi-board dropdown & preset view for pubweb (Chrome Web Serial).
(function () {
  "use strict";

  const btnAddUsb = document.getElementById("btn-add-usb");
  const btnRescan = document.getElementById("btn-rescan");
  const btnProgramAll = document.getElementById("btn-program-all");
  const alertEl = document.getElementById("global-alert");
  const boardsEl = document.getElementById("boards-container");
  const logEl = document.getElementById("log-entries");

  const state = {
    catalog: [],
    catalogById: {},
    presets: [],
    boards: [],
    staged: {}, // `${port}::${target}` -> { firmwareId, mode }
    busy: false
  };

  const serialMgr = window.JerboaWebSerial.createManager({
    hexBaseUrl: "hex/",
    onDisconnect: function (remaining) {
      state.boards = remaining;
      addLog("USB board disconnected.", "info");
      renderBoards();
    }
  });

  function addLog(msg, kind) {
    const div = document.createElement("div");
    if (kind) div.className = "log-" + kind;
    const stamp = new Date().toLocaleTimeString();
    div.textContent = "[" + stamp + "] " + msg;
    logEl.prepend(div);
  }

  function showAlert(msg) {
    if (!msg) {
      alertEl.hidden = true;
      alertEl.textContent = "";
    } else {
      alertEl.hidden = false;
      alertEl.textContent = msg;
    }
  }

  function supportsTarget(entry, targetName) {
    if (entry.role === "any") return true;
    return targetName === "D" ? entry.role === "display" : entry.role === "voice";
  }

  function slotKey(port, target) {
    return port + "::" + target;
  }

  function currentChoiceForSlot(port, slot) {
    const st = state.staged[slotKey(port, slot.target)];
    if (st) return st;
    const entry = slot.detectedFirmwareId ? state.catalogById[slot.detectedFirmwareId] : null;
    return {
      firmwareId: entry ? entry.id : (slot.target === "D" ? "display.hex" : "third/vco.hex"),
      mode: entry && entry.generation === 3 ? (slot.detectedMode || entry.defaultMode || 1) : 0
    };
  }

  function isSlotDirty(port, slot) {
    const st = state.staged[slotKey(port, slot.target)];
    if (!st) return false;
    if (slot.flashBlank || slot.detectedFirmwareId !== st.firmwareId) return true;
    const entry = state.catalogById[st.firmwareId];
    if (entry && entry.generation === 3) {
      return (slot.detectedMode || entry.defaultMode || 1) !== (st.mode || entry.defaultMode || 1);
    }
    return false;
  }

  function countDirty() {
    let n = 0;
    for (let bi = 0; bi < state.boards.length; bi++) {
      const b = state.boards[bi];
      const targets = b.targets || [];
      for (let ti = 0; ti < targets.length; ti++) {
        if (isSlotDirty(b.port, targets[ti])) n++;
      }
    }
    return n;
  }

  function updateToolbar() {
    const supported = serialMgr.isSupported();
    btnAddUsb.disabled = state.busy || !supported;
    btnRescan.disabled = state.busy || !supported;
    const dirty = countDirty();
    btnProgramAll.disabled = state.busy || dirty === 0;
    btnProgramAll.textContent = "Program All Changed (" + dirty + ")";
  }

  function renderBoards() {
    updateToolbar();
    boardsEl.textContent = "";

    if (!serialMgr.isSupported()) {
      showAlert(
        serialMgr.isSecure()
          ? "Chrome Web Serial API is not available in this browser. Open in desktop Chrome or Chromium."
          : "Chrome requires HTTPS (or http://localhost) to enable Web Serial USB access."
      );
      return;
    }

    if (state.boards.length === 0) {
      const div = document.createElement("div");
      div.className = "banner";
      div.textContent =
        "No USB boards connected yet. Click '+ Add USB Board' above to pick each jerboa-1616-four CH340 port in Chrome.";
      boardsEl.appendChild(div);
      return;
    }

    for (let bi = 0; bi < state.boards.length; bi++) {
      const board = state.boards[bi];
      const card = document.createElement("section");
      card.className = "board-card";

      const hdr = document.createElement("div");
      hdr.className = "board-header";

      const left = document.createElement("div");
      const idSpan = document.createElement("span");
      idSpan.className = "board-id";
      idSpan.textContent = "Board #" + (bi + 1) + " · " + board.boardId;
      left.appendChild(idSpan);
      if (board.dSerialHex) {
        const ser = document.createElement("span");
        ser.className = "slot-meta";
        ser.textContent = "  (D:" + board.dSerialHex + ")";
        left.appendChild(ser);
      }

      const actions = document.createElement("div");
      actions.className = "top-actions";

      if (state.presets.length > 0) {
        const presetSel = document.createElement("select");
        const opt0 = document.createElement("option");
        opt0.value = "";
        opt0.textContent = "Load Board Preset…";
        presetSel.appendChild(opt0);
        for (let pi = 0; pi < state.presets.length; pi++) {
          const p = state.presets[pi];
          const o = document.createElement("option");
          o.value = p.id;
          o.textContent = p.title;
          presetSel.appendChild(o);
        }
        presetSel.addEventListener("change", function () {
          const pr = state.presets.find(function (x) { return x.id === presetSel.value; });
          if (!pr) return;
          Object.keys(pr.targets || {}).forEach(function (t) {
            const fwId = pr.targets[t];
            const e = state.catalogById[fwId];
            if (e) {
              state.staged[slotKey(board.port, t)] = {
                firmwareId: fwId,
                mode: e.generation === 3 ? (e.defaultMode || 1) : 0
              };
            }
          });
          renderBoards();
        });
        actions.appendChild(presetSel);
      }

      const btnLeds = document.createElement("button");
      btnLeds.type = "button";
      btnLeds.textContent = "Visit LEDs";
      btnLeds.disabled = state.busy;
      btnLeds.addEventListener("click", function () {
        runIdentify(board.port);
      });
      actions.appendChild(btnLeds);

      hdr.appendChild(left);
      hdr.appendChild(actions);
      card.appendChild(hdr);

      const grid = document.createElement("div");
      grid.className = "board-grid";

      const order = ["D", "X", "Y", "Z", "T"];
      for (let oi = 0; oi < order.length; oi++) {
        const tName = order[oi];
        const slot = (board.targets || []).find(function (s) { return s.target === tName; }) || { target: tName };
        const choice = currentChoiceForSlot(board.port, slot);
        const dirty = isSlotDirty(board.port, slot);

        const sCard = document.createElement("div");
        sCard.className = "slot-card" +
          (tName === "D" ? " slot-display" : "") +
          (dirty ? " slot-dirty" : "");

        const top = document.createElement("div");
        top.className = "slot-top";
        const badge = document.createElement("span");
        badge.className = "slot-badge";
        badge.textContent = tName;
        const onChip = document.createElement("span");
        onChip.className = "slot-meta";
        onChip.textContent = slot.flashBlank
          ? "On chip: Blank"
          : ("On chip: " + (slot.detectedShortTitle || slot.detectedFirmwareId || "Custom") +
            (slot.detectedModeLabel ? (" · " + slot.detectedModeLabel + " [" + slot.detectedLedSpec + "]") : ""));
        top.appendChild(badge);
        top.appendChild(onChip);
        sCard.appendChild(top);

        const ctrls = document.createElement("div");
        ctrls.className = "slot-controls";

        const fwSel = document.createElement("select");
        fwSel.disabled = state.busy;
        for (let ei = 0; ei < state.catalog.length; ei++) {
          const e = state.catalog[ei];
          if (!supportsTarget(e, tName)) continue;
          if (e.generation === 3 && Array.isArray(e.modes) && e.modes.length) {
            for (let mi = 0; mi < e.modes.length; mi++) {
              const m = e.modes[mi];
              const opt = document.createElement("option");
              opt.value = e.id + "::" + m.octal;
              opt.textContent = e.shortTitle + " · " + m.label + " [" + m.ledSpec + "] — " + m.title;
              if (choice.firmwareId === e.id && (choice.mode || e.defaultMode || 1) === m.octal) {
                opt.selected = true;
              }
              fwSel.appendChild(opt);
            }
          } else {
            const opt = document.createElement("option");
            opt.value = e.id + "::0";
            opt.textContent = (e.shortTitle || e.id) + " — " + e.title;
            if (choice.firmwareId === e.id) opt.selected = true;
            fwSel.appendChild(opt);
          }
        }

        fwSel.addEventListener("change", function () {
          const parts = fwSel.value.split("::");
          state.staged[slotKey(board.port, tName)] = {
            firmwareId: parts[0],
            mode: parseInt(parts[1] || "0", 10) || 0
          };
          renderBoards();
        });
        ctrls.appendChild(fwSel);

        const btnProg = document.createElement("button");
        btnProg.type = "button";
        btnProg.className = "btn-primary";
        btnProg.textContent = "Apply";
        btnProg.disabled = state.busy;
        btnProg.addEventListener("click", function () {
          const parts = fwSel.value.split("::");
          programSingle(board.port, tName, parts[0], parseInt(parts[1] || "0", 10) || 0);
        });
        ctrls.appendChild(btnProg);

        sCard.appendChild(ctrls);

        const activeEntry = state.catalogById[choice.firmwareId];
        if (activeEntry) {
          const desc = document.createElement("div");
          desc.className = "slot-meta";
          desc.textContent = activeEntry.summary;
          sCard.appendChild(desc);
        }

        grid.appendChild(sCard);
      }

      card.appendChild(grid);
      boardsEl.appendChild(card);
    }
  }

  async function handleAddUsb(evt) {
    if (state.busy) return;
    state.busy = true;
    showAlert("");
    updateToolbar();
    try {
      const res = await serialMgr.addBoard({ filterCH340: !(evt && evt.shiftKey) });
      state.boards = res.boards || [];
      addLog("Connected USB board " + (res.addedBoard ? res.addedBoard.boardId : ""), "ok");
    } catch (err) {
      if (!err || (err.name !== "NotFoundError" && !/No port selected/i.test(err.message || ""))) {
        const msg = err ? (err.message || String(err)) : "USB error";
        showAlert(msg);
        addLog("USB connect error: " + msg, "err");
      }
    } finally {
      state.busy = false;
      renderBoards();
    }
  }

  async function handleScan() {
    if (state.busy || !serialMgr.isSupported()) return;
    state.busy = true;
    showAlert("");
    updateToolbar();
    try {
      const res = await serialMgr.scanBoards();
      state.boards = res.boards || [];
      addLog("Scanned " + state.boards.length + " authorized USB board(s).", "info");
    } catch (err) {
      const msg = err.message || String(err);
      showAlert(msg);
      addLog("Scan failed: " + msg, "err");
    } finally {
      state.busy = false;
      renderBoards();
    }
  }

  async function runIdentify(portKey) {
    if (state.busy) return;
    state.busy = true;
    updateToolbar();
    try {
      const res = await serialMgr.identifyLEDs(portKey, "ALL");
      addLog("Visited LEDs on " + portKey + " [" + res.targets + "] in " + res.durationMs + " ms.", "ok");
    } catch (err) {
      addLog("Visit LEDs error: " + (err.message || String(err)), "err");
    } finally {
      state.busy = false;
      renderBoards();
    }
  }

  async function programSingle(portKey, targetName, firmwareId, mode) {
    if (state.busy) return;
    state.busy = true;
    updateToolbar();
    try {
      const res = await serialMgr.programTargets(portKey, [{
        target: targetName,
        firmwareId: firmwareId,
        mode: mode
      }]);
      delete state.staged[slotKey(portKey, targetName)];
      state.boards = serialMgr.getBoards();
      const r = res.results[0];
      if (r && r.modeOnly) {
        addLog("Switched [" + targetName + "] -> " + r.firmwareShortTitle + " · " + r.modeLabel + " [" + r.ledSpec + "] (" + r.durationMs + " ms)", "ok");
      } else if (r) {
        addLog("Verified [" + targetName + "] <- " + r.firmwareId + " (" + r.bytes + " B in " + r.durationMs + " ms)", "ok");
      }
    } catch (err) {
      const msg = err.message || String(err);
      showAlert(msg);
      addLog("Program [" + targetName + "] failed: " + msg, "err");
    } finally {
      state.busy = false;
      renderBoards();
    }
  }

  async function programAllChanged() {
    if (state.busy) return;
    state.busy = true;
    updateToolbar();
    try {
      for (let bi = 0; bi < state.boards.length; bi++) {
        const b = state.boards[bi];
        const assignments = [];
        const targets = b.targets || [];
        for (let ti = 0; ti < targets.length; ti++) {
          const s = targets[ti];
          if (isSlotDirty(b.port, s)) {
            const st = state.staged[slotKey(b.port, s.target)];
            assignments.push({
              target: s.target,
              firmwareId: st.firmwareId,
              mode: st.mode
            });
          }
        }
        if (assignments.length > 0) {
          const res = await serialMgr.programTargets(b.port, assignments);
          for (let ai = 0; ai < assignments.length; ai++) {
            delete state.staged[slotKey(b.port, assignments[ai].target)];
          }
          addLog("Updated " + res.results.length + " target(s) on " + b.boardId + " in " + res.totalMs + " ms.", "ok");
        }
      }
      state.boards = serialMgr.getBoards();
    } catch (err) {
      const msg = err.message || String(err);
      showAlert(msg);
      addLog("Batch program failed: " + msg, "err");
    } finally {
      state.busy = false;
      renderBoards();
    }
  }

  btnAddUsb.addEventListener("click", handleAddUsb);
  btnRescan.addEventListener("click", handleScan);
  btnProgramAll.addEventListener("click", programAllChanged);

  async function init() {
    try {
      const res = await fetch("api/catalog", { cache: "no-cache" });
      const data = await res.json();
      if (!res.ok) throw new Error(data.error || "Failed to load catalog");
      state.catalog = data.entries || [];
      state.presets = data.presets || [];
      state.catalogById = {};
      for (let i = 0; i < state.catalog.length; i++) {
        state.catalogById[state.catalog[i].id] = state.catalog[i];
      }
      serialMgr.setCatalog(state.catalog);
      await handleScan();
    } catch (err) {
      showAlert(err.message || String(err));
    }
    renderBoards();
  }

  init();
})();
