(() => {
  "use strict";

  const INSULATOR_STYLE = {
    black: { fill: "#1f2630", ring: "#1f2630", pill: "pill-ok", label: "Исправен", colorRu: "Чёрный", text: "#1f2630" },
    brown: { fill: "#a65c14", ring: "#7c4209", pill: "pill-wear", label: "Износ", colorRu: "Коричневый", text: "#83490b" },
    red: { fill: "#c53030", ring: "#921d1d", pill: "pill-defect", label: "Дефект", colorRu: "Красный", text: "#9b2222" },
  };

  const STATE_CLASS = {
    IDLE: "state-idle",
    STARTING: "state-starting",
    RUNNING: "state-running",
    STOPPING: "state-stopping",
    COMPLETED: "state-completed",
    STOPPED: "state-stopped",
    KILLED: "state-killed",
    ERROR: "state-error",
  };

  const dom = {
    btnStart: document.getElementById("btn-start"),
    btnStop: document.getElementById("btn-stop"),
    btnKill: document.getElementById("btn-kill"),
    wsIndicator: document.getElementById("ws-indicator"),
    missionState: document.getElementById("mission-state"),
    missionPhase: document.getElementById("mission-phase"),
    missionElapsed: document.getElementById("mission-elapsed"),
    droneCoords: document.getElementById("drone-coords"),
    towersCounter: document.getElementById("towers-counter"),
    insulatorsCounter: document.getElementById("insulators-counter"),
    actionBanner: document.getElementById("action-banner"),
    btnFitLep: document.getElementById("btn-fit-lep"),
    btnFitField: document.getElementById("btn-fit-field"),
    btnToggleAruco: document.getElementById("btn-toggle-aruco"),
    canvasWrap: document.getElementById("canvas-wrap"),
    canvas: document.getElementById("map-canvas"),
    cursorCoords: document.getElementById("cursor-coords"),
    cntTotal: document.getElementById("cnt-total"),
    cntOk: document.getElementById("cnt-ok"),
    cntWear: document.getElementById("cnt-wear"),
    cntDefect: document.getElementById("cnt-defect"),
    tbody: document.getElementById("insulators-tbody"),
    updatedAt: document.getElementById("insulators-updated-at"),
    rawJson: document.getElementById("insulators-raw-json"),
    btnCopyJson: document.getElementById("btn-copy-json"),
    btnToggleJson: document.getElementById("btn-toggle-json"),
    jsonBody: document.getElementById("json-body"),
  };

  let worldData = {
    frame_id: "map",
    bounds: [-9.18, 9.18],
    default_size: 0.36,
    markers: [],
    spans: [],
    world_mtime: 0,
  };

  let appState = {
    state: "IDLE",
    active: false,
    starting: false,
    phase: "IDLE",
    message: "Ожидание подключения...",
    elapsed_s: 0,
    drone_pose: null,
    trail: [],
    node_online: false,
    towers: [],
    insulators: [],
    counts: { ok: 0, wear: 0, defect: 0, total: 0 },
    insulators_raw: null,
    updated_at: null,
    world_mtime: 0,
  };

  let showAruco = true;
  let actionInFlight = false;
  let bannerTimer = null;
  let ws = null;
  let wsConnected = false;
  let wsRetryMs = 1000;
  let lastRenderedRaw = undefined;
  let lastInsulatorKey = "";
  let initialFitDone = false;

  const view = {
    centerX: 0,
    centerY: 0,
    scale: 34,
    cssW: 640,
    cssH: 480,
    dragging: false,
    dragStartX: 0,
    dragStartY: 0,
    dragStartCenterX: 0,
    dragStartCenterY: 0,
  };

  function fmtSigned(val, digits = 2) {
    if (val === null || val === undefined || Number.isNaN(Number(val))) {
      return "—";
    }
    const num = Number(val);
    const sign = num >= 0 ? "+" : "";
    return `${sign}${num.toFixed(digits)}`;
  }

  function showBanner(text, isOk) {
    dom.actionBanner.textContent = text;
    dom.actionBanner.classList.remove("hidden", "ok", "err");
    dom.actionBanner.classList.add(isOk ? "ok" : "err");
    if (bannerTimer !== null) {
      clearTimeout(bannerTimer);
    }
    bannerTimer = setTimeout(() => {
      dom.actionBanner.classList.add("hidden");
    }, 5000);
  }

  function setWsStatus(connected) {
    wsConnected = connected;
    dom.wsIndicator.classList.toggle("ws-online", connected);
    dom.wsIndicator.classList.toggle("ws-offline", !connected);
    dom.wsIndicator.title = connected ? "WebSocket: подключено" : "WebSocket: переподключение...";
  }

  function updateControlsAndHeader() {
    const st = String(appState.state || "IDLE").toUpperCase();
    const isActive = Boolean(
      appState.active ||
      appState.starting ||
      st === "STARTING" ||
      st === "RUNNING" ||
      st === "STOPPING"
    );

    dom.btnStart.disabled = Boolean(actionInFlight || isActive);
    dom.btnStop.disabled = Boolean(actionInFlight || !isActive);
    dom.btnKill.disabled = false;

    dom.missionState.textContent = st;
    dom.missionState.className = `state-badge ${STATE_CLASS[st] || "state-idle"}`;
    dom.missionPhase.textContent = appState.phase || "—";
    dom.missionPhase.title = appState.message || "";
    dom.missionElapsed.textContent = `${Number(appState.elapsed_s || 0).toFixed(1)} с`;

    const p = appState.drone_pose;
    if (p) {
      dom.droneCoords.textContent = `X: ${fmtSigned(p.x)} м  Y: ${fmtSigned(p.y)} м  Z: ${Number(p.z).toFixed(2)} м`;
    } else {
      dom.droneCoords.textContent = "X: —  Y: —  Z: —";
    }

    const nTowers = Array.isArray(appState.towers) ? appState.towers.length : 0;
    const nIns = Array.isArray(appState.insulators) ? appState.insulators.length : 0;
    dom.towersCounter.textContent = `${nTowers}/3`;
    dom.insulatorsCounter.textContent = `${nIns}/12`;
  }

  function updateTableAndRawPanel() {
    const insulators = Array.isArray(appState.insulators) ? appState.insulators : [];
    const counts = appState.counts || { ok: 0, wear: 0, defect: 0, total: insulators.length };

    dom.cntTotal.textContent = `${insulators.length}/12`;
    dom.cntOk.textContent = String(counts.ok ?? 0);
    dom.cntWear.textContent = String(counts.wear ?? 0);
    dom.cntDefect.textContent = String(counts.defect ?? 0);

    const insKey = JSON.stringify(insulators);
    if (insKey !== lastInsulatorKey) {
      lastInsulatorKey = insKey;
      dom.tbody.replaceChildren();

      if (insulators.length === 0) {
        const tr = document.createElement("tr");
        tr.className = "empty-row";
        const td = document.createElement("td");
        td.colSpan = 5;
        td.textContent = "Ожидание данных из ROS-топика /insulators...";
        tr.appendChild(td);
        dom.tbody.appendChild(tr);
      } else {
        for (const rec of insulators) {
          const tr = document.createElement("tr");
          const colorKey = String(rec.color || "black").toLowerCase();
          const stInfo = INSULATOR_STYLE[colorKey] || INSULATOR_STYLE.black;

          const tdTower = document.createElement("td");
          tdTower.className = "mono";
          tdTower.textContent = String(rec.tower_id || "");

          const tdCoords = document.createElement("td");
          tdCoords.className = "mono";
          tdCoords.textContent = `(${fmtSigned(rec.x)}, ${fmtSigned(rec.y)})`;

          const tdNum = document.createElement("td");
          tdNum.className = "mono";
          tdNum.textContent = String(rec.insulator_number);

          const tdColor = document.createElement("td");
          const colorWrap = document.createElement("span");
          colorWrap.className = "color-cell";
          const sw = document.createElement("span");
          sw.className = `swatch swatch-${colorKey}`;
          const colorText = document.createElement("span");
          colorText.textContent = String(rec.color_ru || stInfo.colorRu);
          colorWrap.append(sw, colorText);
          tdColor.appendChild(colorWrap);

          const tdState = document.createElement("td");
          const pill = document.createElement("span");
          pill.className = `state-pill ${stInfo.pill}`;
          pill.textContent = String(rec.state || stInfo.label);
          tdState.appendChild(pill);

          tr.append(tdTower, tdCoords, tdNum, tdColor, tdState);
          dom.tbody.appendChild(tr);
        }
      }
    }

    if (appState.updated_at) {
      const dt = new Date(appState.updated_at);
      const timeText = Number.isNaN(dt.getTime())
        ? String(appState.updated_at)
        : dt.toLocaleTimeString("ru-RU");
      dom.updatedAt.textContent = `Обновлено: ${timeText}`;
    } else {
      dom.updatedAt.textContent = "Нет сообщений";
    }

    const raw = appState.insulators_raw;
    if (raw !== lastRenderedRaw) {
      lastRenderedRaw = raw;
      if (!raw) {
        dom.rawJson.textContent = "{}";
      } else {
        try {
          dom.rawJson.textContent = JSON.stringify(JSON.parse(raw), null, 2);
        } catch {
          dom.rawJson.textContent = String(raw);
        }
      }
    }
  }

  function worldToScreen(wx, wy) {
    return {
      x: view.cssW * 0.5 + (wx - view.centerX) * view.scale,
      y: view.cssH * 0.5 - (wy - view.centerY) * view.scale,
    };
  }

  function screenToWorld(sx, sy) {
    return {
      x: (sx - view.cssW * 0.5) / view.scale + view.centerX,
      y: -(sy - view.cssH * 0.5) / view.scale + view.centerY,
    };
  }

  function fitBounds(minX, maxX, minY, maxY, padPx = 44) {
    const w = Math.max(120, view.cssW - 2 * padPx);
    const h = Math.max(120, view.cssH - 2 * padPx);
    const spanX = Math.max(1.5, maxX - minX);
    const spanY = Math.max(1.5, maxY - minY);
    view.centerX = 0.5 * (minX + maxX);
    view.centerY = 0.5 * (minY + maxY);
    view.scale = Math.max(10, Math.min(260, Math.min(w / spanX, h / spanY)));
    requestRender();
  }

  function fitField() {
    const b = Array.isArray(worldData.bounds) && worldData.bounds.length === 2
      ? worldData.bounds
      : [-9.18, 9.18];
    fitBounds(Number(b[0]) - 0.5, Number(b[1]) + 0.5, Number(b[0]) - 0.5, Number(b[1]) + 0.5, 32);
  }

  function fitLep() {
    const pts = [{ x: 0, y: 0 }];
    for (const sp of worldData.spans || []) {
      for (const w of sp.wires || []) {
        for (const p of w.polyline_xyz || []) {
          pts.push({ x: Number(p[0]), y: Number(p[1]) });
        }
      }
    }
    for (const t of appState.towers || []) {
      pts.push({ x: Number(t.x), y: Number(t.y) });
    }
    if (appState.drone_pose) {
      pts.push({ x: Number(appState.drone_pose.x), y: Number(appState.drone_pose.y) });
    }

    if (pts.length <= 1) {
      fitField();
      return;
    }

    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    for (const p of pts) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }
    const padM = 2.0;
    fitBounds(minX - padM, maxX + padM, minY - padM, maxY + padM, 44);
  }

  let renderScheduled = false;
  function requestRender() {
    if (renderScheduled) return;
    renderScheduled = true;
    requestAnimationFrame(() => {
      renderScheduled = false;
      drawCanvas();
    });
  }

  function rectOverlapArea(a, b) {
    const xOverlap = Math.max(0, Math.min(a.x + a.w, b.x + b.w) - Math.max(a.x, b.x));
    const yOverlap = Math.max(0, Math.min(a.y + a.h, b.y + b.h) - Math.max(a.y, b.y));
    return xOverlap * yOverlap;
  }

  function distPointToBox(px, py, box) {
    const cx = Math.max(box.x, Math.min(px, box.x + box.w));
    const cy = Math.max(box.y, Math.min(py, box.y + box.h));
    return Math.hypot(px - cx, py - cy);
  }

  function nearestPointOnBox(px, py, box) {
    return {
      x: Math.max(box.x, Math.min(px, box.x + box.w)),
      y: Math.max(box.y, Math.min(py, box.y + box.h)),
    };
  }

  function drawRoundedRect(ctx, x, y, w, h, r) {
    const rad = Math.min(r, w * 0.5, h * 0.5);
    ctx.beginPath();
    ctx.moveTo(x + rad, y);
    ctx.lineTo(x + w - rad, y);
    ctx.quadraticCurveTo(x + w, y, x + w, y + rad);
    ctx.lineTo(x + w, y + h - rad);
    ctx.quadraticCurveTo(x + w, y + h, x + w - rad, y + h);
    ctx.lineTo(x + rad, y + h);
    ctx.quadraticCurveTo(x, y + h, x, y + h - rad);
    ctx.lineTo(x, y + rad);
    ctx.quadraticCurveTo(x, y, x + rad, y);
    ctx.closePath();
  }

  function chooseTowerCalloutLayouts(towers, screenWirePolylines, originScr) {
    const W = view.cssW;
    const H = view.cssH;
    const placedBoxes = [];
    const layouts = [];
    const towerPts = towers.map((t) => worldToScreen(Number(t.x), Number(t.y)));

    for (let i = 0; i < towers.length; i += 1) {
      const t = towers[i];
      const pt = towerPts[i];
      const ins = Array.isArray(t.insulators) ? t.insulators : [];
      const cardW = 148;
      const cardH = 26 + Math.max(1, ins.length) * 16 + 6;

      let dirX = 1;
      let dirY = 0;
      if (towers.length >= 2) {
        const prev = i > 0 ? towerPts[i - 1] : towerPts[i];
        const next = i < towers.length - 1 ? towerPts[i + 1] : towerPts[i];
        const dx = next.x - prev.x;
        const dy = next.y - prev.y;
        const n = Math.hypot(dx, dy);
        if (n > 1e-3) {
          dirX = dx / n;
          dirY = dy / n;
        }
      }
      const normX = -dirY;
      const normY = dirX;

      const dirs = [
        [normX, normY],
        [-normX, -normY],
        [normX * 0.85 + dirX * 0.5, normY * 0.85 + dirY * 0.5],
        [-normX * 0.85 + dirX * 0.5, -normY * 0.85 + dirY * 0.5],
        [normX * 0.85 - dirX * 0.5, normY * 0.85 - dirY * 0.5],
        [-normX * 0.85 - dirX * 0.5, -normY * 0.85 - dirY * 0.5],
        [0, -1],
        [1, 0],
        [0, 1],
        [-1, 0],
        [0.707, -0.707],
        [-0.707, -0.707],
        [0.707, 0.707],
        [-0.707, 0.707],
      ];
      const radii = [68, 108, 152, 198];

      let bestBox = null;
      let bestScore = Infinity;

      for (const r of radii) {
        for (const [ux, uy] of dirs) {
          const cx = pt.x + ux * r;
          const cy = pt.y + uy * r;
          const box = {
            x: Math.round(cx - cardW * 0.5),
            y: Math.round(cy - cardH * 0.5),
            w: cardW,
            h: cardH,
          };

          let score = r * 0.45;

          if (box.x < 8) score += (8 - box.x) * 40 + 2500;
          if (box.y < 8) score += (8 - box.y) * 40 + 2500;
          if (box.x + box.w > W - 8) score += (box.x + box.w - (W - 8)) * 40 + 2500;
          if (box.y + box.h > H - 30) score += (box.y + box.h - (H - 30)) * 40 + 2500;

          for (const pb of placedBoxes) {
            const area = rectOverlapArea(
              { x: box.x - 6, y: box.y - 6, w: box.w + 12, h: box.h + 12 },
              pb
            );
            if (area > 0) {
              score += 12000 + area * 8;
            }
          }

          for (const tp of towerPts) {
            const d = distPointToBox(tp.x, tp.y, box);
            if (d < 18) {
              score += 5000 + (18 - d) * 100;
            }
          }

          const dOrg = distPointToBox(originScr.x, originScr.y, box);
          if (dOrg < 22) {
            score += 900;
          }

          for (const poly of screenWirePolylines) {
            for (const wp of poly) {
              if (
                wp.x >= box.x - 4 &&
                wp.x <= box.x + box.w + 4 &&
                wp.y >= box.y - 4 &&
                wp.y <= box.y + box.h + 4
              ) {
                score += 220;
              }
            }
          }

          if (score < bestScore) {
            bestScore = score;
            bestBox = box;
          }
        }
      }

      if (!bestBox) {
        bestBox = {
          x: Math.round(pt.x + 20),
          y: Math.round(pt.y - cardH * 0.5),
          w: cardW,
          h: cardH,
        };
      }

      placedBoxes.push(bestBox);
      layouts.push({ tower: t, anchor: pt, box: bestBox });
    }

    return layouts;
  }

  function drawCanvas() {
    const canvas = dom.canvas;
    const ctx = canvas.getContext("2d");
    if (!ctx) return;

    const dpr = window.devicePixelRatio || 1;
    const targetW = Math.round(view.cssW * dpr);
    const targetH = Math.round(view.cssH * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }

    ctx.save();
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const W = view.cssW;
    const H = view.cssH;

    ctx.fillStyle = "#fafbfc";
    ctx.fillRect(0, 0, W, H);

    const topLeft = screenToWorld(0, 0);
    const botRight = screenToWorld(W, H);
    const visMinX = Math.floor(Math.min(topLeft.x, botRight.x));
    const visMaxX = Math.ceil(Math.max(topLeft.x, botRight.x));
    const visMinY = Math.floor(Math.min(topLeft.y, botRight.y));
    const visMaxY = Math.ceil(Math.max(topLeft.y, botRight.y));

    const gridStep = view.scale < 16 ? 2 : 1;
    ctx.lineWidth = 1;
    ctx.font = "10.5px ui-monospace, Consolas, monospace";

    for (let x = Math.floor(visMinX / gridStep) * gridStep; x <= visMaxX; x += gridStep) {
      const sx = worldToScreen(x, 0).x;
      ctx.strokeStyle = x === 0 ? "#bac3cf" : (x % 5 === 0 ? "#d0d7e0" : "#e4e8ee");
      ctx.beginPath();
      ctx.moveTo(sx, 0);
      ctx.lineTo(sx, H);
      ctx.stroke();

      if (x !== 0 && sx >= 36 && sx <= W - 18 && (view.scale >= 22 || x % 2 === 0)) {
        ctx.fillStyle = "#606b78";
        ctx.textAlign = "center";
        ctx.textBaseline = "top";
        ctx.fillText(`${x} м`, sx, 6);
      }
    }

    for (let y = Math.floor(visMinY / gridStep) * gridStep; y <= visMaxY; y += gridStep) {
      const sy = worldToScreen(0, y).y;
      ctx.strokeStyle = y === 0 ? "#bac3cf" : (y % 5 === 0 ? "#d0d7e0" : "#e4e8ee");
      ctx.beginPath();
      ctx.moveTo(0, sy);
      ctx.lineTo(W, sy);
      ctx.stroke();

      if (y !== 0 && sy >= 22 && sy <= H - 36 && (view.scale >= 22 || y % 2 === 0)) {
        ctx.fillStyle = "#606b78";
        ctx.textAlign = "left";
        ctx.textBaseline = "middle";
        ctx.fillText(`${y} м`, 6, sy);
      }
    }

    const bounds = Array.isArray(worldData.bounds) && worldData.bounds.length === 2
      ? worldData.bounds
      : [-9.18, 9.18];
    const bMin = Number(bounds[0]);
    const bMax = Number(bounds[1]);
    const pTopLeft = worldToScreen(bMin, bMax);
    const pBotRight = worldToScreen(bMax, bMin);

    ctx.save();
    ctx.strokeStyle = "#9aa7b8";
    ctx.lineWidth = 1.2;
    ctx.setLineDash([6, 4]);
    ctx.strokeRect(
      pTopLeft.x,
      pTopLeft.y,
      pBotRight.x - pTopLeft.x,
      pBotRight.y - pTopLeft.y
    );
    ctx.restore();

    ctx.fillStyle = "#606b78";
    ctx.font = "11px ui-monospace, Consolas, monospace";
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText("aruco_map 18.36×18.36 м", pTopLeft.x + 4, pTopLeft.y - 4);

    if (showAruco && Array.isArray(worldData.markers)) {
      ctx.fillStyle = "#eef1f5";
      ctx.strokeStyle = "#d5dae0";
      ctx.lineWidth = 0.8;
      for (const m of worldData.markers) {
        const half = Number(m.size || 0.36) * 0.5;
        const tl = worldToScreen(m.x - half, m.y + half);
        const side = Number(m.size || 0.36) * view.scale;
        if (tl.x + side < 0 || tl.x > W || tl.y + side < 0 || tl.y > H) continue;
        ctx.fillRect(tl.x, tl.y, side, side);
        ctx.strokeRect(tl.x, tl.y, side, side);
        if (view.scale >= 36) {
          ctx.fillStyle = "#7a8594";
          ctx.font = "8.5px ui-monospace, Consolas, monospace";
          ctx.textAlign = "center";
          ctx.textBaseline = "middle";
          ctx.fillText(String(m.id), tl.x + side * 0.5, tl.y + side * 0.5);
          ctx.fillStyle = "#eef1f5";
        }
      }
    }

    const screenWirePolylines = [];
    for (const sp of worldData.spans || []) {
      for (const wire of sp.wires || []) {
        const poly = wire.polyline_xyz || [];
        if (poly.length < 2) continue;
        const scrPts = poly.map((pt) => worldToScreen(Number(pt[0]), Number(pt[1])));
        screenWirePolylines.push(scrPts);

        ctx.beginPath();
        ctx.moveTo(scrPts[0].x, scrPts[0].y);
        for (let k = 1; k < scrPts.length; k += 1) {
          ctx.lineTo(scrPts[k].x, scrPts[k].y);
        }
        ctx.strokeStyle = "#c98200";
        ctx.lineWidth = 2;
        ctx.stroke();
      }
    }

    const originScr = worldToScreen(0, 0);
    const axisPx = Math.max(28, Math.min(54, view.scale * 1.0));

    ctx.strokeStyle = "#2b3440";
    ctx.fillStyle = "#2b3440";
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    ctx.moveTo(originScr.x, originScr.y);
    ctx.lineTo(originScr.x + axisPx, originScr.y);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(originScr.x + axisPx + 6, originScr.y);
    ctx.lineTo(originScr.x + axisPx - 3, originScr.y - 3.5);
    ctx.lineTo(originScr.x + axisPx - 3, originScr.y + 3.5);
    ctx.closePath();
    ctx.fill();
    ctx.font = "bold 11px system-ui, sans-serif";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText("+X", originScr.x + axisPx + 9, originScr.y);

    ctx.beginPath();
    ctx.moveTo(originScr.x, originScr.y);
    ctx.lineTo(originScr.x, originScr.y - axisPx);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(originScr.x, originScr.y - axisPx - 6);
    ctx.lineTo(originScr.x - 3.5, originScr.y - axisPx + 3);
    ctx.lineTo(originScr.x + 3.5, originScr.y - axisPx + 3);
    ctx.closePath();
    ctx.fill();
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    ctx.fillText("+Y", originScr.x, originScr.y - axisPx - 9);

    ctx.fillStyle = "#ffffff";
    ctx.strokeStyle = "#2b3440";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(originScr.x, originScr.y, 4, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = "#2b3440";
    ctx.font = "bold 11px ui-monospace, Consolas, monospace";
    ctx.textAlign = "right";
    ctx.textBaseline = "top";
    ctx.fillText("(0, 0)", originScr.x - 7, originScr.y + 7);

    const trail = Array.isArray(appState.trail) ? appState.trail : [];
    if (trail.length >= 2) {
      ctx.beginPath();
      const firstPt = worldToScreen(Number(trail[0].x), Number(trail[0].y));
      ctx.moveTo(firstPt.x, firstPt.y);
      for (let i = 1; i < trail.length; i += 1) {
        const pt = worldToScreen(Number(trail[i].x), Number(trail[i].y));
        ctx.lineTo(pt.x, pt.y);
      }
      ctx.strokeStyle = "#1f64c8";
      ctx.lineWidth = 2.2;
      ctx.lineJoin = "round";
      ctx.lineCap = "round";
      ctx.stroke();
    }

    const towers = Array.isArray(appState.towers) ? appState.towers : [];
    const callouts = chooseTowerCalloutLayouts(towers, screenWirePolylines, originScr);

    for (const item of callouts) {
      const t = item.tower;
      const anchor = item.anchor;
      const box = item.box;
      const insList = Array.isArray(t.insulators) ? t.insulators : [];
      const hasDefect = insList.some((r) => String(r.color).toLowerCase() === "red");
      const hasWear = insList.some((r) => String(r.color).toLowerCase() === "brown");
      const towerColor = hasDefect ? "#c53030" : (hasWear ? "#a65c14" : "#1f7a4c");

      const edgePt = nearestPointOnBox(anchor.x, anchor.y, box);
      ctx.strokeStyle = "#8a95a3";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(anchor.x, anchor.y);
      ctx.lineTo(edgePt.x, edgePt.y);
      ctx.stroke();

      ctx.save();
      ctx.translate(anchor.x, anchor.y);
      ctx.fillStyle = towerColor;
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(0, -7.5);
      ctx.lineTo(7.5, 0);
      ctx.lineTo(0, 7.5);
      ctx.lineTo(-7.5, 0);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      if (t.front_yaw_deg !== null && t.front_yaw_deg !== undefined) {
        const fyRad = (Number(t.front_yaw_deg) * Math.PI) / 180;
        ctx.strokeStyle = "#1f64c8";
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(Math.cos(fyRad) * 14, -Math.sin(fyRad) * 14);
        ctx.stroke();
      }
      ctx.restore();

      drawRoundedRect(ctx, box.x + 0.5, box.y + 0.5, box.w - 1, box.h - 1, 2);
      ctx.fillStyle = "#ffffff";
      ctx.fill();
      ctx.strokeStyle = towerColor;
      ctx.lineWidth = 1;
      ctx.stroke();

      ctx.fillStyle = "#1f2630";
      ctx.font = "bold 11px ui-monospace, Consolas, monospace";
      ctx.textAlign = "left";
      ctx.textBaseline = "top";
      ctx.fillText(
        `${t.tower_id} (${fmtSigned(t.x, 2)}, ${fmtSigned(t.y, 2)})`,
        box.x + 7,
        box.y + 6
      );

      ctx.strokeStyle = "#e4e8ee";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(box.x + 6, box.y + 22);
      ctx.lineTo(box.x + box.w - 6, box.y + 22);
      ctx.stroke();

      for (let idx = 0; idx < insList.length; idx += 1) {
        const rec = insList[idx];
        const colorKey = String(rec.color || "black").toLowerCase();
        const stInfo = INSULATOR_STYLE[colorKey] || INSULATOR_STYLE.black;
        const rowY = box.y + 27 + idx * 16;

        ctx.beginPath();
        ctx.arc(box.x + 13, rowY + 6, 4.2, 0, Math.PI * 2);
        ctx.fillStyle = stInfo.fill;
        ctx.fill();
        ctx.strokeStyle = stInfo.ring;
        ctx.lineWidth = 1;
        ctx.stroke();

        ctx.fillStyle = stInfo.text;
        ctx.font = "600 11px system-ui, sans-serif";
        ctx.textAlign = "left";
        ctx.textBaseline = "top";
        ctx.fillText(`${rec.insulator_number}: ${rec.state || stInfo.label}`, box.x + 23, rowY);
      }
    }

    const pose = appState.drone_pose;
    if (pose) {
      const ds = worldToScreen(Number(pose.x), Number(pose.y));
      const yaw = Number(pose.yaw || 0);

      ctx.save();
      ctx.translate(ds.x, ds.y);
      ctx.rotate(-yaw);

      ctx.fillStyle = "rgba(31, 100, 200, 0.08)";
      ctx.beginPath();
      ctx.arc(0, 0, 16, 0, Math.PI * 2);
      ctx.fill();

      ctx.strokeStyle = "#2b3440";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(-9, -9);
      ctx.lineTo(9, 9);
      ctx.moveTo(-9, 9);
      ctx.lineTo(9, -9);
      ctx.stroke();

      ctx.fillStyle = "#ffffff";
      ctx.strokeStyle = "#1f64c8";
      ctx.lineWidth = 1.3;
      for (const [rx, ry] of [[-9, -9], [9, -9], [9, 9], [-9, 9]]) {
        ctx.beginPath();
        ctx.arc(rx, ry, 4, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      }

      ctx.fillStyle = "#1f64c8";
      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(14, 0);
      ctx.lineTo(-4, -6);
      ctx.lineTo(-1, 0);
      ctx.lineTo(-4, 6);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      ctx.restore();
    }

    const targetMeters = view.scale >= 60 ? 1 : (view.scale >= 25 ? 2 : 5);
    const barPx = targetMeters * view.scale;
    const barX = 14;
    const barY = H - 12;
    ctx.strokeStyle = "#2b3440";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(barX, barY - 4);
    ctx.lineTo(barX, barY);
    ctx.lineTo(barX + barPx, barY);
    ctx.lineTo(barX + barPx, barY - 4);
    ctx.stroke();
    ctx.fillStyle = "#2b3440";
    ctx.font = "11px ui-monospace, Consolas, monospace";
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    ctx.fillText(`${targetMeters} м`, barX + 4, barY - 3);

    ctx.restore();
  }

  async function fetchWorld() {
    try {
      const resp = await fetch("/api/world", { cache: "no-store" });
      if (!resp.ok) return;
      const data = await resp.json();
      worldData = data;
      if (!initialFitDone) {
        initialFitDone = true;
        fitLep();
      } else {
        requestRender();
      }
    } catch {
    }
  }

  function applyState(data) {
    if (!data || typeof data !== "object") return;
    const prevWorldMtime = appState.world_mtime;
    appState = data;
    updateControlsAndHeader();
    updateTableAndRawPanel();
    requestRender();

    if (
      data.world_updated ||
      (data.world_mtime && worldData.world_mtime && data.world_mtime !== prevWorldMtime && data.world_mtime !== worldData.world_mtime)
    ) {
      fetchWorld();
    }
  }

  async function fetchState() {
    try {
      const resp = await fetch("/api/state", { cache: "no-store" });
      if (!resp.ok) return;
      const data = await resp.json();
      applyState(data);
    } catch {
    }
  }

  function connectWebSocket() {
    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    const url = `${proto}//${window.location.host}/ws`;
    try {
      ws = new WebSocket(url);
    } catch {
      setWsStatus(false);
      setTimeout(connectWebSocket, wsRetryMs);
      return;
    }

    ws.onopen = () => {
      wsRetryMs = 1000;
      setWsStatus(true);
    };

    ws.onmessage = (event) => {
      try {
        const data = JSON.parse(event.data);
        applyState(data);
      } catch {
      }
    };

    ws.onclose = () => {
      setWsStatus(false);
      ws = null;
      const delay = wsRetryMs;
      wsRetryMs = Math.min(3500, Math.round(wsRetryMs * 1.4));
      setTimeout(connectWebSocket, delay);
    };

    ws.onerror = () => {
      if (ws) {
        ws.close();
      }
    };
  }

  async function sendMissionAction(endpoint) {
    actionInFlight = true;
    updateControlsAndHeader();
    try {
      const resp = await fetch(endpoint, { method: "POST" });
      let data = {};
      try {
        data = await resp.json();
      } catch {
        data = { ok: resp.ok, message: `HTTP ${resp.status}` };
      }
      showBanner(data.message || (data.ok ? "Выполнено" : "Ошибка команды"), Boolean(data.ok));
      await fetchState();
    } catch (err) {
      showBanner(`Ошибка сети: ${err}`, false);
    } finally {
      actionInFlight = false;
      updateControlsAndHeader();
    }
  }

  dom.btnStart.addEventListener("click", () => sendMissionAction("/api/mission/start"));
  dom.btnStop.addEventListener("click", () => sendMissionAction("/api/mission/stop"));
  dom.btnKill.addEventListener("click", () => sendMissionAction("/api/mission/kill"));

  dom.btnFitLep.addEventListener("click", fitLep);
  dom.btnFitField.addEventListener("click", fitField);
  dom.btnToggleAruco.addEventListener("click", () => {
    showAruco = !showAruco;
    dom.btnToggleAruco.classList.toggle("active", showAruco);
    requestRender();
  });

  dom.btnToggleJson.addEventListener("click", () => {
    const collapsed = dom.jsonBody.classList.toggle("hidden");
    dom.btnToggleJson.textContent = collapsed ? "Развернуть" : "Свернуть";
  });

  dom.btnCopyJson.addEventListener("click", async () => {
    const text = dom.rawJson.textContent || "{}";
    let copied = false;
    if (navigator.clipboard && window.isSecureContext) {
      try {
        await navigator.clipboard.writeText(text);
        copied = true;
      } catch {
        copied = false;
      }
    }
    if (!copied) {
      const ta = document.createElement("textarea");
      ta.value = text;
      ta.style.position = "fixed";
      ta.style.opacity = "0";
      document.body.appendChild(ta);
      ta.select();
      try {
        copied = document.execCommand("copy");
      } catch {
        copied = false;
      }
      document.body.removeChild(ta);
    }
    dom.btnCopyJson.textContent = copied ? "Скопировано" : "Не удалось";
    setTimeout(() => {
      dom.btnCopyJson.textContent = "Копировать";
    }, 1500);
  });

  dom.canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const rect = dom.canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const before = screenToWorld(sx, sy);

    const factor = e.deltaY < 0 ? 1.14 : 1 / 1.14;
    view.scale = Math.max(8, Math.min(300, view.scale * factor));

    const after = screenToWorld(sx, sy);
    view.centerX += before.x - after.x;
    view.centerY += before.y - after.y;
    requestRender();
  }, { passive: false });

  dom.canvas.addEventListener("pointerdown", (e) => {
    if (e.button !== 0) return;
    view.dragging = true;
    view.dragStartX = e.clientX;
    view.dragStartY = e.clientY;
    view.dragStartCenterX = view.centerX;
    view.dragStartCenterY = view.centerY;
    dom.canvas.classList.add("dragging");
    dom.canvas.setPointerCapture(e.pointerId);
  });

  dom.canvas.addEventListener("pointermove", (e) => {
    const rect = dom.canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const wpt = screenToWorld(sx, sy);
    dom.cursorCoords.textContent = `X: ${fmtSigned(wpt.x)} м, Y: ${fmtSigned(wpt.y)} м`;

    if (view.dragging) {
      const dx = e.clientX - view.dragStartX;
      const dy = e.clientY - view.dragStartY;
      view.centerX = view.dragStartCenterX - dx / view.scale;
      view.centerY = view.dragStartCenterY + dy / view.scale;
      requestRender();
    }
  });

  function stopDrag(e) {
    if (!view.dragging) return;
    view.dragging = false;
    dom.canvas.classList.remove("dragging");
    if (e && e.pointerId !== undefined && dom.canvas.hasPointerCapture(e.pointerId)) {
      dom.canvas.releasePointerCapture(e.pointerId);
    }
  }

  dom.canvas.addEventListener("pointerup", stopDrag);
  dom.canvas.addEventListener("pointercancel", stopDrag);

  const resizeObserver = new ResizeObserver((entries) => {
    for (const entry of entries) {
      const cr = entry.contentRect;
      if (cr.width > 0 && cr.height > 0) {
        view.cssW = cr.width;
        view.cssH = cr.height;
        if (!initialFitDone && worldData.markers.length > 0) {
          initialFitDone = true;
          fitLep();
        } else {
          requestRender();
        }
      }
    }
  });
  resizeObserver.observe(dom.canvasWrap);

  const initRect = dom.canvasWrap.getBoundingClientRect();
  if (initRect.width > 0 && initRect.height > 0) {
    view.cssW = initRect.width;
    view.cssH = initRect.height;
  }

  updateControlsAndHeader();
  updateTableAndRawPanel();
  fetchWorld();
  fetchState();
  connectWebSocket();

  setInterval(() => {
    if (!wsConnected) {
      fetchState();
    }
  }, 1500);
})();
