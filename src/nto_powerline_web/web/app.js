(() => {
  const canvas = document.getElementById("map-canvas");
  const ctx = canvas.getContext("2d");

  const btnStart = document.getElementById("btn-start");
  const btnStop = document.getElementById("btn-stop");
  const btnKill = document.getElementById("btn-kill");
  const feedbackEl = document.getElementById("command-feedback");

  const statusEl = document.getElementById("mission-status");
  const phaseEl = document.getElementById("mission-phase");
  const flightTimerEl = document.getElementById("flight-timer");
  const towersCountEl = document.getElementById("towers-count");
  const insulatorsCountEl = document.getElementById("insulators-count");
  const tbodyEl = document.getElementById("insulators-tbody");
  const rawJsonEl = document.getElementById("raw-insulators-json");
  const debugImgEl = document.getElementById("debug-cam-img");
  const camPlaceholderEl = document.getElementById("cam-placeholder");

  let mapConfig = { markers: [] };
  let startPending = false;
  let haltPending = false;
  let liveState = {
    mission: { status: "idle", phase: "Ожидание", running: false },
    insulators_payload: { frame_id: "aruco_map", insulators: [], towers: [] },
    drone_pose: null,
    route: [],
  };

  const COLOR_HEX = {
    black: "#202228",
    brown: "#b55a24",
    red: "#e22b2b",
  };
  const INSULATOR_OFFSETS = {
    1: [0.58, -0.22],
    2: [-0.58, -0.22],
    3: [-0.58, 0.22],
    4: [0.58, 0.22],
  };

  // World aruco_map bounds: markers 0..13 plus margins [-0.6, 13.8]
  const WORLD_MIN = -0.8;
  const WORLD_MAX = 13.8;
  const PAD = 42;

  function worldToCanvas(wx, wy) {
    const span = WORLD_MAX - WORLD_MIN;
    const usable = canvas.width - 2 * PAD;
    const cx = PAD + ((wx - WORLD_MIN) / span) * usable;
    const cy = canvas.height - PAD - ((wy - WORLD_MIN) / span) * usable;
    return [cx, cy];
  }

  function insulatorOnMap(tower, number) {
    const [x, y] = INSULATOR_OFFSETS[number] || [0, 0.35];
    const c = Math.cos(tower.yaw || 0);
    const s = Math.sin(tower.yaw || 0);
    return worldToCanvas(tower.x + x * c - y * s, tower.y + x * s + y * c);
  }

  function drawWires(towers) {
    // With fewer than three detected towers, their adjacency is ambiguous.
    if (towers.length !== 3) return;
    const xs = towers.map((tower) => tower.x);
    const ys = towers.map((tower) => tower.y);
    const axis = Math.max(...xs) - Math.min(...xs) >= Math.max(...ys) - Math.min(...ys) ? "x" : "y";
    towers.sort((a, b) => a[axis] - b[axis]);

    ctx.strokeStyle = "rgba(229, 170, 82, 0.82)";
    ctx.lineWidth = 2.2;
    ctx.setLineDash([6, 3]);
    ctx.beginPath();
    for (let i = 1; i < towers.length; i += 1) {
      const from = towers[i - 1];
      const to = towers[i];
      for (const { number } of from.items) {
        if (to.items.some((insulator) => insulator.number === number)) {
          ctx.moveTo(...insulatorOnMap(from, number));
          ctx.lineTo(...insulatorOnMap(to, number));
        }
      }
    }
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawMap() {
    const W = canvas.width;
    const H = canvas.height;
    ctx.clearRect(0, 0, W, H);

    // Royal sapphire & gold parchment map background
    const grad = ctx.createRadialGradient(W / 2, H / 2, 40, W / 2, H / 2, W * 0.68);
    grad.addColorStop(0, "#122952");
    grad.addColorStop(0.65, "#0a1732");
    grad.addColorStop(1, "#050c1b");
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, W, H);

    // Subtle astrolabe concentric rings
    ctx.strokeStyle = "rgba(215, 172, 57, 0.10)";
    ctx.lineWidth = 1.2;
    for (const r of [140, 260, 380]) {
      ctx.beginPath();
      ctx.arc(W / 2, H / 2, r, 0, Math.PI * 2);
      ctx.stroke();
    }

    // Coordinate grid every 1 meter
    ctx.lineWidth = 1;
    for (let m = 0; m <= 13; m += 1) {
      const [x1, y1] = worldToCanvas(m, WORLD_MIN);
      const [x2, y2] = worldToCanvas(m, WORLD_MAX);
      ctx.strokeStyle = m === 0 ? "rgba(212, 175, 55, 0.65)" : "rgba(212, 175, 55, 0.14)";
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();

      const [hx1, hy1] = worldToCanvas(WORLD_MIN, m);
      const [hx2, hy2] = worldToCanvas(WORLD_MAX, m);
      ctx.beginPath();
      ctx.moveTo(hx1, hy1);
      ctx.lineTo(hx2, hy2);
      ctx.stroke();

      ctx.fillStyle = "rgba(244, 230, 196, 0.55)";
      ctx.font = "11px Georgia, serif";
      ctx.fillText(String(m), x1 - 4, H - PAD + 16);
      ctx.fillText(String(m), PAD - 22, hy1 + 4);
    }

    // ArUco markers
    const pxPerMeter = (W - 2 * PAD) / (WORLD_MAX - WORLD_MIN);
    for (const marker of mapConfig.markers) {
      const [mx, my] = worldToCanvas(marker.x, marker.y);
      const half = (marker.size * pxPerMeter) / 2;
      ctx.fillStyle = "rgba(244, 230, 196, 0.08)";
      ctx.strokeStyle = "rgba(212, 175, 55, 0.25)";
      ctx.lineWidth = 1;
      ctx.fillRect(mx - half, my - half, half * 2, half * 2);
      ctx.strokeRect(mx - half, my - half, half * 2, half * 2);
    }

    // Origin (0,0) compass rose
    const [ox, oy] = worldToCanvas(0, 0);
    ctx.strokeStyle = "#f8e59b";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(ox, oy, 10, 0, Math.PI * 2);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(ox + 28, oy);
    ctx.moveTo(ox, oy);
    ctx.lineTo(ox, oy - 28);
    ctx.stroke();
    ctx.fillStyle = "#f8e59b";
    ctx.font = "bold 11px Georgia, serif";
    ctx.fillText("(0,0)", ox - 16, oy + 22);
    ctx.fillText("+X", ox + 30, oy + 4);
    ctx.fillText("+Y", ox - 8, oy - 32);

    // Planned / flown route
    if (liveState.route && liveState.route.length > 1) {
      ctx.strokeStyle = "rgba(116, 214, 198, 0.55)";
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      liveState.route.forEach((pt, idx) => {
        const [rx, ry] = worldToCanvas(pt.x, pt.y);
        if (idx === 0) ctx.moveTo(rx, ry);
        else ctx.lineTo(rx, ry);
      });
      ctx.stroke();
    }

    // Group /insulators records by tower_id
    const insulators = (liveState.insulators_payload && liveState.insulators_payload.insulators) || [];
    const byTower = new Map();
    for (const rec of insulators) {
      if (!byTower.has(rec.tower_id)) {
        byTower.set(rec.tower_id, { x: rec.x, y: rec.y, items: [] });
      }
      const entry = byTower.get(rec.tower_id);
      entry.x = rec.x;
      entry.y = rec.y;
      entry.items.push(rec);
    }

    // Also show detected towers even before insulators finish
    const summaryTowers = (liveState.insulators_payload && liveState.insulators_payload.towers) || [];
    for (const tw of summaryTowers) {
      if (!byTower.has(tw.tower_id)) {
        byTower.set(tw.tower_id, { x: tw.x, y: tw.y, yaw: tw.yaw || 0, items: [] });
      } else {
        byTower.get(tw.tower_id).yaw = tw.yaw || 0;
      }
    }

    drawWires([...byTower.values()]);

    // Render discovered towers + 4 insulators with number, color & state
    for (const [towerId, info] of byTower.entries()) {
      const [tx, ty] = worldToCanvas(info.x, info.y);
      const yaw = info.yaw || 0;
      const cosY = Math.cos(yaw);
      const sinY = Math.sin(yaw);

      // Draw rotated crossarm axis & blue front-plate indicator
      const [armRx, armRy] = worldToCanvas(info.x + 0.6 * cosY, info.y + 0.6 * sinY);
      const [armLx, armLy] = worldToCanvas(info.x - 0.6 * cosY, info.y - 0.6 * sinY);
      ctx.strokeStyle = "#f8e59b";
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(armLx, armLy);
      ctx.lineTo(armRx, armRy);
      ctx.stroke();

      // Ornate gilt tower halo
      ctx.fillStyle = "rgba(212, 175, 55, 0.22)";
      ctx.strokeStyle = "#f8e59b";
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.arc(tx, ty, 10, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      // Blue plate tick on local -Y = (sin(yaw), -cos(yaw))
      const [pxPlate, pyPlate] = worldToCanvas(info.x + 0.28 * sinY, info.y - 0.28 * cosY);
      ctx.fillStyle = "#38bdf8";
      ctx.beginPath();
      ctx.arc(pxPlate, pyPlate, 4, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = "#fff0b8";
      ctx.font = "bold 11px Georgia, serif";
      ctx.fillText(`${towerId} (${info.x.toFixed(2)}, ${info.y.toFixed(2)})`, tx - 44, ty - 24);

      const SHORT_STATE = {
        "Исправен": "Исп",
        "Износ": "Изн",
        "Дефект": "Деф",
      };
      for (const rec of info.items.sort((a, b) => a.number - b.number)) {
        const [ix, iy] = insulatorOnMap(info, rec.number);

        ctx.fillStyle = COLOR_HEX[rec.color] || "#777";
        ctx.strokeStyle = "#f8e59b";
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(ix, iy, 8, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = "#fff";
        ctx.font = "bold 9px sans-serif";
        ctx.fillText(String(rec.number), ix - 2.5, iy + 3);

        ctx.fillStyle = "#f4e6c4";
        ctx.font = "9px Georgia, serif";
        const shortTxt = SHORT_STATE[rec.state] || rec.state;
        const labelX = ix >= tx ? ix + 10 : ix - 34;
        ctx.fillText(`${rec.number}:${shortTxt}`, labelX, iy + 3);
      }
    }

    // Drone marker
    if (liveState.drone_pose) {
      const d = liveState.drone_pose;
      const [dx, dy] = worldToCanvas(d.x, d.y);
      ctx.save();
      ctx.translate(dx, dy);
      ctx.rotate(-d.yaw);
      ctx.fillStyle = "#4fe3c1";
      ctx.strokeStyle = "#0b241f";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(13, 0);
      ctx.lineTo(-9, -8);
      ctx.lineTo(-4, 0);
      ctx.lineTo(-9, 8);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      ctx.fillStyle = "#7cf0d7";
      ctx.font = "11px monospace";
      ctx.fillText(`UAV (${d.x.toFixed(2)}, ${d.y.toFixed(2)}, z=${d.z.toFixed(2)})`, dx + 14, dy + 4);
    }
  }

  function formatDuration(seconds) {
    const total = Math.max(0, Math.floor(Number(seconds) || 0));
    const mins = Math.floor(total / 60);
    const secs = total % 60;
    return `${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}`;
  }

  function renderRegistry() {
    const mission = liveState.mission || {};
    statusEl.textContent = String(mission.status || "idle").toUpperCase();
    phaseEl.textContent = mission.phase || "Ожидание";
    if (flightTimerEl) {
      flightTimerEl.textContent = formatDuration(mission.elapsed_s);
    }

    const payload = liveState.insulators_payload || { insulators: [], towers: [] };
    const records = payload.insulators || [];
    const uniqueTowers = new Set(records.map((r) => r.tower_id));
    const towerCount = Math.max(uniqueTowers.size, (payload.towers || []).length);

    towersCountEl.textContent = `${towerCount} / 3`;
    insulatorsCountEl.textContent = `${records.length} / 12`;

    const controlsLocked = haltPending || Boolean(mission.controls_locked);
    btnStart.disabled = controlsLocked || startPending || Boolean(mission.running) || mission.can_start === false;
    btnStop.disabled = controlsLocked;
    btnKill.disabled = controlsLocked;

    if (!records.length) {
      tbodyEl.innerHTML = '<tr><td colspan="5" class="empty-row">Пока нет записей в топике /insulators</td></tr>';
    } else {
      tbodyEl.innerHTML = records
        .map((rec) => {
          const badgeCls = `state-${rec.color}`;
          const gemCls = `gem-${rec.color}`;
          return `
            <tr>
              <td><strong>${rec.tower_id}</strong></td>
              <td>(${Number(rec.x).toFixed(2)}, ${Number(rec.y).toFixed(2)})</td>
              <td><strong>#${rec.number}</strong></td>
              <td><span class="gem ${gemCls}"></span> ${rec.color}</td>
              <td><span class="state-badge ${badgeCls}">${rec.state}</span></td>
            </tr>
          `;
        })
        .join("");
    }

    rawJsonEl.textContent = JSON.stringify(payload, null, 2);
  }

  async function sendCommand(endpoint, label) {
    feedbackEl.textContent = `Отправка повеления «${label}»...`;
    try {
      const resp = await fetch(endpoint, { method: "POST" });
      const data = await resp.json();
      feedbackEl.textContent = `${label}: ${data.message}`;
      return data.success === true;
    } catch (err) {
      feedbackEl.textContent = `Ошибка команды «${label}»: ${err}`;
      return false;
    }
  }

  btnStart.addEventListener("click", async () => {
    startPending = true;
    btnStart.disabled = true;
    try {
      await sendCommand("/api/command/start", "Старт");
    } finally {
      startPending = false;
      renderRegistry();
    }
  });
  async function haltMission(endpoint, label) {
    haltPending = true;
    renderRegistry();
    try {
      if (await sendCommand(endpoint, label)) liveState.mission.controls_locked = true;
    } finally {
      haltPending = false;
      renderRegistry();
    }
  }

  btnStop.addEventListener("click", () => haltMission("/api/command/stop", "Стоп"));
  btnKill.addEventListener("click", () => haltMission("/api/command/kill", "Kill Switch"));

  async function init() {
    try {
      const cfgResp = await fetch("/api/map_config");
      mapConfig = await cfgResp.json();
    } catch (_) {
      /* keep empty fallback */
    }
    drawMap();

    const evtSource = new EventSource("/api/events");
    evtSource.onmessage = (evt) => {
      try {
        liveState = JSON.parse(evt.data);
        renderRegistry();
        drawMap();
      } catch (_) {
        /* ignore malformed packet */
      }
    };

    // Refresh debug camera snapshot ~4 times/sec
    setInterval(() => {
      const url = `/api/debug_image.jpg?t=${Date.now()}`;
      const probe = new Image();
      probe.onload = () => {
        debugImgEl.src = url;
        debugImgEl.style.display = "block";
        camPlaceholderEl.style.display = "none";
      };
      probe.src = url;
    }, 250);
  }

  init();
})();
