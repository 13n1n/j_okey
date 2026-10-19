/* j_okey GUI: WebSocket snapshots at 10 Hz -> canvas render loop (no re-mounts). */
"use strict";

const COLORS = { parking: "#7bd88f", target: "#ffb454", path: "#5c6370" };
const ROBOT_R = 0.35;

const state = {
  world: null, fleet: [], robots: {}, connections: {}, system: null,
  selected: null, ws: null, lastKeySent: 0, tab: "map",
};

const $ = (id) => document.getElementById(id);
const canvas = $("map"), ctx = canvas.getContext("2d");

/* ---------------- websocket ---------------- */
function connect() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const ws = new WebSocket(`${proto}://${location.host}/ws`);
  state.ws = ws;
  ws.onopen = () => $("conn-badge").className = "badge on", $("conn-badge").textContent = "live";
  ws.onclose = () => {
    $("conn-badge").className = "badge off", $("conn-badge").textContent = "reconnecting...";
    setTimeout(connect, 1000);
  };
  ws.onmessage = (ev) => {
    const snap = JSON.parse(ev.data);
    if (snap.world) state.world = snap.world;
    state.fleet = snap.fleet || [];
    state.robots = {};
    for (const r of snap.robots || []) state.robots[r.name] = r;
    state.connections = snap.connections || {};
    state.system = snap.system || null;
  };
}

function send(cmd) {
  if (state.ws && state.ws.readyState === 1) state.ws.send(JSON.stringify(cmd));
}

/* ---------------- canvas ---------------- */
const PAD = { left: 46, bottom: 32, top: 16, right: 16 }; // px (CSS), room for axes

function fit() {
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  if (canvas.width !== rect.width * dpr || canvas.height !== rect.height * dpr) {
    canvas.width = rect.width * dpr;
    canvas.height = rect.height * dpr;
  }
}

function transform() {
  const w = state.world, b = w.bounds;
  const dpr = window.devicePixelRatio || 1;
  const cw = canvas.width, ch = canvas.height;
  const px = (v) => v * dpr;
  const s = Math.min(
    (cw - px(PAD.left) - px(PAD.right)) / (b.x1 - b.x0),
    (ch - px(PAD.top) - px(PAD.bottom)) / (b.y1 - b.y0));
  const freeX = cw - px(PAD.left) - px(PAD.right) - (b.x1 - b.x0) * s;
  const freeY = ch - px(PAD.top) - px(PAD.bottom) - (b.y1 - b.y0) * s;
  return {
    s,
    X: (x) => px(PAD.left) + freeX / 2 + (x - b.x0) * s,
    Y: (y) => px(PAD.top) + freeY / 2 + (y - b.y0) * s,
    dpr,
  };
}

function drawAxes(t) {
  const b = state.world.bounds;
  const { X, Y, s, dpr } = t;
  ctx.strokeStyle = "#3b4048";
  ctx.fillStyle = "#6b7280";
  ctx.font = `${11 * dpr}px monospace`;
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  const tick = 5 * dpr;
  for (let y = Math.ceil(b.y0); y <= b.y1; y++) {
    const py = Y(y);
    ctx.beginPath();
    ctx.moveTo(X(b.x0) - tick, py);
    ctx.lineTo(X(b.x0), py);
    ctx.stroke();
    if (y % 2 === 0) ctx.fillText(String(y), X(b.x0) - tick - 4 * dpr, py);
  }
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  for (let x = Math.ceil(b.x0); x <= b.x1; x++) {
    const pxx = X(x);
    ctx.beginPath();
    ctx.moveTo(pxx, Y(b.y0));
    ctx.lineTo(pxx, Y(b.y0) + tick);
    ctx.stroke();
    if (x % 2 === 0) ctx.fillText(String(x), pxx, Y(b.y0) + tick + 4 * dpr);
  }
}

function draw() {
  requestAnimationFrame(draw);
  fit();
  const w = state.world;
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.fillStyle = "#0b0d10";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  if (!w) return;
  const b = w.bounds;
  const t = transform();
  const { X, Y, s } = t;

  // walls + coordinate axes
  ctx.strokeStyle = "#e06c75";
  ctx.lineWidth = 3;
  ctx.strokeRect(X(b.x0), Y(b.y0), (b.x1 - b.x0) * s, (b.y1 - b.y0) * s);
  drawAxes(t);

  // edges
  const nodes = {};
  for (const n of w.nodes) nodes[n.id] = n;
  ctx.strokeStyle = "#3b4048";
  ctx.lineWidth = Math.max(1.5, s * 0.06);
  ctx.beginPath();
  for (const [a, c] of w.edges) {
    ctx.moveTo(X(nodes[a].x), Y(nodes[a].y));
    ctx.lineTo(X(nodes[c].x), Y(nodes[c].y));
  }
  ctx.stroke();

  // nodes
  ctx.font = `${Math.max(9, s * 0.32)}px monospace`;
  ctx.textAlign = "center";
  for (const n of w.nodes) {
    ctx.fillStyle = COLORS[n.type] || COLORS.path;
    ctx.beginPath();
    ctx.arc(X(n.x), Y(n.y), (n.type === "path" ? 0.14 : 0.2) * s, 0, 2 * Math.PI);
    ctx.fill();
    if (n.type !== "path") {
      ctx.fillStyle = "#6b7280";
      ctx.fillText(n.id, X(n.x), Y(n.y) - 0.35 * s);
    }
  }

  // robots: eyeball = light sclera + dark pupil inside the body circle,
  // both offset toward heading (pupil shows where the robot "looks")
  for (const [name, r] of Object.entries(state.robots)) {
    const sel = name === state.selected;
    const online = state.connections[name] !== "OFFLINE";
    const cosT = Math.cos(r.theta), sinT = Math.sin(r.theta);
    ctx.globalAlpha = online ? 1 : 0.4;
    ctx.fillStyle = sel ? "#e5c07b" : "#61afef";
    ctx.beginPath();
    ctx.arc(X(r.x), Y(r.y), ROBOT_R * s, 0, 2 * Math.PI);
    ctx.fill();
    if (sel) {
      ctx.strokeStyle = "#e5c07b";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(X(r.x), Y(r.y), (ROBOT_R + 0.16) * s, 0, 2 * Math.PI);
      ctx.stroke();
    }
    ctx.fillStyle = "#f5f6f8"; // sclera
    ctx.beginPath();
    ctx.arc(X(r.x + 0.10 * cosT), Y(r.y + 0.10 * sinT), 0.16 * s, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = "#0b0d10"; // pupil
    ctx.beginPath();
    ctx.arc(X(r.x + 0.19 * cosT), Y(r.y + 0.19 * sinT), 0.07 * s, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = sel ? "#e5c07b" : "#abb2bf";
    ctx.fillText(name, X(r.x), Y(r.y) - 0.75 * s);
    ctx.globalAlpha = 1;
  }
}

canvas.addEventListener("click", (ev) => {
  if (!state.world) return;
  const rect = canvas.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  const px = (ev.clientX - rect.left) * dpr;
  const py = (ev.clientY - rect.top) * dpr;
  const { X, Y, s } = transform();
  let best = null, bestD = 1e9;
  for (const [name, r] of Object.entries(state.robots)) {
    const d = (X(r.x) - px) ** 2 + (Y(r.y) - py) ** 2;
    if (d < bestD) { bestD = d; best = name; }
  }
  select(bestD < (ROBOT_R * s * 4) ** 2 ? best : null);
});

/* ---------------- tabs ---------------- */
document.querySelectorAll("#tabs button").forEach((btn) => {
  btn.onclick = () => {
    state.tab = btn.dataset.tab;
    document.querySelectorAll("#tabs button").forEach((b) => b.classList.toggle("active", b === btn));
    $("map-pane").hidden = state.tab !== "map";
    $("system-pane").hidden = state.tab !== "system";
  };
});

/* ---------------- system tab ---------------- */
function fmtUptime(s) {
  if (s === null || s === undefined) return "-";
  if (s < 60) return `${s}s`;
  if (s < 3600) return `${Math.floor(s / 60)}m ${s % 60}s`;
  return `${Math.floor(s / 3600)}h ${Math.floor((s % 3600) / 60)}m`;
}

function renderSystem() {
  if (state.tab !== "system" || !state.system) return;
  const tbody = $("system-table").tBodies[0];
  const rows = state.system.containers || [];
  const names = rows.map((r) => r.name);
  for (const row of [...tbody.rows]) {
    if (!names.includes(row.dataset.name)) row.remove();
  }
  for (const r of rows) {
    let row = [...tbody.rows].find((x) => x.dataset.name === r.name);
    if (!row) {
      row = tbody.insertRow();
      row.dataset.name = r.name;
      for (let i = 0; i < 8; i++) row.insertCell();
    }
    const cells = row.cells;
    cells[0].textContent = r.name;
    cells[1].textContent = r.pod || "-";
    cells[2].textContent = r.state;
    cells[2].className = `state-${r.state}`;
    cells[3].textContent = fmtUptime(r.uptime_s);
    if (r.cpu_pct === null || r.cpu_pct === undefined) {
      cells[4].textContent = "-";
    } else {
      const pct = Math.min(100, r.cpu_pct);
      cells[4].innerHTML = `<span class="cpu-bar"><i style="width:${pct}%"></i></span>${r.cpu_pct.toFixed ? r.cpu_pct.toFixed(1) : r.cpu_pct}%`;
    }
    if (r.mem_mb === null || r.mem_mb === undefined) {
      cells[5].textContent = "-";
    } else {
      const limit = r.limits === "unlimited" ? "" : ` / 128 MB`;
      cells[5].textContent = `${r.mem_mb} MB${limit}`;
    }
    cells[6].textContent = r.limits;
    cells[7].textContent = r.image;
  }
}

/* ---------------- side panel ---------------- */
function select(name) {
  state.selected = name;
  $("fleet-view").hidden = !!name;
  $("inspector").hidden = !name;
  renderPanel();
}

function fleetByName(name) {
  return state.fleet.find((r) => r.name === name) || {};
}

function renderPanel() {
  const info = $("info");
  const online = Object.values(state.connections).filter((v) => v === "ONLINE").length;
  info.textContent = state.world
    ? `map: ${state.world.map} | robots: ${Object.keys(state.robots).length} | online: ${online}/${Object.keys(state.connections).length}`
    : "waiting for orchestrator world...";

  const tbody = $("fleet-table").tBodies[0];
  const names = Object.keys(state.robots).sort();
  const have = new Set([...tbody.rows].map((r) => r.dataset.name));
  for (const row of [...tbody.rows]) {
    if (!names.includes(row.dataset.name)) row.remove();
  }
  for (const n of names) {
    if (!have.has(n)) {
      const row = tbody.insertRow();
      row.dataset.name = n;
      row.onclick = () => select(n);
      for (let i = 0; i < 5; i++) row.insertCell();
    }
  }
  [...tbody.rows].forEach((row) => {
    const n = row.dataset.name;
    const f = fleetByName(n);
    const cells = row.cells;
    cells[0].textContent = n;
    cells[1].textContent = f.status || "?";
    cells[2].textContent = f.orderId || "-";
    cells[3].textContent = f.goal || "-";
    cells[4].textContent = (f.errors || []).join(",") || "-";
    row.className = (n === state.selected ? "selected " : "") +
      (state.connections[n] === "OFFLINE" ? "offline" : "");
  });

  if (!state.selected) return;
  const r = state.robots[state.selected];
  if (!r) { select(null); return; }
  const f = fleetByName(state.selected);
  $("insp-name").textContent = state.selected;
  $("insp-status").textContent = f.status || "?";
  $("insp-mode").textContent = r.mode || "?";
  $("insp-pos").textContent = `(${r.x.toFixed(2)}, ${r.y.toFixed(2)})`;
  $("insp-order").textContent = r.orderId || "-";
  $("insp-errors").textContent = r.errors.join(", ");
}

/* ---------------- controls ---------------- */
document.querySelectorAll(".pad button").forEach((btn) => {
  const dir = btn.dataset.dir;
  const fire = () => {
    if (state.selected) send({ type: "manualDrive", name: state.selected, direction: dir });
    btn.classList.add("active");
    setTimeout(() => btn.classList.remove("active"), 200);
  };
  btn.addEventListener("mousedown", fire);
});

const KEYMAP = { w: "forward", s: "backward", a: "left", d: "right" };
window.addEventListener("keydown", (ev) => {
  if (ev.repeat && Date.now() - state.lastKeySent < 300) return;
  const dir = KEYMAP[ev.key.toLowerCase()];
  if (!dir || !state.selected) return;
  ev.preventDefault();
  state.lastKeySent = Date.now();
  send({ type: "manualDrive", name: state.selected, direction: dir });
});

$("add-robot").onclick = () => send({ type: "addRobot" });
$("act-stop").onclick = () => send({ type: "stop", name: state.selected });
$("act-resume").onclick = () => send({ type: "resume", name: state.selected });
$("act-fault").onclick = () => send({ type: "injectFault", name: state.selected });
$("act-clear").onclick = () => send({ type: "clearFault", name: state.selected });
$("act-remove").onclick = () => {
  $("rm-name").textContent = state.selected;
  $("remove-confirm").hidden = false;
};
$("rm-yes").onclick = () => {
  send({ type: "removeRobot", name: state.selected });
  $("remove-confirm").hidden = true;
  select(null);
};
$("rm-no").onclick = () => { $("remove-confirm").hidden = true; };

/* ---------------- boot ---------------- */
setInterval(() => { renderPanel(); renderSystem(); }, 200);
requestAnimationFrame(draw);
connect();
