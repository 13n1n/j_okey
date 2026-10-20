/* j_okey GUI: WebSocket snapshots at 10 Hz -> canvas render loop (no re-mounts). */
"use strict";

const COLORS = { parking: "#7bd88f", target: "#ffb454", path: "#5c6370",
                 shelf: "#c678dd", recorder: "#ff6b81" };
const ROBOT_R = 0.18;

const state = {
  world: null, fleet: [], robots: {}, connections: {}, system: null,
  storage: null, console: null,
  selected: null, ws: null, lastKeySent: 0, tab: "map",
  activeTerm: "term-1", termDrafts: {}, termCount: 1,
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
    state.storage = snap.storage || null;
    state.console = snap.console || null;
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
  // node-aligned: ticks and labels land on node rows/columns, labels are
  // the grid indices used in node ids (n{row}{col}, row 0 at the top)
  const b = state.world.bounds;
  const { X, Y, s, dpr } = t;
  const xs = [...new Set(state.world.nodes.map((n) => n.x))].sort((a, z) => a - z);
  const ys = [...new Set(state.world.nodes.map((n) => n.y))].sort((a, z) => z - a);
  ctx.strokeStyle = "#3b4048";
  ctx.fillStyle = "#6b7280";
  ctx.font = `${11 * dpr}px monospace`;
  const tick = 5 * dpr;
  ctx.textAlign = "right";
  ctx.textBaseline = "middle";
  ys.forEach((y, row) => {
    const py = Y(y);
    ctx.beginPath();
    ctx.moveTo(X(b.x0) - tick, py);
    ctx.lineTo(X(b.x0), py);
    ctx.stroke();
    ctx.fillText(String(row), X(b.x0) - tick - 4 * dpr, py);
  });
  ctx.textAlign = "center";
  ctx.textBaseline = "top";
  xs.forEach((x, col) => {
    const pxx = X(x);
    ctx.beginPath();
    ctx.moveTo(pxx, Y(b.y0));
    ctx.lineTo(pxx, Y(b.y0) + tick);
    ctx.stroke();
    ctx.fillText(String(col), pxx, Y(b.y0) + tick + 4 * dpr);
  });
}

function draw() {
  requestAnimationFrame(draw);
  fit();
  const w = state.world;
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.fillStyle = "#0b0d10";
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  if (!w) {
    ctx.fillStyle = "#6b7280";
    ctx.font = `${14 * (window.devicePixelRatio || 1)}px monospace`;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("waiting for orchestrator world...",
                 canvas.width / 2, canvas.height / 2);
    return;
  }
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

  // nodes: shelves are squares with the tape count digit, recorders diamonds
  ctx.font = `${Math.max(9, s * 0.32)}px monospace`;
  ctx.textAlign = "center";
  const shelfCounts = (state.storage && state.storage.shelves) || {};
  for (const n of w.nodes) {
    ctx.fillStyle = COLORS[n.type] || COLORS.path;
    if (n.type === "shelf") {
      const half = 0.22 * s;
      ctx.fillRect(X(n.x) - half, Y(n.y) - half, 2 * half, 2 * half);
      const count = shelfCounts[n.id];
      if (count !== undefined) {  // tape count centered in the shelf square
        ctx.fillStyle = "#0b0d10";
        ctx.textBaseline = "middle";
        ctx.font = `bold ${Math.max(10, s * 0.34)}px monospace`;
        ctx.fillText(String(count), X(n.x), Y(n.y));
        ctx.font = `${Math.max(9, s * 0.32)}px monospace`;
      }
    } else if (n.type === "recorder") {
      ctx.beginPath();
      ctx.moveTo(X(n.x), Y(n.y) - 0.26 * s);
      ctx.lineTo(X(n.x) + 0.26 * s, Y(n.y));
      ctx.lineTo(X(n.x), Y(n.y) + 0.26 * s);
      ctx.lineTo(X(n.x) - 0.26 * s, Y(n.y));
      ctx.closePath();
      ctx.fill();
      const mounted = ((state.storage && state.storage.recorders) || [])
        .some(r => r.node === n.id && r.tape);
      if (mounted) {
        ctx.fillStyle = "#0b0d10";
        ctx.beginPath();
        ctx.arc(X(n.x), Y(n.y), 0.08 * s, 0, 2 * Math.PI);
        ctx.fill();
      }
    } else {
      ctx.beginPath();
      ctx.arc(X(n.x), Y(n.y), (n.type === "path" ? 0.14 : 0.2) * s, 0, 2 * Math.PI);
      ctx.fill();
    }
    if (n.type !== "path") {
      ctx.fillStyle = "#6b7280";
      ctx.textBaseline = "bottom";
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
    ctx.arc(X(r.x + 0.05 * cosT), Y(r.y + 0.05 * sinT), 0.08 * s, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = "#0b0d10"; // pupil
    ctx.beginPath();
    ctx.arc(X(r.x + 0.10 * cosT), Y(r.y + 0.10 * sinT), 0.04 * s, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = sel ? "#e5c07b" : "#abb2bf";
    ctx.fillText(name, X(r.x), Y(r.y) - 0.45 * s);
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
    $("console-pane").hidden = state.tab !== "console";
    if (state.tab === "console") switchTerm(state.activeTerm);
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
/* ---------------- console (xterm.js) ---------------- */
const terms = {};      // id -> {term, fit, div, line, histIdx, seen}
const histories = {};  // id -> [commands], session only, no persistence
let termCount = 0;

function makeTerm(id, label) {
  const div = document.createElement("div");
  div.className = "term-div";
  div.dataset.term = id;
  $("term-host").appendChild(div);
  const term = new Terminal({
    theme: { background: "#0e1013", foreground: "#abb2bf", cursor: "#e5c07b",
             selectionBackground: "#3b4048" },
    fontFamily: '"SF Mono", "Cascadia Code", Consolas, monospace',
    fontSize: 12, cursorBlink: true, scrollback: 2000, convertEol: true,
  });
  const fit = new FitAddon.FitAddon();
  term.loadAddon(fit);
  term.open(div);
  terms[id] = { term, fit, div, line: "", histIdx: -1, seen: 0 };
  histories[id] = [];
  term.onData((d) => onTermData(id, d));
  term.writeln("\x1b[38;5;179mj_okey tape console\x1b[0m - help | Up/Down = history");
  term.writeln('quoted args: write "two words" /docs/a');
  redrawLine(id);
  const btn = document.createElement("button");
  btn.className = "term-tab";
  btn.dataset.term = id;
  btn.innerHTML = `${label} <span class="dot idle"></span>`;
  btn.onclick = () => switchTerm(id);
  $("new-term").before(btn);
}

function redrawLine(id) {
  const t = terms[id];
  t.term.write(`\r\x1b[2K$ ${t.line}`);
}

function onTermData(id, data) {
  const t = terms[id];
  if (data === "\r") {                      // Enter: submit
    const cmd = t.line.trim();
    t.term.write("\r\n");
    t.line = "";
    t.histIdx = -1;
    if (cmd) {
      histories[id].push(cmd);
      if (histories[id].length > 100) histories[id].shift();
      send({ type: "console", term: id, cmd });
    } else {
      redrawLine(id);
    }
  } else if (data === "\u007f") {           // Backspace
    t.line = t.line.slice(0, -1);
    redrawLine(id);
  } else if (data === "\u001b[A") {         // history: previous
    const h = histories[id];
    if (!h.length) return;
    t.histIdx = t.histIdx < 0 ? h.length - 1 : Math.max(0, t.histIdx - 1);
    t.line = h[t.histIdx];
    redrawLine(id);
  } else if (data === "\u001b[B") {         // history: next
    const h = histories[id];
    if (t.histIdx < 0) return;
    t.histIdx += 1;
    if (t.histIdx >= h.length) { t.histIdx = -1; t.line = ""; }
    else t.line = h[t.histIdx];
    redrawLine(id);
  } else if (data === "\t") {
    // ignore tab
  } else if (data.startsWith("\u001b")) {
    // other escape sequences (arrows left/right, etc.): ignore
  } else if (data >= " ") {
    t.line += data.replace(/\r/g, "");
    redrawLine(id);
  }
}

function renderConsole() {
  if (!state.console) return;
  for (const [id, buf] of Object.entries(state.console)) {
    const t = terms[id];
    if (!t) continue;
    if (buf.lines.length < t.seen) {         // server truncated/restarted
      t.term.write("\x1b[2J\x1b[3J\x1b[H");
      t.seen = 0;
    }
    const fresh = buf.lines.slice(t.seen);
    if (fresh.length) {
      t.seen = buf.lines.length;
      t.term.write("\r\x1b[2K");           // lift the input line
      for (const l of fresh) t.term.writeln(l);
      redrawLine(id);
    }
    const dot = document.querySelector(`.term-tab[data-term="${id}"] .dot`);
    if (dot) {
      dot.className = "dot" + (buf.state === "idle" ? " idle" : "");
      dot.parentElement.title = buf.state;
    }
  }
}

function switchTerm(id) {
  state.activeTerm = id;
  document.querySelectorAll(".term-tab").forEach((b) =>
    b.classList.toggle("active", b.dataset.term === id));
  document.querySelectorAll("#term-host .term-div").forEach((d) =>
    d.classList.toggle("active", d.dataset.term === id));
  const t = terms[id];
  if (t && state.tab === "console") {
    t.fit.fit();
    t.term.focus();
  }
}

$("new-term").onclick = () => {
  if (!state.xtermOk) return;
  termCount += 1;
  makeTerm(`term-${termCount}`, `term ${termCount}`);
  switchTerm(`term-${termCount}`);
};

window.addEventListener("resize", () => {
  const t = terms[state.activeTerm];
  if (t && state.tab === "console") t.fit.fit();
});

// boot terminal; if the vendored xterm failed to load, disable the console
// tab instead of letting the crash take down the whole app
state.xtermOk = typeof Terminal !== "undefined" && typeof FitAddon !== "undefined";
if (state.xtermOk) {
  makeTerm("term-1", "term 1");
  switchTerm("term-1");
} else {
  const btn = document.querySelector('#tabs button[data-tab="console"]');
  btn.disabled = true;
  btn.title = "terminal library failed to load";
  console.warn("xterm.js vendor missing: console disabled");
}

/* ---------------- fleet sidebar extras ---------------- */
function renderStorageInfo() {
  const info = state.storage;
  $("queue-count").textContent = info ? (info.queue || 0) : "0";
  const queueMode = info ? !info.storage_mode : true;
  $("events-row").style.display = queueMode ? "flex" : "none";
  const consoleBtn = document.querySelector('#tabs button[data-tab="console"]');
  const storageMode = !!(info && info.storage_mode);
  consoleBtn.disabled = !storageMode || !state.xtermOk;
  consoleBtn.title = !state.xtermOk ? "terminal library failed to load"
    : storageMode ? "" : "no tape hardware on this map";
  if (!storageMode && state.tab === "console") {
    document.querySelector('#tabs button[data-tab="map"]').click();
  }
  if (info) {
    const btn = $("toggle-events");
    btn.textContent = info.events_paused ? "play events" : "pause events";
    btn.classList.toggle("primary", !!info.events_paused);
  }
  const sel = $("map-select");
  const maps = (info && info.maps) || [];
  const current = info && info.map;
  if (maps.length && sel.dataset.built !== maps.join(",")) {
    sel.dataset.built = maps.join(",");
    sel.innerHTML = "";
    for (const m of maps) {
      const opt = document.createElement("option");
      opt.value = m;
      opt.textContent = m;
      sel.appendChild(opt);
    }
  }
  if (current && sel.value !== current && !sel.dataset.dirty) sel.value = current;
}

$("spawn-event").onclick = () => send({ type: "spawnEvent" });
$("toggle-events").onclick = () => send({ type: "toggleEvents" });
$("map-select").onchange = () => {
  const m = $("map-select").value;
  if (m && confirm(`Switching to "${m}" wipes all robots and files. Continue?`)) {
    $("map-select").dataset.dirty = "1";
    send({ type: "changeMap", map: m });
    setTimeout(() => delete $("map-select").dataset.dirty, 3000);
  }
};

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
  if (ev.target.closest("textarea, input, select")) return;  // console typing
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
setInterval(() => { renderPanel(); renderSystem(); renderConsole(); renderStorageInfo(); }, 200);
requestAnimationFrame(draw);
connect();
