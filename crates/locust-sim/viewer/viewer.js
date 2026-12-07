// The page of `locust-sim view`. It polls the simulator for frames, keeps
// them all (so the run can be scrubbed), and draws the one being looked at.

// Frame layout; `view.rs` writes the same offsets.
const REPLY_HEADER = 32;
const FRAME_HEADER = 40;
const ROBOT_RECORD = 44;
const HALTED = 1, RADIO_OFF = 2, BUMPED = 4, SLIPPING = 8;
const TRAIL_TICKS = 1500;

const $ = (id) => document.getElementById(id);
const canvas = $("floor");
const ctx = canvas.getContext("2d");

let info = null;          // the scenario, from /info
let generation = 0;       // which run the frames belong to
let frames = [];          // DataView per tick, oldest first
let first = 0;            // tick of frames[0]
let view = 0;             // tick on screen
let follow = true;        // stay on the newest tick as frames arrive
let server = { paused: false, speed: 1, rate: 0 };
let offline = false;
let selected = null;      // robot id
let hovered = null;
let state = null;         // fleet totals and the selected robot, from /state
let camera = { scale: 20, x: 0, y: 0 };
let dirty = true;
let css = {};

const head = () => first + frames.length - 1;
const frameAt = (tick) => frames[Math.min(Math.max(tick, first), head()) - first];

function robotAt(frame, id) {
  const o = FRAME_HEADER + id * ROBOT_RECORD;
  return {
    id,
    x: frame.getFloat32(o, true),
    y: frame.getFloat32(o + 4, true),
    theta: frame.getFloat32(o + 8, true),
    speed: frame.getFloat32(o + 12, true),
    goalX: frame.getFloat32(o + 16, true),
    goalY: frame.getFloat32(o + 20, true),
    cmdLeft: frame.getInt16(o + 24, true),
    cmdRight: frame.getInt16(o + 26, true),
    load: frame.getUint16(o + 28, true),
    modes: frame.getUint16(o + 30, true),
    task: frame.getUint32(o + 32, true),
    bumps: frame.getUint32(o + 36, true),
    flags: frame.getUint8(o + 40),
  };
}

function totals(frame) {
  const u = (o) => frame.getUint32(o, true);
  return {
    tick: u(0), halted: u(4),
    hash: u(12).toString(16).padStart(8, "0") + u(8).toString(16).padStart(8, "0"),
    tasks: u(16), faults: u(20), delivered: u(24), missed: u(28), sent: u(32), lost: u(36),
  };
}

const sensorModes = (modes) => info.sources.map((name, i) => ({ name, mode: ["ok", "frozen", "off"][(modes >> (2 * i)) & 3] }));

// --- talking to the simulator ----------------------------------------------

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

async function control(query) {
  const reply = await fetch(`/control?${query}`, { method: "POST" });
  if (!reply.ok) notice(await reply.text());
  return reply.ok;
}

function notice(text) {
  const box = $("notice");
  box.textContent = text;
  box.hidden = false;
  clearTimeout(notice.timer);
  notice.timer = setTimeout(() => (box.hidden = true), 6000);
}

async function loadInfo(newGeneration) {
  info = await (await fetch("/info")).json();
  generation = newGeneration;
  frames = [];
  first = 0;
  view = 0;
  follow = true;
  selected = null;
  state = null;
  const pick = $("scenario");
  pick.replaceChildren(...info.scenarios.map((name) => new Option(name, name, false, name === info.scenario)));
  $("goals").checked = info.robots <= 100;
  document.title = `${info.scenario} · locust`;
  fit();
}

async function pollFrames() {
  for (;;) {
    let more = false;
    try {
      const after = frames.length ? head() : -1;
      const reply = new DataView(await (await fetch(`/frames?gen=${generation}&after=${after}`)).arrayBuffer());
      const u = (o) => reply.getUint32(o, true);
      const [gen, robots, serverFirst, , count] = [u(0), u(4), u(8), u(12), u(16)];
      if (gen !== generation) {
        await loadInfo(gen);
        continue;
      }
      server = { paused: u(20) === 1, speed: reply.getFloat32(24, true), rate: reply.getFloat32(28, true) };
      const size = FRAME_HEADER + robots * ROBOT_RECORD;
      // The simulator has dropped ticks we were still waiting for.
      if (count && frames.length && reply.getUint32(REPLY_HEADER, true) !== head() + 1) frames = [];
      for (let i = 0; i < count; i++) {
        const frame = new DataView(reply.buffer, REPLY_HEADER + i * size, size);
        if (!frames.length) first = frame.getUint32(0, true);
        frames.push(frame);
      }
      // Forget what the simulator has forgotten, a batch at a time.
      if (serverFirst - first > 2000) {
        frames.splice(0, serverFirst - first);
        first = serverFirst;
      }
      if (follow) view = head();
      view = Math.min(Math.max(view, first), head());
      more = count > 0 && REPLY_HEADER + count * size >= (3 << 20);
      offline = false;
      dirty = true;
    } catch {
      offline = true;
      dirty = true;
      await sleep(1000);
    }
    if (!more) await sleep(30);
  }
}

async function pollState() {
  for (;;) {
    if (info && !offline && !document.hidden) {
      try {
        const asked = selected;
        const next = await (await fetch(`/state${asked === null ? "" : `?robot=${asked}`}`)).json();
        if (asked === selected && next.scenario === info.scenario) {
          state = next;
          dirty = true;
        }
      } catch { /* the frame poll reports a lost connection */ }
    }
    await sleep(300);
  }
}

// --- playback ----------------------------------------------------------------

// Looking at an earlier tick stops the simulation, so that "play" always
// continues from the newest tick and nothing runs on unseen.
function seek(tick) {
  view = Math.min(Math.max(tick, first), head());
  follow = view === head();
  if (!follow && !server.paused) control("paused=1");
  dirty = true;
}

function togglePlay() {
  if (server.paused) {
    follow = true;
    view = head();
    control("paused=0");
  } else {
    control("paused=1");
  }
}

function step(n) {
  if (n < 0) return seek(view + n);
  if (view < head()) return seek(view + n);
  follow = true;
  control(`paused=1&step=${n}`);
}

function select(id) {
  selected = id;
  if (state) state.robot = null;
  dirty = true;
}

// --- drawing -----------------------------------------------------------------

const sx = (x) => camera.x + x * camera.scale;
const sy = (y) => camera.y + (info.height - y) * camera.scale;

function fit() {
  if (!info) return;
  const { clientWidth: w, clientHeight: h } = canvas;
  camera.scale = Math.max(1, Math.min((w - 32) / info.width, (h - 32) / info.height));
  camera.x = (w - info.width * camera.scale) / 2;
  camera.y = (h - info.height * camera.scale) / 2;
  dirty = true;
}

function readColours() {
  const style = getComputedStyle(document.documentElement);
  for (const name of ["floor", "grid", "shelf", "robot", "robot-edge", "load", "bad", "warn", "muted", "text", "trail", "accent", "bg"]) {
    css[name] = style.getPropertyValue(`--${name}`).trim();
  }
}

function resize() {
  const ratio = window.devicePixelRatio || 1;
  canvas.width = Math.round(canvas.clientWidth * ratio);
  canvas.height = Math.round(canvas.clientHeight * ratio);
  dirty = true;
}

function draw() {
  const ratio = window.devicePixelRatio || 1;
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.fillStyle = css.bg;
  ctx.fillRect(0, 0, canvas.clientWidth, canvas.clientHeight);
  if (!info || !frames.length) return;
  const s = camera.scale;
  const frame = frameAt(view);

  // Floor, grid and shelves.
  ctx.fillStyle = css.floor;
  ctx.fillRect(sx(0), sy(info.height), info.width * s, info.height * s);
  if (s >= 10) {
    ctx.strokeStyle = css.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = 0; x <= info.width; x++) { ctx.moveTo(sx(x), sy(0)); ctx.lineTo(sx(x), sy(info.height)); }
    for (let y = 0; y <= info.height; y++) { ctx.moveTo(sx(0), sy(y)); ctx.lineTo(sx(info.width), sy(y)); }
    ctx.stroke();
  }
  ctx.fillStyle = css.shelf;
  for (let y = 0; y < info.height; y++) {
    for (let x = 0; x < info.width; x++) {
      if (info.walls[y * info.width + x] !== "1") continue;
      let run = 1;
      while (x + run < info.width && info.walls[y * info.width + x + run] === "1") run++;
      ctx.fillRect(sx(x), sy(y + 1), run * s + 0.5, s + 0.5);
      x += run - 1;
    }
  }

  const robots = [];
  for (let id = 0; id < info.robots; id++) robots.push(robotAt(frame, id));
  const r = Math.max(info.radius * s, 2.5);

  if ($("goals").checked) {
    ctx.strokeStyle = css.muted;
    ctx.globalAlpha = 0.5;
    ctx.lineWidth = 1;
    ctx.beginPath();
    const c = Math.max(2, s * 0.12);
    for (const b of robots) {
      const [gx, gy] = [sx(b.goalX), sy(b.goalY)];
      ctx.moveTo(gx - c, gy - c); ctx.lineTo(gx + c, gy + c);
      ctx.moveTo(gx - c, gy + c); ctx.lineTo(gx + c, gy - c);
    }
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  const chosen = selected === null ? null : robots[selected];
  if (chosen) drawSelection(chosen, r);

  for (const b of robots) {
    const [x, y] = [sx(b.x), sy(b.y)];
    const halted = b.flags & HALTED;
    ctx.beginPath();
    ctx.arc(x, y, r, 0, 2 * Math.PI);
    ctx.fillStyle = halted ? css.bad : b.load ? css.load : css.robot;
    ctx.globalAlpha = b.flags & RADIO_OFF ? 0.45 : 1;
    ctx.fill();
    ctx.globalAlpha = 1;
    // Heading.
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x + Math.cos(b.theta) * r, y - Math.sin(b.theta) * r);
    ctx.strokeStyle = css.floor;
    ctx.lineWidth = Math.max(1, r * 0.25);
    ctx.stroke();
    // A ring for anything out of the ordinary.
    const ring = b.flags & BUMPED ? css.bad : b.flags & SLIPPING || b.modes ? css.warn : b.flags & RADIO_OFF ? css.muted : null;
    if (ring || b.id === selected || b.id === hovered) {
      ctx.beginPath();
      ctx.arc(x, y, r + 2.5, 0, 2 * Math.PI);
      ctx.strokeStyle = ring ?? css.text;
      ctx.lineWidth = b.id === selected ? 2.5 : 1.5;
      ctx.setLineDash(b.flags & RADIO_OFF && !(b.flags & BUMPED) ? [3, 3] : []);
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }
  if ($("labels").checked && s >= 18) {
    ctx.font = `${Math.min(13, Math.max(10, s * 0.42))}px system-ui, sans-serif`;
    ctx.textAlign = "center";
    ctx.textBaseline = "bottom";
    ctx.fillStyle = css.text;
    for (const b of robots) ctx.fillText(b.id, sx(b.x), sy(b.y) - r - 3);
  }
}

function drawSelection(b, r) {
  const s = camera.scale;
  // Where it has been.
  ctx.beginPath();
  for (let t = Math.max(first, view - TRAIL_TICKS); t <= view; t += 2) {
    const o = FRAME_HEADER + b.id * ROBOT_RECORD;
    const f = frames[t - first];
    ctx.lineTo(sx(f.getFloat32(o, true)), sy(f.getFloat32(o + 4, true)));
  }
  ctx.lineTo(sx(b.x), sy(b.y));
  ctx.strokeStyle = css.trail;
  ctx.lineWidth = Math.max(2, r * 0.5);
  ctx.lineJoin = "round";
  ctx.stroke();

  // Where it is going, and how close counts as there for a handover.
  ctx.strokeStyle = css.accent;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([5, 4]);
  ctx.beginPath();
  ctx.moveTo(sx(b.x), sy(b.y));
  ctx.lineTo(sx(b.goalX), sy(b.goalY));
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.beginPath();
  ctx.arc(sx(b.goalX), sy(b.goalY), Math.max(4, info.handover_reach * s), 0, 2 * Math.PI);
  ctx.stroke();

  // Details that the simulator reports for the newest tick only.
  const now = state?.robot;
  if (!now || now.id !== b.id || Math.abs(now.tick - view) > 30) return;
  ctx.strokeStyle = css.warn;
  ctx.globalAlpha = 0.35;
  ctx.lineWidth = 1;
  ctx.beginPath();
  now.lidar_mm.forEach((mm, k) => {
    const a = now.theta + (k * 2 * Math.PI) / now.lidar_mm.length;
    ctx.moveTo(sx(now.x), sy(now.y));
    ctx.lineTo(sx(now.x + Math.cos(a) * mm * 1e-3), sy(now.y + Math.sin(a) * mm * 1e-3));
  });
  ctx.stroke();
  ctx.globalAlpha = 1;
  if (now.odometry) {
    // Where its own programs believe it is.
    const [x, y] = [sx(now.odometry.x), sy(now.odometry.y)];
    ctx.strokeStyle = css.text;
    ctx.setLineDash([2, 3]);
    ctx.beginPath();
    ctx.arc(x, y, r, 0, 2 * Math.PI);
    ctx.moveTo(x, y);
    ctx.lineTo(x + Math.cos(now.odometry.theta) * r * 1.6, y - Math.sin(now.odometry.theta) * r * 1.6);
    ctx.stroke();
    ctx.setLineDash([]);
  }
}

// --- side panel --------------------------------------------------------------

function el(tag, props = {}, ...children) {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children.filter((c) => c !== null && c !== undefined && c !== false));
  return node;
}

const fixed = (v, digits = 2) => Number(v).toFixed(digits);
const count = (v) => Number(v).toLocaleString("en-US");
const seconds = (tick) => (tick * info.tick_ms) / 1000;

function clock(tick) {
  const t = seconds(tick);
  return `${Math.floor(t / 60)}:${fixed(t % 60, 2).padStart(5, "0")}`;
}

function list(pairs) {
  return el("dl", {}, ...pairs.filter(Boolean).flatMap(([k, v, cls]) => [el("dt", {}, k), el("dd", { className: cls ?? "" }, String(v))]));
}

function programTable(programs, perRobot) {
  const head = ["program", "fuel avg", "fuel max", "budget", "faults"];
  return el("table", {},
    el("tr", {}, ...head.map((h) => el("th", {}, h))),
    ...programs.map((p) => el("tr", {},
      el("td", { className: perRobot && !p.running ? "bad" : "" }, p.name + (perRobot && !p.running ? " (halted)" : "")),
      el("td", { className: "n" }, count(p.fuel_avg)),
      el("td", { className: "n" + (p.fuel_max >= p.budget ? " bad" : "") }, count(p.fuel_max)),
      el("td", { className: "n" }, count(p.budget)),
      el("td", { className: "n" + (p.faults ? " bad" : "") }, count(p.faults)),
    )));
}

function goTo(tick, robot) {
  if (robot !== undefined && robot < info.robots) select(robot);
  if (tick >= first && tick <= head()) seek(tick);
}

function renderSide() {
  const side = $("side");
  if (!info || !frames.length) return side.replaceChildren(el("p", { className: "hint" }, "Waiting for the simulator…"));
  const scroll = document.querySelector("#log")?.scrollTop;
  const frame = frameAt(view);
  const t = totals(frame);
  const parts = [];

  parts.push(el("h2", {}, "Fleet", el("small", {}, `${info.robots} robots · ${info.width}×${info.height} m · seed ${info.seed}`)));
  parts.push(list([
    ["Tasks completed", count(t.tasks)],
    ["Loads delivered", count(t.delivered)],
    ["Handovers missed", count(t.missed), t.missed ? "warn" : ""],
    ["Program faults", count(t.faults), t.faults ? "bad" : ""],
    ["Halted machines", count(t.halted), t.halted ? "bad" : ""],
    ["Radio packets", `${count(t.sent)} sent, ${count(t.lost)} lost`],
    ["State hash", t.hash, "hash"],
  ]));
  const about = [];
  about.push(`${info.physics.mass_kg} kg robots, ${info.physics.motor_force_n} N motors, grip ${fixed(info.physics.grip_m_s2, 1)} m/s²`);
  about.push(`loads of ${info.payload_kg[0]}–${info.payload_kg[1]} kg`);
  if (info.sensors.length) about.push(`imperfect ${info.sensors.join(", ")}`);
  parts.push(el("p", { className: "hint" }, about.join("; ") + "."));

  if (selected !== null) parts.push(...robotPanel(robotAt(frame, selected)));
  else parts.push(el("p", { className: "hint" }, "Click a robot to inspect it."));

  if (state) {
    parts.push(el("h2", {}, "Programs, whole fleet", el("small", {}, `at tick ${count(state.tick)}`)));
    parts.push(programTable(state.programs, false));
    parts.push(list([
      ["Distance driven", `${count(Math.round(state.travelled_m))} m`],
      ["Refused moves", count(state.refused_moves), state.refused_moves ? "warn" : ""],
      ["Tyre slip", `${fixed(state.slipped_m, 1)} m`],
      state.readings_dropped !== null && ["Readings dropped", count(state.readings_dropped)],
    ]));
  }

  if (info.events.length) {
    parts.push(el("h2", {}, "Input script"));
    parts.push(el("ul", { className: "rows" }, ...info.events.map((e) =>
      el("li", { className: e.tick <= view ? "done" : "", onclick: () => goTo(e.tick, e.robot) },
        el("span", { className: "mono" }, count(e.tick)),
        el("span", {}, `robot ${e.robot}: ${e.action.replace("_", " ")}${e.sensor ? ` (${e.sensor})` : ""}`)))));
  }

  if (state?.faults.length) {
    parts.push(el("h2", {}, "Faults", el("small", {}, state.faults.length >= 200 ? "first 200" : "")));
    parts.push(el("ul", { className: "rows" }, ...state.faults.map((f) =>
      el("li", { title: f.detail, onclick: () => goTo(f.tick, f.robot) },
        el("span", { className: "mono" }, count(f.tick)),
        el("span", {}, `robot ${f.robot} ${f.program}: ${f.kind} → ${f.action}`)))));
  }

  side.replaceChildren(...parts);
  const log = document.querySelector("#log");
  if (log) log.scrollTop = scroll ?? log.scrollHeight;
}

function robotPanel(b) {
  const parts = [];
  parts.push(el("h2", {}, `Robot ${b.id}`, el("button", { onclick: () => select(null) }, "Close")));
  const tags = [];
  if (b.flags & HALTED) tags.push(["halted", "bad"]);
  if (b.flags & RADIO_OFF) tags.push(["radio off", "warn"]);
  if (b.flags & BUMPED) tags.push(["move refused", "bad"]);
  if (b.flags & SLIPPING) tags.push(["tyres slipping", "warn"]);
  for (const m of sensorModes(b.modes)) if (m.mode !== "ok") tags.push([`${m.name} ${m.mode}`, "warn"]);
  if (b.load) tags.push([`carrying ${b.load} kg`, "ok"]);
  if (tags.length) parts.push(el("div", { className: "tags" }, ...tags.map(([text, cls]) => el("span", { className: `tag ${cls}` }, text))));
  const degrees = ((b.theta * 180) / Math.PI + 360) % 360;
  parts.push(list([
    ["Position", `${fixed(b.x)}, ${fixed(b.y)} m`],
    ["Heading", `${fixed(degrees, 0)}°`],
    ["Speed", `${fixed(b.speed)} m/s`],
    ["Wheel command", `${b.cmdLeft} / ${b.cmdRight} mm/s`],
    ["Task", `#${b.task} → ${fixed(b.goalX, 1)}, ${fixed(b.goalY, 1)} m`],
    ["Distance to goal", `${fixed(Math.hypot(b.goalX - b.x, b.goalY - b.y))} m`],
    ["Refused moves", count(b.bumps), b.bumps ? "warn" : ""],
  ]));

  const now = state?.robot;
  if (!now || now.id !== b.id) return parts;
  parts.push(el("h2", {}, "Its programs", el("small", {}, `at tick ${count(now.tick)}`)));
  parts.push(programTable(now.programs, true));

  parts.push(el("h2", {}, "What it believes", el("small", {}, `on its bus at tick ${count(now.tick)}`)));
  const age = (m) => (m ? `${count(now.tick - 1 - m.tick)} ticks old` : "");
  const o = now.odometry;
  parts.push(list([
    o ? ["Position", `${fixed(o.x)}, ${fixed(o.y)} m`] : ["Position", "never published", "warn"],
    o && ["Off by", `${fixed(Math.hypot(o.x - now.x, o.y - now.y) * 100, 1)} cm`],
    o && ["Odometry age", age(o), now.tick - 1 - o.tick > 20 ? "warn" : ""],
    now.task && ["Task", `#${now.task.id}, ${now.task.load_kg} kg on board`],
    now.limits && ["Measured acceleration", now.limits.samples ? `${fixed(now.limits.accel)} m/s² (${count(now.limits.samples)} readings)` : "none yet"],
    now.status && ["Health", `${now.status.faults_seen} faults seen, ${fixed(now.status.travelled_mm / 1000, 1)} m`],
  ]));

  parts.push(el("h2", {}, "What is true", el("small", {}, `at tick ${count(now.tick)}`)));
  parts.push(list([
    ["Load on board", `${now.load_kg} kg`],
    now.handover && ["Next handover", now.handover.load_kg ? `pick up ${now.handover.load_kg} kg` : "drop off"],
    ["Acceleration", `${fixed(now.accel_forward)} fwd, ${fixed(now.accel_left)} left m/s²`],
    ["Wheel rims", `${fixed(now.wheel_left)} / ${fixed(now.wheel_right)} m/s`],
    ["Tyre slip", `${fixed(now.slipped_m)} m`],
    ["Distance driven", `${fixed(now.travelled_m, 1)} m`],
    ...now.sensors.filter((s) => s.mode !== "ok" || s.dropped).map((s) => [s.name, `${s.mode}, ${count(s.dropped)} dropped`, s.mode === "ok" ? "" : "warn"]),
  ]));

  parts.push(el("h2", {}, "Program log", el("small", {}, "since selected")));
  parts.push(el("div", { id: "log" }, now.log.length ? now.log.map((l) => `${String(l.tick).padStart(6)} ${l.program}: ${l.text}`).join("\n") : "Nothing logged yet."));
  return parts;
}

function renderBar() {
  if (!info || !frames.length) return;
  const [lo, hi] = [first, head()];
  const share = (tick) => `${hi > lo ? ((tick - lo) / (hi - lo)) * 100 : 100}%`;
  $("played").style.width = share(view);
  $("thumb").style.left = share(view);
  $("first").textContent = clock(lo);
  $("head").textContent = clock(hi);
  $("clock").textContent = `tick ${count(view)} · ${clock(view)}`;
  const marks = [
    ...info.events.map((e) => ({ tick: e.tick, cls: "", title: `robot ${e.robot}: ${e.action}` })),
    ...(state?.faults ?? []).map((f) => ({ tick: f.tick, cls: "fault", title: `fault: robot ${f.robot} ${f.program}` })),
  ].filter((m) => m.tick >= lo && m.tick <= hi);
  // One mark per spot on the bar, however many faults share it.
  const spots = new Map(marks.map((m) => [`${m.cls}${Math.round(((m.tick - lo) / Math.max(1, hi - lo)) * 500)}`, m]));
  $("marks").replaceChildren(...[...spots.values()].map((m) => Object.assign(el("i", { className: m.cls, title: m.title }), { style: `left:${share(m.tick)}` })));

  $("play").textContent = server.paused ? "Play" : "Pause";
  if (document.activeElement !== $("speed")) $("speed").value = String(server.speed);
  const status = $("status");
  const real = (server.rate * info.tick_ms) / 1000;
  if (offline) [status.textContent, status.className] = ["disconnected", "badge lost"];
  else if (view < hi) [status.textContent, status.className] = [`${count(hi - view)} ticks back`, "badge past"];
  else if (server.paused) [status.textContent, status.className] = ["paused", "badge"];
  else [status.textContent, status.className] = [`live · ${fixed(real, real < 10 ? 1 : 0)}×`, "badge live"];
}

let sideDue = 0;
function tick(now) {
  if (dirty) {
    dirty = false;
    draw();
    renderBar();
    // The panel is rebuilt whole, so not on every frame.
    if (now >= sideDue) {
      renderSide();
      sideDue = now + 120;
    } else {
      dirty = true;
    }
  }
  requestAnimationFrame(tick);
}

// --- input -------------------------------------------------------------------

function robotNear(px, py) {
  if (!info || !frames.length) return null;
  const frame = frameAt(view);
  const reach = Math.max(info.radius * camera.scale + 3, 9);
  let best = null;
  let bestD = reach * reach;
  for (let id = 0; id < info.robots; id++) {
    const o = FRAME_HEADER + id * ROBOT_RECORD;
    const d = (sx(frame.getFloat32(o, true)) - px) ** 2 + (sy(frame.getFloat32(o + 4, true)) - py) ** 2;
    if (d < bestD) [best, bestD] = [id, d];
  }
  return best;
}

let drag = null;
canvas.addEventListener("pointerdown", (e) => {
  canvas.setPointerCapture(e.pointerId);
  drag = { x: e.offsetX, y: e.offsetY, moved: false };
});
canvas.addEventListener("pointermove", (e) => {
  if (drag) {
    const [dx, dy] = [e.offsetX - drag.x, e.offsetY - drag.y];
    if (!drag.moved && Math.hypot(dx, dy) < 4) return;
    drag.moved = true;
    canvas.classList.add("dragging");
    camera.x += dx;
    camera.y += dy;
    [drag.x, drag.y] = [e.offsetX, e.offsetY];
    dirty = true;
    return;
  }
  const id = robotNear(e.offsetX, e.offsetY);
  if (id !== hovered) {
    hovered = id;
    dirty = true;
  }
  const tip = $("tip");
  tip.hidden = id === null;
  if (id !== null) {
    tip.textContent = `robot ${id}`;
    tip.style.left = `${e.offsetX + 14}px`;
    tip.style.top = `${e.offsetY + 14}px`;
  }
});
canvas.addEventListener("pointerup", (e) => {
  if (drag && !drag.moved) select(robotNear(e.offsetX, e.offsetY));
  drag = null;
  canvas.classList.remove("dragging");
});
canvas.addEventListener("pointerleave", () => {
  hovered = null;
  $("tip").hidden = true;
  dirty = true;
});
canvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  const factor = Math.exp(-e.deltaY * 0.0015);
  const scale = Math.min(400, Math.max(1, camera.scale * factor));
  // Keep the point under the cursor where it is.
  camera.x = e.offsetX - ((e.offsetX - camera.x) * scale) / camera.scale;
  camera.y = e.offsetY - ((e.offsetY - camera.y) * scale) / camera.scale;
  camera.scale = scale;
  dirty = true;
}, { passive: false });

const timeline = $("timeline");
function scrub(e) {
  const box = timeline.getBoundingClientRect();
  const share = Math.min(1, Math.max(0, (e.clientX - box.left) / box.width));
  seek(Math.round(first + share * (head() - first)));
}
timeline.addEventListener("pointerdown", (e) => {
  timeline.setPointerCapture(e.pointerId);
  scrub(e);
});
timeline.addEventListener("pointermove", (e) => {
  if (timeline.hasPointerCapture(e.pointerId)) scrub(e);
});

$("play").onclick = togglePlay;
$("back").onclick = (e) => step(e.shiftKey ? -10 : -1);
$("forward").onclick = (e) => step(e.shiftKey ? 10 : 1);
$("fit").onclick = fit;
$("speed").onchange = (e) => control(`speed=${e.target.value}`);
$("restart").onclick = () => control(`restart=${encodeURIComponent(info.scenario)}`);
$("scenario").onchange = async (e) => {
  if (!(await control(`restart=${encodeURIComponent(e.target.value)}`))) e.target.value = info.scenario;
};
for (const id of ["goals", "labels"]) $(id).onchange = () => (dirty = true);

window.addEventListener("keydown", (e) => {
  if (e.target instanceof HTMLSelectElement || e.ctrlKey || e.metaKey || e.altKey) return;
  const keys = {
    " ": togglePlay,
    ArrowLeft: () => step(e.shiftKey ? -10 : -1),
    ArrowRight: () => step(e.shiftKey ? 10 : 1),
    f: fit,
    Escape: () => select(null),
  };
  if (keys[e.key]) {
    e.preventDefault();
    document.activeElement?.blur?.();
    keys[e.key]();
  }
});

new ResizeObserver(() => {
  const fitted = !info || !frames.length;
  resize();
  if (fitted) fit();
}).observe(canvas);
window.matchMedia("(prefers-color-scheme: dark)").addEventListener("change", () => {
  readColours();
  dirty = true;
});

readColours();
resize();
pollFrames();
pollState();
requestAnimationFrame(tick);
