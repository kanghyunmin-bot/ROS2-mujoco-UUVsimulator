"use strict";

const $ = id => document.getElementById(id);
const state = {socket: null, pending: new Map(), id: 0, inspected: false, status: null, result: null, reconnect: 0};
const roles = ["rc-out", "pressure2", "attitude", "battery", "velocity"];

function text(id, value) {
  $(id).textContent = value == null || value === "" ? "—" : String(value);
}

function item(tag, className, value) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  if (value != null) node.textContent = String(value);
  return node;
}

function notice(message, kind = "") {
  const node = $("diagnostic");
  node.hidden = !message;
  node.className = "diagnostic" + (kind ? " " + kind : "");
  node.textContent = message || "";
}

function parseObject(id, label) {
  let data;
  try {
    data = JSON.parse($(id).value || "{}");
  } catch (error) {
    throw new Error(label + " must be valid JSON: " + error.message);
  }
  if (!data || Array.isArray(data) || typeof data !== "object") {
    throw new Error(label + " must be a JSON object.");
  }
  return data;
}

function request(action, payload = {}) {
  return new Promise((resolve, reject) => {
    if (!state.socket || state.socket.readyState !== WebSocket.OPEN) {
      reject(new Error("The calibration service is disconnected."));
      return;
    }
    const id = ++state.id;
    const timer = setTimeout(() => {
      state.pending.delete(id);
      reject(new Error("The calibration service did not respond."));
    }, 30000);
    state.pending.set(id, {resolve, reject, timer});
    state.socket.send(JSON.stringify({id, action, ...payload}));
  });
}

function connect() {
  const protocol = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(protocol + "//" + location.host + "/calibrate");
  state.socket = ws;
  ws.onopen = () => {
    state.reconnect = 0;
    $("connection").classList.add("online");
    $("connection").lastChild.textContent = "Connected";
    refresh();
  };
  ws.onmessage = event => {
    let response;
    try { response = JSON.parse(event.data); } catch (_) { return; }
    const pending = state.pending.get(response.id);
    if (!pending) return;
    state.pending.delete(response.id);
    clearTimeout(pending.timer);
    if (response.ok) pending.resolve(response.data);
    else pending.reject(new Error(typeof response.error === "string" ? response.error : "Request failed."));
  };
  ws.onclose = () => {
    $("connection").classList.remove("online");
    $("connection").lastChild.textContent = "Disconnected";
    for (const pending of state.pending.values()) {
      clearTimeout(pending.timer);
      pending.reject(new Error("The calibration service disconnected."));
    }
    state.pending.clear();
    state.reconnect = setTimeout(connect, 1500);
  };
  ws.onerror = () => ws.close();
}

function listChips(id, values, render) {
  const node = $(id);
  node.replaceChildren();
  if (!values.length) {
    node.append(item("span", "", "None specified"));
    return;
  }
  for (const value of values) node.append(item("span", "", render(value)));
}

function drawGeometry(geometry, thrusters) {
  const svg = $("geometry");
  svg.replaceChildren();
  const ns = "http://www.w3.org/2000/svg";
  const add = (tag, attrs) => {
    const node = document.createElementNS(ns, tag);
    Object.entries(attrs).forEach(([key, value]) => node.setAttribute(key, value));
    svg.append(node);
    return node;
  };
  for (let x = 0; x <= 420; x += 30) add("line", {x1:x, y1:0, x2:x, y2:164, stroke:"#183d45", "stroke-width":".6"});
  for (let y = 7; y < 164; y += 30) add("line", {x1:0, y1:y, x2:420, y2:y, stroke:"#183d45", "stroke-width":".6"});
  add("line", {x1:210, y1:10, x2:210, y2:154, stroke:"#315c61", "stroke-dasharray":"3 4"});
  add("line", {x1:15, y1:82, x2:405, y2:82, stroke:"#315c61", "stroke-dasharray":"3 4"});
  const bounds = geometry && geometry.bounds_m;
  if (!Array.isArray(bounds) || bounds.length !== 2 || !bounds.every(row => Array.isArray(row) && row.length >= 2 && row.every(Number.isFinite))) {
    text("geometry-caption", "Bounds unavailable");
    return;
  }
  const [lo, hi] = bounds;
  const dx = hi[0] - lo[0], dy = hi[1] - lo[1];
  if (!(dx > 0 && dy > 0)) {
    text("geometry-caption", "Bounds unavailable");
    return;
  }
  const factor = Math.min(290 / dx, 105 / dy);
  const mx = (lo[0] + hi[0]) / 2, my = (lo[1] + hi[1]) / 2;
  const px = x => 210 + (x - mx) * factor;
  const py = y => 82 - (y - my) * factor;
  add("rect", {x:px(lo[0]), y:py(hi[1]), width:dx*factor, height:dy*factor, rx:6, fill:"#19535a", "fill-opacity":".45", stroke:"#59c9c3", "stroke-width":"1.5"});
  if (geometry.top_outline_m?.length >= 3) {
    add("polygon", {points:geometry.top_outline_m.map(([x,y]) => px(x) + "," + py(y)).join(" "),
      fill:"#256a71", stroke:"#7be4d4", "stroke-width":"1.5"});
  }
  for (const motor of thrusters) {
    const pos = motor.pos_m;
    if (!Array.isArray(pos) || pos.length < 2 || !pos.slice(0, 2).every(Number.isFinite)) continue;
    const cx = px(pos[0]), cy = py(pos[1]);
    add("circle", {cx, cy, r:5, fill:"#7be4d4", stroke:"#091b24", "stroke-width":"2"});
    const dir = motor.direction;
    if (Array.isArray(dir) && dir.length >= 2 && dir.slice(0, 2).every(Number.isFinite)) {
      add("line", {x1:cx, y1:cy, x2:cx+dir[0]*16, y2:cy-dir[1]*16, stroke:"#a4f1e4", "stroke-width":"1.5"});
    }
  }
  const label = add("text", {x:18,y:20,fill:"#82b7b3","font-size":"10","font-family":"monospace"});
  label.textContent = "FRONT →   ·   PORT ↑";
  const z = lo.length > 2 && hi.length > 2 ? " × " + (hi[2] - lo[2]).toFixed(3) : "";
  text("geometry-caption", dx.toFixed(3) + " × " + dy.toFixed(3) + z + " m");
}

function renderBags(bags) {
  const list = $("bags");
  list.replaceChildren();
  text("bag-count", bags.length + " TRIAL" + (bags.length === 1 ? "" : "S"));
  if (!bags.length) {
    list.append(item("div", "bag", "No ROS bag details available."));
    return;
  }
  for (const bag of bags) {
    const missing = Array.isArray(bag.missing) ? bag.missing : [];
    const ambiguous = Array.isArray(bag.ambiguous) ? bag.ambiguous : [];
    const row = item("div", "bag" + (missing.length || ambiguous.length ? " warn" : ""));
    row.append(item("b", "", bag.trial || "Trial"));
    const topicCount = Array.isArray(bag.topics) ? bag.topics.length : 0;
    const details = [topicCount + " topics"];
    if (missing.length) details.push("Missing: " + missing.join(", "));
    if (ambiguous.length) details.push("Select mapping: " + ambiguous.join(", "));
    row.append(item("small", "", details.join(" · ")));
    const candidates = bag.candidates || {};
    for (const role of roles) {
      const names = candidates[role];
      if (Array.isArray(names) && names.length) row.append(item("small", "", role + " → " + names.join(", ")));
    }
    list.append(row);
  }
}

function renderInspection(data, preserveEdits) {
  const errors = Array.isArray(data.errors) ? data.errors : [];
  const warnings = Array.isArray(data.warnings) ? data.warnings : [];
  const thrusters = Array.isArray(data.thrusters) ? data.thrusters : [];
  const sensors = data.sensors && typeof data.sensors === "object" ? Object.keys(data.sensors) : [];
  const train = Array.isArray(data.train) ? data.train : [];
  const holdout = Array.isArray(data.holdout) ? data.holdout : [];
  text("vehicle-name", data.name);
  text("source-kind", data.kind);
  text("model", data.model);
  text("trials", train.length + " train · " + holdout.length + " validation");
  text("thruster-count", thrusters.length);
  text("sensor-count", sensors.length);
  listChips("thrusters", thrusters, motor => motor.name + (motor.kind ? " · " + motor.kind : ""));
  listChips("sensors", sensors, sensor => sensor);
  drawGeometry(data.geometry, thrusters);
  renderBags(Array.isArray(data.bags) ? data.bags : []);
  if (!preserveEdits) {
    state.original = data.settings || {};
    state.originalMapping = data.mapping || {};
    $("mapping").value = JSON.stringify(data.mapping || {}, null, 2);
    $("overrides").value = JSON.stringify(data.settings || {}, null, 2);
  }
  const onboard = data.kind === "dfki";

  $("evaluations").disabled = onboard;
  $("inspect-content").hidden = false;
  state.inspected = errors.length === 0;
  $("input-state").textContent = errors.length ? "Needs attention" : warnings.length ? "Review inputs" : "Ready";
  $("input-state").className = "pill " + (errors.length ? "error" : warnings.length ? "warn" : "good");
  notice([...errors, ...warnings].join("\n"), errors.length ? "error" : "warn");
  $("step-input").classList.add("active");
  $("step-build").classList.toggle("active", state.inspected);
  updateControls();
}

function selectedRun() {
  return $("run-select").value;
}

function updateControls() {
  const running = state.status && state.status.job && state.status.job.state === "running";
  const selection = selectedRun();
  $("build").disabled = !state.inspected || !!running;
  $("draft-create").disabled = !!running;
  $("draft-stop").disabled = !running;
  $("inspect").disabled = !!running;
  $("reinspect").disabled = !!running;
  $("stop").disabled = !running;
  $("open").disabled = !selection;
  $("activate").disabled = !selection || !!running || (state.status && state.status.active === selection);
  $("replay").disabled = !selection || !!running;
  $("rollback").disabled = !!running || !(state.status && state.status.previous);
}

function renderStatus(data) {
  state.status = data || {};
  const job = state.status.job;
  const running = job && job.state === "running";
  if (job && job.action === "draft" && job.state === "completed" && job.source && state.lastDraft !== job.source) {
    state.lastDraft = job.source;
    $("source").value = job.source;
    $("source").dispatchEvent(new Event("input"));
    queueMicrotask(() => inspect(false));
  }
  text("workspace", state.status.workspace);
  text("active", state.status.active || "None");
  text("job-name", job ? (job.name || "Job") + " · " + (job.action || "build") : "Waiting for a job");
  text("job-badge", job ? job.state : "Idle");
  $("job-badge").className = "pill " + (running ? "warn" : job && job.state === "completed" ? "good" : job && job.state === "failed" ? "error" : "");
  if (job) {
    const log = $("log");
    const atBottom = log.scrollHeight - log.clientHeight - log.scrollTop < 20;
    log.textContent = job.log || (running ? "Starting…" : "No output.");
    if (atBottom) log.scrollTop = log.scrollHeight;
  }
  const previous = selectedRun();
  const runs = Array.isArray(state.status.runs) ? state.status.runs : [];
  const choices = $("run-select");
  choices.replaceChildren();
  if (!runs.length) choices.append(new Option("No saved runs", ""));
  else {
    choices.append(new Option("Select a completed run", ""));
    for (const run of runs) choices.append(new Option(run.name + (run.vehicle ? " · " + run.vehicle : ""), run.name));
    if (runs.some(run => run.name === previous)) choices.value = previous;
    else if (state.status.active && runs.some(run => run.name === state.status.active)) choices.value = state.status.active;
  }
  $("step-review").classList.toggle("active", runs.length > 0);
  updateControls();
}

function renderResult(data) {
  state.result = data;
  $("result").hidden = false;
  $("result-empty").hidden = true;
  text("result-title", data.name || selectedRun());
  text("review", data.requires_review ? "Review required" : "Ready for review");
  $("review").className = "pill " + (data.requires_review ? "warn" : "good");
  const node = $("metrics");
  node.replaceChildren();
  const metrics = Array.isArray(data.metrics) ? data.metrics : [];
  for (const metric of metrics) {
    const baseline = Number(metric.baseline), candidate = Number(metric.candidate);
    if (!Number.isFinite(baseline) || !Number.isFinite(candidate) || baseline < 0 || candidate < 0) continue;
    const row = item("div", "metric");
    const label = item("div", "metric-label");
    label.append(item("span", "", metric.label), item("span", "", baseline.toPrecision(4) + " / " + candidate.toPrecision(4) + " " + (metric.unit || "")));
    row.append(label);
    const scale = Math.max(baseline, candidate, Number.EPSILON);
    for (const [value, kind] of [[baseline, "baseline"], [candidate, "candidate"]]) {
      const bar = item("div", "metric-bar");
      const fill = item("span", kind);
      fill.style.width = (100 * value / scale) + "%";
      bar.append(fill);
      row.append(bar);
    }
    node.append(row);
  }
  if (!node.children.length) node.append(item("p", "hint", "No comparable metrics were reported."));
  const notes = ["Selected profile · " + data.selected];
  if (data.cuda_screen) {
    const screen = data.cuda_screen;
    notes.push(screen.motor_order.length + " motors · " + screen.candidates + " CUDA candidates · "
      + screen.windows + " training windows");
    notes.push(screen.limitation);
  } else if (data.device === "cuda") {
    notes.push(data.worlds + " CUDA worlds · " + Math.round(data.gpu_vehicle_steps_per_s).toLocaleString("en-US")
      + " vehicle steps/s during screening · Final scores on CPU");
  }
  text("notes", notes.concat(data.notes || []).join("\n"));
  text("result-path", data.path ? "Saved to " + data.path : "");
  text("result-trials", Array.isArray(data.trials) ? "Trials: " + data.trials.join(", ") : "");
}

async function refresh() {
  try { renderStatus(await request("status")); }
  catch (error) { notice(error.message, "error"); }
}

function edits(id, label, original) {
  const current = parseObject(id, label);
  return Object.fromEntries(Object.entries(current).filter(([key, value]) =>
    JSON.stringify(value) !== JSON.stringify(original?.[key])));
}

async function inspect(preserveEdits = false) {
  try {
    const source = $("source").value.trim();
    if (!source) throw new Error("Enter a vehicle data folder.");
    const mapping = edits("mapping", "Topic mapping", state.originalMapping);
    const overrides = edits("overrides", "Vehicle settings", state.original);
    notice("Inspecting inputs…");
    $("inspect").disabled = true;
    const data = await request("inspect", {source, mapping, overrides});
    if ($("source").value.trim() === source) renderInspection(data, preserveEdits || Object.keys(overrides).length > 0 || Object.keys(mapping).length > 0);
  } catch (error) {
    state.inspected = false;
    notice(error.message, "error");
    updateControls();
  } finally {
    if (!(state.status && state.status.job && state.status.job.state === "running")) $("inspect").disabled = false;
  }
}

$("draft-form").addEventListener("submit", async event => {
  event.preventDefault();
  try {
    const lines = id => $(id).value.split("\n").map(value => value.trim()).filter(Boolean);
    const payload = {name: $("draft-name").value.trim(), model: $("draft-model").value.trim(),
      train: lines("draft-train"), holdout: lines("draft-holdout"),
      scale: $("draft-scale").value, frame: $("draft-frame").value,
      template: $("draft-template").value.trim()};
    renderStatus(await request("draft", payload));
    notice("Creating the input folder. Progress and errors appear in Job Output.");
  } catch (error) { notice(error.message, "error"); }
});
$("draft-stop").addEventListener("click", async () => {
  try { renderStatus(await request("stop")); notice(""); }
  catch (error) { notice(error.message, "error"); }
});
$("inspect-form").addEventListener("submit", event => { event.preventDefault(); inspect(false); });
$("reinspect").addEventListener("click", () => inspect(true));
$("source").addEventListener("input", () => {
  state.inspected = false;
  state.original = state.originalMapping = {};
  $("mapping").value = $("overrides").value = "{}";
  $("inspect-content").hidden = true;
  $("input-state").textContent = "Not inspected";
  $("input-state").className = "pill";
  $("step-build").classList.remove("active");
  updateControls();
});
for (const id of ["mapping", "overrides"]) $(id).addEventListener("input", () => {
  state.inspected = false;
  $("input-state").textContent = "Inspect changes";
  $("input-state").className = "pill warn";
  updateControls();
});
$("build-form").addEventListener("submit", async event => {
  event.preventDefault();
  try {
    const source = $("source").value.trim();
    const name = $("run-name").value.trim();
    if (!state.inspected) throw new Error("Inspect the current inputs before starting.");
    const data = await request("build", {source, name, device: $("device").value,
      jobs: Number($("jobs").value), evaluations: Number($("evaluations").value),
      mapping: edits("mapping", "Topic mapping", state.originalMapping), overrides: edits("overrides", "Vehicle settings", state.original)});
    notice("");
    renderStatus(data);
  } catch (error) { notice(error.message, "error"); }
});
$("run-select").addEventListener("change", () => {
  $("result").hidden = true;
  $("result-empty").hidden = false;
  updateControls();
});
$("open").addEventListener("click", async () => {
  try { renderResult(await request("result", {name: selectedRun()})); notice(""); }
  catch (error) { notice(error.message, "error"); }
});
for (const action of ["stop", "activate", "replay", "rollback"]) {
  $(action).addEventListener("click", async () => {
    try {
      const payload = ["activate", "replay"].includes(action) ? {name: selectedRun()} : {};
      renderStatus(await request(action, payload));
      notice("");
    } catch (error) { notice(error.message, "error"); }
  });
}
$("refresh").addEventListener("click", refresh);
connect();
setInterval(() => {
  if (state.socket && state.socket.readyState === WebSocket.OPEN) refresh();
}, 1200);
