"use strict";

// WorkcellFit browser interface.
// All engineering results come from the Python API. This file handles selection,
// display, formatting and simple plan-view drawing only.

const $ = (id) => document.getElementById(id);
const statusEl = $("status");
const actionButtons = ["check", "search", "robustness", "validation"];

const FEASIBLE = "feasible";
const KINEMATIC_FAILURE = "kinematic_failure";
const COLLISION_FAILURE = "collision_failure";
const ORIENTATION_FAILURE = "orientation_failure";
const UNEVALUATED = "unevaluated";

const SWATCH = {
  [FEASIBLE]: "#22a06b",
  [KINEMATIC_FAILURE]: "#e5a13a",
  [COLLISION_FAILURE]: "#dd5a52",
  [ORIENTATION_FAILURE]: "#9b59b6",
  [UNEVALUATED]: "#eef2f7",
};

const LEGEND = [
  [FEASIBLE, "feasible"],
  [KINEMATIC_FAILURE, "kinematic / path failure"],
  [COLLISION_FAILURE, "collision failure"],
  [ORIENTATION_FAILURE, "orientation failure"],
  [UNEVALUATED, "not evaluated"],
];

const CHECK_NAMES = [
  ["kinematics", "Kinematics"],
  ["joint_limits", "Joint limits"],
  ["path_continuity", "Path continuity"],
  ["process_orientation", "Process orientation"],
  ["collision", "Collision"],
  ["robustness", "Robustness"],
];

const CHECK_TEXT = {
  passed: "Passed",
  failed: "Failed",
  not_checked: "Not checked",
  not_applicable: "Not applicable",
  not_evaluated: "Not evaluated",
};

const CONSTRAINT_NAMES = [
  ["path_continuity", "Path continuity"],
  ["collision", "Collision screening"],
  ["process", "Welding orientation"],
  ["robustness", "Robustness"],
  ["validation", "Dense validation"],
];

const CATEGORY_NAMES = [
  ["kinematic_failure", "Kinematic failure"],
  ["joint_limit_failure", "Joint-limit failure"],
  ["path_discontinuity", "Path discontinuity"],
  ["orientation_failure", "Orientation failure"],
  ["collision_failure", "Collision failure"],
  ["evaluation_error", "Evaluation error"],
];

const state = {
  mode: "premade",
  premadeId: null,
  scenarioId: null,
  scenario: null,
  workcellSpec: null,
  workcellPreview: null,
  limits: {},
  gridCandidates: [],
  gridRefresh: null,
  robustPlacements: [],
  lastCheck: null,
  busy: false,
  requestToken: 0,
};

let clock = null;

function esc(value) {
  return String(value ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

function num(id) {
  const field = $(id);
  const value = Number(field.value);
  if (field.value === "" || !Number.isFinite(value)) {
    const label = field.closest("label")?.firstChild?.textContent?.trim() || id;
    throw new Error(`"${label}" needs a number`);
  }
  return value;
}

function integer(id) {
  const value = num(id);
  if (!Number.isInteger(value)) {
    const label = $(id).closest("label")?.firstChild?.textContent?.trim() || id;
    throw new Error(`"${label}" needs a whole number`);
  }
  return value;
}

function pct(value, digits = 1) {
  return value === null || value === undefined ? "—" : `${(value * 100).toFixed(digits)} %`;
}

function fixed(value, digits, suffix = "") {
  return value === null || value === undefined ? "—" : `${Number(value).toFixed(digits)}${suffix}`;
}

function statusText(status) {
  switch (status) {
    case FEASIBLE:
      return "Feasible";
    case COLLISION_FAILURE:
      return "Collision failure";
    case ORIENTATION_FAILURE:
      return "Orientation failure";
    case KINEMATIC_FAILURE:
      return "Kinematic failure";
    default:
      return "Not evaluated";
  }
}

function reasonText(code) {
  switch (code) {
    case "joint_limit":
      return "IK found a solution, but a joint is outside the joint-limit margin";
    case "collision":
      return "collision at this waypoint or on the move before it";
    case "orientation":
      return "no reachable tool frame inside the welding orientation limits";
    case "discontinuous":
      return "no continuous joint path stays inside the maximum joint jump";
    default:
      return "no IK solution found inside the joint limits for any sampled tool frame";
  }
}

function humanLink(name) {
  return String(name).replace(/_link$/, "").replace(/_/g, " ");
}

function describeCollision(pair) {
  const match = pair.match(/ \(between waypoints (\d+) and (\d+)\)$/);
  const suffix = match ? ` between waypoints ${match[1]} and ${match[2]}` : "";
  const body = match ? pair.slice(0, match.index) : pair;
  const split = body.indexOf(":");
  if (split < 0) return pair;
  const obstacle = body.slice(0, split);
  const links = body.slice(split + 1);
  if (obstacle === "self") {
    const parts = links.split("-");
    return `self-collision: ${humanLink(parts[0])} hits ${humanLink(parts[1] || "")}${suffix}`;
  }
  return `${humanLink(links)} hits ${obstacle}${suffix}`;
}

function setBusy(busy, text = "") {
  state.busy = busy;
  if ($("scenario")) $("scenario").disabled = busy;
  if ($("reloadScenario")) $("reloadScenario").disabled = busy;
  const allActions = [...actionButtons, "wcCheck", "wcSearch", "wcRobustness", "wcValidation"];
  allActions.forEach((id) => {
    const button = $(id);
    if (!button) return;
    button.disabled = busy || button.dataset.off === "1";
  });
  const customPanel = $("customPanel");
  if (customPanel) customPanel.inert = busy;
  const customBar = $("customBar");
  if (customBar) {
    customBar.querySelectorAll("button, select").forEach((control) => {
      if (control.id === "wcImport") return;
      control.disabled = busy;
    });
  }
  clearInterval(clock);
  statusEl.classList.remove("err");
  statusEl.textContent = "";
  if (!busy) return;
  const started = performance.now();
  const tick = () => {
    statusEl.textContent = `${text} · ${((performance.now() - started) / 1000).toFixed(1)} s`;
  };
  tick();
  clock = setInterval(tick, 100);
}

function showError(message) {
  statusEl.classList.add("err");
  statusEl.textContent = message;
}

function checkBadge(status) {
  return `<span class="chk chk-${esc(status)}">${esc(CHECK_TEXT[status] || status)}</span>`;
}

function tag(status) {
  return `<span class="tag ${esc(status)}">${esc(statusText(status))}</span>`;
}

function clearResults() {
  ["checkResult", "gridResult", "robustResult", "validationResult"].forEach((id) => {
    $(id).innerHTML = "";
  });
  $("emptyState").hidden = false;
}

function showEmpty(show) {
  $("emptyState").hidden = !show;
}

function isCustomMode() {
  return state.mode === "custom";
}

function payloadBase() {
  if (isCustomMode()) {
    if (!state.workcellSpec) throw new Error("Compile the custom workcell first.");
    return { workcell: state.workcellSpec };
  }
  return { scenario: state.scenarioId };
}

function setBaseInputs(base) {
  const ids = isCustomMode()
    ? ["wcBaseX", "wcBaseY", "wcBaseZ", "wcBaseYaw"]
    : ["bx", "by", "bz", "byaw"];
  if (!$(ids[0])) return;
  $(ids[0]).value = (base.x_mm ?? 0).toFixed(0);
  $(ids[1]).value = (base.y_mm ?? 0).toFixed(0);
  $(ids[2]).value = (base.z_mm ?? 0).toFixed(0);
  $(ids[3]).value = (base.yaw_deg ?? 0).toFixed(0);
}

// ---------------------------------------------------------------- scenario

async function loadScenarios() {
  const response = await fetch("/api/scenarios");
  const data = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
  const select = $("scenario");
  select.innerHTML = data.scenarios
    .map((item) => `<option value="${esc(item.id)}">${esc(item.name)}</option>`)
    .join("");
  const wanted = new URLSearchParams(location.search).get("scenario");
  const known = data.scenarios.some((item) => item.id === wanted);
  select.value = known ? wanted : (data.scenarios[0]?.id ?? "");
  if (!select.value) throw new Error("no bundled scenarios were found on the server");
  state.premadeId = select.value;
  await loadScenario(select.value);
}

async function loadScenario(id) {
  const token = ++state.requestToken;
  setBusy(false);
  statusEl.textContent = "Loading scenario…";
  statusEl.classList.remove("err");
  try {
    const response = await fetch(`/api/scenarios/${encodeURIComponent(id)}`);
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
    if (token !== state.requestToken) return;
    state.mode = "premade";
    state.premadeId = id;
    state.scenarioId = id;
    state.scenario = data;
    state.limits = data.limits || {};
    state.gridCandidates = [];
    state.gridRefresh = null;
    state.robustPlacements = [];
    state.lastCheck = null;
    statusEl.textContent = "";
    renderScenario();
    clearResults();
  } catch (err) {
    statusEl.classList.add("err");
    statusEl.textContent = err.message;
  }
}

function renderScenario(resetBase = true) {
  const d = state.scenario;
  if (!d) return;
  if (!isCustomMode()) $("scenario").value = d.id;
  $("scenarioName").textContent = d.name;
  $("scenarioDesc").textContent = `${d.description || "No description in the scenario file."} (${d.file})`;

  $("constraintList").innerHTML = CONSTRAINT_NAMES.map(([key, label]) => {
    const on = Boolean(d.constraints[key]);
    return `<span class="constraint ${on ? "on" : "off"}" title="${on ? "Enabled in this scenario" : "Not enabled in this scenario"}">
      <span class="dot"></span>${esc(label)} · ${on ? "enabled" : "off"}</span>`;
  }).join("");

  $("scenarioFacts").innerHTML = `
    <dt>Robot</dt><dd>${esc(d.robot)}</dd>
    <dt>Seam waypoints</dt><dd>${esc(d.waypoints)}</dd>
    <dt>Spin samples</dt><dd>${esc(d.seam.spin_samples)}</dd>
    <dt>Base grid</dt><dd>${esc(d.grid.count)} candidate${d.grid.count === 1 ? "" : "s"}</dd>
    <dt>Joint-limit margin</dt><dd>${(d.criteria.joint_limit_margin * 100).toFixed(0)} %</dd>
    <dt>Run seed</dt><dd>${esc(d.run.seed)}</dd>
    <dt>IK restarts</dt><dd>${esc(d.run.restarts)}</dd>`;

  // Base pose defaults: first grid pose.
  if (resetBase) {
    setBaseInputs({
      x_mm: d.grid.xs_m[0] * 1000,
      y_mm: d.grid.ys_m[0] * 1000,
      z_mm: d.grid.zs_m[0] * 1000,
      yaw_deg: d.grid.yaws_deg[0],
    });
  }

  renderConfig();
  setupRobustness();
  setupValidation();
  renderPlan();

  actionButtons.forEach((id) => {
    const button = $(id);
    button.dataset.off = id === "robustness" && !d.robustness ? "1" : id === "validation" && !d.validation ? "1" : "0";
    button.disabled = button.dataset.off === "1";
  });
}

function kv(rows) {
  return `<dl class="kv">${rows.map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join("")}</dl>`;
}

function vectorText(list) {
  if (!list) return "—";
  if (Array.isArray(list[0])) return list.map((row) => `[${row.map((v) => Number(v).toFixed(4)).join(", ")}]`).join(" ");
  return `[${list.map((v) => Number(v).toFixed(4)).join(", ")}]`;
}

function renderConfig() {
  const d = state.scenario;
  const blocks = [];

  const seamRows = [
    ["Waypoints (part frame, m)", vectorText(d.seam.waypoints_m)],
    ["Torch +Z axis", vectorText(d.seam.torch_axis)],
    ["Desired axis source", d.seam.desired_axis_source],
  ];
  if (d.seam.surface_normal) seamRows.push(["Surface normal", vectorText(d.seam.surface_normal)]);
  blocks.push(`
    <div class="configblock">
      <h3>Seam</h3>
      ${kv(seamRows)}
    </div>`);

  if (d.process && d.process.enabled) {
    const config = d.process.configuration || {};
    const rows = [["Summary", d.process.summary]];
    if (config.desired_work_angle_deg) rows.push(["Desired work angle (deg)", config.desired_work_angle_deg.map((v) => v.toFixed(2)).join(", ")]);
    if (config.desired_travel_angle_deg) rows.push(["Desired travel angle (deg)", config.desired_travel_angle_deg.map((v) => v.toFixed(2)).join(", ")]);
    rows.push(["Work tolerance (deg)", config.work_tolerance_deg]);
    rows.push(["Travel tolerance (deg)", config.travel_tolerance_deg]);
    rows.push(["Angle step (deg)", config.angle_step_deg === null || config.angle_step_deg === undefined ? "nominal + bounds" : config.angle_step_deg]);
    blocks.push(`
      <div class="configblock">
        <h3>Welding process orientation</h3>
        ${kv(rows)}
        <p class="hint">${esc(d.process.note || "")}</p>
      </div>`);
  } else {
    blocks.push(`
      <div class="configblock">
        <h3>Process orientation</h3>
        <p class="hint">No process block is active. Process orientation is not applicable.</p>
      </div>`);
  }

  if (d.collision && d.collision.enabled) {
    const sampling = d.collision.sampling || {};
    const fixtures = (d.collision.fixtures || [])
      .map((f) => `${f.name}: size [${f.size_m.join(", ")}] m at [${f.xyz_m.join(", ")}] m`)
      .join("; ") || "none";
    blocks.push(`
      <div class="configblock">
        <h3>Collision screening</h3>
        ${kv([
          ["Self-collision", d.collision.self_collision ? "enabled" : "off"],
          ["Sampling", `${sampling.adaptive ? "adaptive" : "uniform"}, resolution ${sampling.resolution_rad} rad`],
          ["Limits", `min ${sampling.min_resolution_rad} rad, max ${sampling.max_samples} samples, ${sampling.max_refinements} refinements`],
          ["Clearance threshold", `${(sampling.clearance_threshold_m * 1000).toFixed(0)} mm`],
          ["Fixtures", fixtures],
        ])}
        <p class="hint">${esc(d.collision.note || "")}</p>
      </div>`);
  } else {
    blocks.push(`
      <div class="configblock">
        <h3>Collision screening</h3>
        <p class="hint">Collision is not checked in this scenario.</p>
      </div>`);
  }

  const pathRows = d.path
    ? [["Max joint jump (deg)", d.path.max_joint_jump_deg], ["Seeds per layer", d.path.seeds_per_layer]]
    : [];
  blocks.push(`
    <div class="configblock">
      <h3>Path &amp; criteria</h3>
      ${d.path ? kv(pathRows) : '<p class="hint">Path continuity is not checked in this scenario.</p>'}
      ${kv([
        ["Required waypoint pass rate", `${(d.criteria.required_waypoint_pass_rate * 100).toFixed(0)} %`],
        ["Joint-limit margin", `${(d.criteria.joint_limit_margin * 100).toFixed(0)} %`],
        ["Run seed / restarts", `${d.run.seed} / ${d.run.restarts}`],
      ])}
    </div>`);

  blocks.push(`
    <div class="configblock">
      <h3>Base grid</h3>
      ${kv([
        ["x (m)", `${d.grid.xs_m[0]} … ${d.grid.xs_m[d.grid.xs_m.length - 1]} (step ${d.grid.step_m})`],
        ["y (m)", `${d.grid.ys_m[0]} … ${d.grid.ys_m[d.grid.ys_m.length - 1]}`],
        ["z (m)", `${d.grid.zs_m[0]} … ${d.grid.zs_m[d.grid.zs_m.length - 1]}`],
        ["yaw (deg)", `${d.grid.yaws_deg[0]} … ${d.grid.yaws_deg[d.grid.yaws_deg.length - 1]} (step ${d.grid.step_yaw_deg})`],
      ])}
    </div>`);

  $("configDetails").innerHTML = blocks.join("");
}

function setupRobustness() {
  const d = state.scenario;
  const box = $("robustnessBox");
  if (!d.robustness) {
    box.hidden = true;
    return;
  }
  box.hidden = false;
  const r = d.robustness;
  $("rtrials").value = r.trials;
  $("rtrials").max = state.limits.max_trials;
  $("rseed").value = r.seed;
  $("rplace").value = r.max_placements;
  $("rplace").max = state.limits.max_robustness_placements;
  $("rcollision").checked = Boolean(r.collision);
  if (d.collision === null || !d.collision?.enabled) {
    $("rcollision").checked = false;
    $("rcollision").disabled = true;
  } else {
    $("rcollision").disabled = false;
  }
  updateRobustNote();
}

function updateRobustNote() {
  const d = state.scenario;
  if (!d || !d.robustness) return;
  const note = $("robustNote");
  const limit = state.limits.max_trials;
  const collisionOn = $("rcollision").checked && d.robustness.collision !== null;
  const parts = [];
  if (d.robustness.trials > limit) {
    note.className = "hint err";
    parts.push(
      `This scenario asks for ${d.robustness.trials} trials. This server allows at most ${limit} per request. Lower the trial count to run it here; the server will not reduce it for you.`
    );
  } else {
    note.className = "hint";
    parts.push(`The scenario configures ${d.robustness.trials} trial${d.robustness.trials === 1 ? "" : "s"} per tested placement.`);
  }
  if (collisionOn) {
    parts.push("Collision-enabled trials run the sampled path collision check in every trial and can take several minutes. No completion percentage is shown.");
  } else {
    parts.push("Kinematic-only trials skip collision checks and run much faster.");
  }
  parts.push(`Server limit: ${limit} trials and ${state.limits.max_robustness_placements} placement(s) per request.`);
  note.textContent = parts.join(" ");
}

function setupValidation() {
  const d = state.scenario;
  const box = $("validationBox");
  if (!d.validation) {
    box.hidden = true;
    return;
  }
  box.hidden = false;
  $("dfactor").value = d.validation.dense_factor;
  $("dplace").value = d.validation.max_placements;
  $("dplace").max = state.limits.max_dense_placements;
  const note = $("validationNote");
  if (d.validation.max_placements > state.limits.max_dense_placements) {
    note.className = "hint err";
    note.textContent = `This scenario checks up to ${d.validation.max_placements} placements. This server allows at most ${state.limits.max_dense_placements} per request. Lower Max placements to run it here.`;
  } else {
    note.className = "hint";
    note.textContent = `Dense factor ${d.validation.dense_factor} inserts ${d.validation.dense_factor - 1} extra waypoint(s) per seam segment. A pass is evidence at this spacing, not a proof.`;
  }
}

// ---------------------------------------------------------------- plan view

function baseFromInputs() {
  const ids = isCustomMode()
    ? ["wcBaseX", "wcBaseY", "wcBaseZ", "wcBaseYaw"]
    : ["bx", "by", "bz", "byaw"];
  return {
    x_mm: Number($(ids[0])?.value) || 0,
    y_mm: Number($(ids[1])?.value) || 0,
    z_mm: Number($(ids[2])?.value) || 0,
    yaw_deg: Number($(ids[3])?.value) || 0,
  };
}

function cellStatusOf(items) {
  if (!items.length) return UNEVALUATED;
  const statuses = items.map((item) => item.status || (item.feasible ? FEASIBLE : KINEMATIC_FAILURE));
  if (statuses.includes(FEASIBLE)) return FEASIBLE;
  if (statuses.includes(COLLISION_FAILURE)) return COLLISION_FAILURE;
  if (statuses.includes(ORIENTATION_FAILURE)) return ORIENTATION_FAILURE;
  if (statuses.includes(KINEMATIC_FAILURE)) return KINEMATIC_FAILURE;
  return UNEVALUATED;
}

function renderPlan() {
  if (isCustomMode()) {
    if (typeof window.renderCustomPreview === "function") window.renderCustomPreview();
    return;
  }
  const d = state.scenario;
  const svg = $("plan");
  if (!d || !d.plot) {
    svg.innerHTML = "";
    return;
  }
  const plot = d.plot;
  const base = baseFromInputs();
  const bx = base.x_mm / 1000;
  const by = base.y_mm / 1000;
  const reach = Number(plot.reach_m) || 0;
  const showReach = $("showReach").checked;

  const points = [];
  plot.seam_world_m.forEach((p) => points.push([p[0], p[1]]));
  plot.fixtures.forEach((f) => f.footprint_m.forEach((p) => points.push([p[0], p[1]])));
  d.grid.xs_m.forEach((x) => d.grid.ys_m.forEach((y) => points.push([x, y])));
  if (Number.isFinite(bx) && Number.isFinite(by)) points.push([bx, by]);
  if (showReach && Number.isFinite(bx) && Number.isFinite(by) && reach > 0) {
    points.push([bx - reach, by - reach], [bx + reach, by + reach]);
  }

  let minX = Math.min(...points.map((p) => p[0]));
  let maxX = Math.max(...points.map((p) => p[0]));
  let minY = Math.min(...points.map((p) => p[1]));
  let maxY = Math.max(...points.map((p) => p[1]));

  const W = 720;
  const H = 420;
  const pad = 34;
  const aspect = (W - 2 * pad) / (H - 2 * pad);
  const centreX = (minX + maxX) / 2;
  const centreY = (minY + maxY) / 2;
  let spanX = Math.max(maxX - minX, 0.2) * 1.2;
  let spanY = Math.max(maxY - minY, 0.2) * 1.2;
  if (spanX / spanY > aspect) spanY = spanX / aspect;
  else spanX = spanY * aspect;
  minX = centreX - spanX / 2;
  maxX = centreX + spanX / 2;
  minY = centreY - spanY / 2;
  maxY = centreY + spanY / 2;
  const scale = Math.min((W - 2 * pad) / (maxX - minX), (H - 2 * pad) / (maxY - minY));
  const drawW = (maxX - minX) * scale;
  const drawH = (maxY - minY) * scale;
  const ox = (W - drawW) / 2;
  const oy = (H - drawH) / 2;
  const X = (x) => ox + (x - minX) * scale;
  const Y = (y) => oy + drawH - (y - minY) * scale;

  const byCell = new Map();
  state.gridCandidates.forEach((c) => {
    const key = `${c.x_mm}|${c.y_mm}`;
    if (!byCell.has(key)) byCell.set(key, []);
    byCell.get(key).push(c);
  });

  const parts = [];
  // Frame
  parts.push(`<rect x="${ox}" y="${oy}" width="${drawW}" height="${drawH}" fill="#ffffff" stroke="#e2e8f0"/>`);

  // Fixtures
  plot.fixtures.forEach((f) => {
    const pts = f.footprint_m.map((p) => `${X(p[0]).toFixed(1)},${Y(p[1]).toFixed(1)}`).join(" ");
    const cx = f.footprint_m.reduce((sum, p) => sum + p[0], 0) / f.footprint_m.length;
    const cy = f.footprint_m.reduce((sum, p) => sum + p[1], 0) / f.footprint_m.length;
    parts.push(`<polygon points="${pts}" fill="#e2e8f0" stroke="#64748b" stroke-width="1.2"/>`);
    parts.push(`<text x="${X(cx).toFixed(1)}" y="${Y(cy).toFixed(1)}" text-anchor="middle" font-size="11" fill="#475569">${esc(f.name)}</text>`);
  });

  // Base grid cells
  const cellSize = 9;
  d.grid.xs_m.forEach((x) => {
    d.grid.ys_m.forEach((y) => {
      const items = byCell.get(`${(x * 1000).toFixed(0)}|${(y * 1000).toFixed(0)}`) ||
        byCell.get(`${(x * 1000).toFixed(0)}|${(y * 1000).toFixed(0)}.0`) || [];
      const status = items.length ? cellStatusOf(items) : UNEVALUATED;
      const fill = items.length ? SWATCH[status] : "#ffffff";
      const stroke = items.length ? SWATCH[status] : "#94a3b8";
      parts.push(
        `<rect x="${(X(x) - cellSize / 2).toFixed(1)}" y="${(Y(y) - cellSize / 2).toFixed(1)}" width="${cellSize}" height="${cellSize}" fill="${fill}" stroke="${stroke}" stroke-width="1"/>`
      );
    });
  });

  // Reach circle around the selected base
  if (showReach && reach > 0) {
    parts.push(
      `<circle cx="${X(bx).toFixed(1)}" cy="${Y(by).toFixed(1)}" r="${(reach * scale).toFixed(1)}" fill="none" stroke="#1d4ed8" stroke-width="1.2" stroke-dasharray="6 5" opacity="0.55"/>`
    );
  }

  // Seam path with travel arrow
  if (plot.seam_world_m.length > 1) {
    const pts = plot.seam_world_m.map((p) => `${X(p[0]).toFixed(1)},${Y(p[1]).toFixed(1)}`).join(" ");
    parts.push(`<polyline points="${pts}" fill="none" stroke="#0f172a" stroke-width="2.4" marker-end="url(#seamArrow)"/>`);
  }
  plot.seam_world_m.forEach((p, index) => {
    parts.push(`<circle cx="${X(p[0]).toFixed(1)}" cy="${Y(p[1]).toFixed(1)}" r="4" fill="#0f172a" stroke="#ffffff" stroke-width="1.5"/>`);
    parts.push(`<text x="${(X(p[0]) + 7).toFixed(1)}" y="${(Y(p[1]) - 7).toFixed(1)}" font-size="11" font-weight="600" fill="#0f172a">${index + 1}</text>`);
  });

  // Selected base marker
  if (Number.isFinite(bx) && Number.isFinite(by)) {
    const sx = X(bx);
    const sy = Y(by);
    parts.push(`<polygon points="${sx},${sy - 8} ${sx - 7},${sy + 6} ${sx + 7},${sy + 6}" fill="#1d4ed8" stroke="#ffffff" stroke-width="1.5"/>`);
    parts.push(`<text x="${(sx + 10).toFixed(1)}" y="${(sy + 14).toFixed(1)}" font-size="11" font-weight="600" fill="#1d4ed8">base (${bx.toFixed(2)}, ${by.toFixed(2)}) m</text>`);
  }

  // Axis hints
  parts.push(`<text x="${(ox + 8).toFixed(1)}" y="${(oy + 16).toFixed(1)}" font-size="11" fill="#64748b">y ↑ (m)   x → (m)</text>`);
  parts.push(`<text x="${(ox + drawW).toFixed(1)}" y="${(oy + drawH + 18).toFixed(1)}" text-anchor="end" font-size="11" fill="#64748b">x: ${minX.toFixed(2)} … ${maxX.toFixed(2)} m</text>`);
  parts.push(`<text x="${ox.toFixed(1)}" y="${(oy + drawH + 18).toFixed(1)}" font-size="11" fill="#64748b">y: ${minY.toFixed(2)} … ${maxY.toFixed(2)} m</text>`);

  const defs = `<defs><marker id="seamArrow" markerWidth="9" markerHeight="9" refX="7" refY="3" orient="auto"><path d="M0,0 L7,3 L0,6" fill="#0f172a"/></marker></defs>`;
  svg.setAttribute("viewBox", `0 0 ${W} ${H}`);
  svg.innerHTML = defs + parts.join("");

  $("planNote").textContent = `${plot.top_view_note} ${
    showReach
      ? `Dashed circle: sampled maximum reach (${reach.toFixed(2)} m) around the selected base.`
      : `Show reach radius displays the sampled maximum reach (${reach.toFixed(2)} m) around the selected base.`
  } Off-grid base values are allowed for single placement checks.`;
  $("planLegend").innerHTML = [
    `<span><i style="background:#0f172a"></i>seam waypoints (travel arrow)</span>`,
    `<span><i style="background:#cbd5e1;border:1px solid #64748b"></i>fixture footprint</span>`,
    `<span><i style="background:#1d4ed8"></i>selected base</span>`,
    ...LEGEND.slice(0, 4).map(([status, text]) => `<span><i style="background:${SWATCH[status]}"></i>grid cell: ${esc(text)}</span>`),
  ].join("");
}

// ---------------------------------------------------------------- check result

function robustStatusFor(pose) {
  if (!state.robustPlacements.length) return "not_evaluated";
  const match = state.robustPlacements.find(
    (p) =>
      Math.abs(p.x_mm - pose.x_mm) <= 0.06 &&
      Math.abs(p.y_mm - pose.y_mm) <= 0.06 &&
      Math.abs(p.yaw_deg - pose.yaw_deg) <= 0.06 &&
      Math.abs((p.z_mm ?? pose.z_mm) - pose.z_mm) <= 0.06
  );
  if (!match) return "not_evaluated";
  return match.verdict === "pass" ? "passed" : "failed";
}

function checksTable(record) {
  const checks = { ...(record.checks || {}), robustness: robustStatusFor(record) };
  return `<table class="checks">
    <thead><tr><th>Check</th><th>Status</th><th>What it means here</th></tr></thead>
    <tbody>
      ${CHECK_NAMES.map(([key, label]) => {
        const status = checks[key] || "not_evaluated";
        return `<tr><td>${esc(label)}</td><td>${checkBadge(status)}</td><td class="muted">${esc(checkMeaning(key, status, record))}</td></tr>`;
      }).join("")}
    </tbody>
  </table>`;
}

function checkMeaning(key, status, record) {
  if (status === "not_applicable") return "This scenario has no process block.";
  if (status === "not_checked") return key === "path_continuity" ? "Path continuity is off or was not reached." : "This check is off in this scenario or was not reached before an earlier failure.";
  if (status === "not_evaluated") return key === "robustness" ? "No robustness run tested this pose yet." : "No result.";
  if (status === "failed") {
    const found = (record.failures || []).find((f) => reasonCodeForCheck(key) === f.reason || (key === "collision" && (record.collisions || []).length));
    if (found) return `Waypoint ${found.index + 1}: ${reasonText(found.reason)}.`;
    if (key === "collision" && (record.collisions || []).length) return "Colliding pairs are listed below.";
    return "Blocked by this check.";
  }
  if (key === "collision" && record.collision_checked) {
    const samples = record.collision_samples || 0;
    const refined = record.collision_refined_samples || 0;
    return `No collision at ${samples} checked state${samples === 1 ? "" : "s"}${refined ? ` (${refined} from refinement)` : ""}. Sampled, not continuous.`;
  }
  if (key === "path_continuity" && record.max_joint_step_deg !== null && record.max_joint_step_deg !== undefined) {
    return `A continuous path exists; largest joint step ${record.max_joint_step_deg.toFixed(3)} deg.`;
  }
  if (key === "process_orientation") return "Tool +Z axis met the sampled welding orientation limits at every waypoint.";
  if (key === "kinematics") return "Every waypoint had an IK solution inside the joint limits.";
  if (key === "joint_limits") return "Every solved joint stayed inside the shrunken limits.";
  if (key === "robustness") return "The robustness trials for this placement reached the required pass rate.";
  return "Passed.";
}

function reasonCodeForCheck(key) {
  return {
    kinematics: "unreachable",
    joint_limits: "joint_limit",
    path_continuity: "discontinuous",
    process_orientation: "orientation",
    collision: "collision",
  }[key];
}

function failureList(record) {
  const items = (record.failures || [])
    .map(
      (f) => `<li>Waypoint <b>${f.index + 1}</b>: ${esc(reasonText(f.reason))}.${
        f.detail ? `<span class="detail">${esc(f.detail)}</span>` : ""
      }</li>`
    )
    .join("");
  const collisions = (record.collisions || [])
    .map((pair) => `<li>${esc(describeCollision(pair))}</li>`)
    .join("");
  let html = "";
  if (items) html += `<h3>Failures and affected waypoints</h3><ul class="failures">${items}</ul>`;
  if (collisions) html += `<h3>Colliding pairs</h3><ul class="failures">${collisions}</ul>`;
  return html;
}

function metricCards(record) {
  const collisionNote = record.collision_checked
    ? (record.collision_refined_samples
        ? `path and waypoints; ${record.collision_refined_samples} refined samples`
        : "path and waypoints; sampled, not continuous")
    : "Collision not checked";
  const clearance = record.min_clearance_m;
  const cards = [
    ["Reach", pct(record.reach_fraction), "closest waypoint, of sampled max"],
    ["Joint margin", pct(record.joint_margin), "closest joint to its limit"],
    ["Manipulability", fixed(record.min_manipulability, 3), "Yoshikawa, reported only"],
    ["Max joint step", fixed(record.max_joint_step_deg, 2, "°"), record.max_joint_step_deg === null || record.max_joint_step_deg === undefined ? "only reported with path continuity" : "largest step along the path"],
    ["Collision samples", record.collision_checked ? String(record.collision_samples || 0) : "—", collisionNote],
    [
      "Closest clearance",
      clearance === null || clearance === undefined ? "—" : `${(clearance * 1000).toFixed(1)} mm`,
      record.closest_pair ? describeCollision(record.closest_pair) : "minimum over checked states",
    ],
  ];
  return `<div class="metrics">${cards
    .map(
      ([key, value, note]) =>
        `<div class="metric"><span class="k">${esc(key)}</span><span class="v">${esc(value)}</span><span class="n">${esc(note)}</span></div>`
    )
    .join("")}</div>`;
}

function renderCheck(data, seconds) {
  const record = data.result;
  state.lastCheck = { data, seconds };
  const ok = record.feasible;
  const status = record.status;
  const notes = [];
  notes.push(`Path continuity: ${data.path_enabled ? "checked" : "not checked"}.`);
  notes.push(`Welding orientation: ${data.process_enabled ? "checked" : "not applicable"}.`);
  notes.push(`Collision: ${data.collision_enabled ? `checked (${esc(data.collision_sampling || "sampled")})` : "not checked"}.`);
  $("checkResult").innerHTML = `
    <div class="card">
      <div class="runhead">
        <h2>Placement result <span class="meta">base x ${record.x_mm.toFixed(0)}, y ${record.y_mm.toFixed(0)}, z ${record.z_mm.toFixed(0)} mm, yaw ${record.yaw_deg.toFixed(1)}°</span></h2>
        <span class="meta">server ${seconds.toFixed(1)} s</span>
      </div>
      <div class="verdict ${ok ? "ok" : "bad"}" style="margin-top:12px">
        <span class="dot"></span>
        <span>${ok ? "Feasible" : esc(statusText(status))}</span>
        <span class="meta">${(record.pass_rate * 100).toFixed(0)} % of waypoints pass (needs ${(record.required_pass_rate * 100).toFixed(0)} %)</span>
      </div>
      ${checksTable(record)}
      ${failureList(record)}
      ${metricCards(record)}
      <p class="hint">${notes.join(" ")}</p>
    </div>`;
  showEmpty(false);
}

async function checkBase() {
  let base;
  const ids = isCustomMode()
    ? ["wcBaseX", "wcBaseY", "wcBaseZ", "wcBaseYaw"]
    : ["bx", "by", "bz", "byaw"];
  try {
    base = {
      x_mm: num(ids[0]),
      y_mm: num(ids[1]),
      z_mm: num(ids[2]),
      yaw_deg: num(ids[3]),
    };
  } catch (err) {
    showError(err.message);
    return;
  }
  await evaluatePose(base);
}

async function evaluatePose(base, scroll = false) {
  if (!state.scenarioId) return;
  let basePayload;
  try {
    basePayload = payloadBase();
  } catch (err) {
    showError(err.message);
    return;
  }
  setBusy(true, "Evaluating placement");
  const started = performance.now();
  try {
    const response = await fetch("/api/evaluate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ...basePayload, base }),
    });
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
    setBusy(false);
    renderCheck(data, (performance.now() - started) / 1000);
    if (scroll) $("checkResult").scrollIntoView({ behavior: "smooth", block: "nearest" });
  } catch (err) {
    setBusy(false);
    showError(err.message);
  }
}

// ---------------------------------------------------------------- grid search

function searchView(body) {
  const d = state.scenario;
  $("gridResult").innerHTML = `
    <div class="card">
      <div class="runhead">
        <h2 id="runTitle">Searching the grid…</h2>
        <span class="meta" id="runClock">0.0 s</span>
      </div>
      <div class="bar" id="runBarWrap" role="progressbar" aria-valuemin="0" aria-valuemax="100" aria-valuenow="0"><i id="runBar"></i></div>
      <div class="runstats">
        <span><b id="runDone">0</b> of <span id="runTotal">?</span> bases checked</span>
        <span class="oktext"><b id="runFeasible">0</b> feasible</span>
        <span class="badtext"><b id="runCollision">0</b> collision</span>
        <span class="badtext"><b id="runOrientation">0</b> orientation</span>
        <span class="muted"><b id="runKinematic">0</b> kinematic / path</span>
        <span id="runBest" class="muted">best so far: —</span>
      </div>
      <p class="hint" id="heatMode"></p>
      <div class="heatwrap">
        <canvas id="heat" tabindex="0" role="img" aria-label="Base placement grid. Click a cell to read its result."></canvas>
        <p id="heatEmpty" class="hint">The grid paints as candidates finish.</p>
      </div>
      <div class="gridbar">
        <div class="legend" id="heatLegend"></div>
        <label class="overlay">Colour by
          <select id="heatMetric">
            <option value="outcome">Outcome</option>
            <option value="manipulability">Manipulability</option>
          </select>
        </label>
      </div>
      <div id="cellDetail" class="celldetail" hidden></div>
      <h3>Feasible bases</h3>
      <div id="runTable"><p class="hint">No candidate has passed every check yet.</p></div>
      <p class="hint" id="gridSettings"></p>
    </div>`;

  const candidates = [];
  const feasible = [];
  const byCell = new Map();
  let selectedKey = null;
  let metric = "outcome";
  const started = performance.now();
  let total = 0;
  let done = 0;
  let lastPaint = 0;
  let collisionCount = 0;
  let orientationCount = 0;
  let kinematicCount = 0;
  const tick = setInterval(() => {
    $("runClock").textContent = `${((performance.now() - started) / 1000).toFixed(1)} s`;
  }, 100);

  function cellKey(candidate) {
    return `${candidate.x_mm}|${candidate.y_mm}`;
  }

  function legendHtml() {
    if (metric === "manipulability") {
      return `<span><i class="sw-low"></i>low</span><span><i class="sw-high"></i>high</span><span><i class="sw-none"></i>no feasible candidate</span>`;
    }
    return LEGEND.map(([status, text]) => `<span><i style="background:${SWATCH[status]}"></i>${esc(text)}</span>`).join("");
  }

  function paint(force) {
    const now = performance.now();
    if (!force && now - lastPaint < 120) return;
    lastPaint = now;
    $("heatEmpty").hidden = candidates.length > 0;
    $("heatLegend").innerHTML = legendHtml();
    drawHeat(candidates, { metric, selectedKey });
    renderBest(feasible);
    if (selectedKey) renderDetail(selectedKey);
  }

  function select(key) {
    selectedKey = selectedKey === key ? null : key;
    paint(true);
  }

  function onClick(event) {
    const canvas = $("heat");
    const layout = canvas._layout;
    if (!layout) return;
    const rect = canvas.getBoundingClientRect();
    const column = Math.floor((event.clientX - rect.left - layout.pad.left) / layout.cell);
    const row = Math.floor((event.clientY - rect.top - layout.pad.top) / layout.cell);
    if (column < 0 || row < 0 || column >= layout.xs.length || row >= layout.ys.length) return;
    select(`${layout.xs[column]}|${layout.ys[row]}`);
  }

  function onKey(event) {
    if (event.key === "Escape" && selectedKey) select(selectedKey);
  }

  function inspectPose(base, label) {
    setBaseInputs(base);
    renderPlan();
    evaluatePose(
      { x_mm: base.x_mm, y_mm: base.y_mm, z_mm: base.z_mm ?? 0, yaw_deg: base.yaw_deg ?? 0 },
      true
    );
  }

  function detailBadge(value) {
    const map = {
      passed: ["passed", "passed"],
      failed: ["failed", "failed"],
      not_checked: ["not_checked", "not checked"],
      not_applicable: ["not_applicable", "not applicable"],
      not_evaluated: ["not_evaluated", "not evaluated"],
    };
    const [cls, text] = map[value] || ["not_evaluated", "not evaluated"];
    return `<span class="chk chk-${cls}">${text}</span>`;
  }

  function renderDetail(key) {
    const host = $("cellDetail");
    const items = (byCell.get(key) || []).slice().sort((a, b) => a.yaw_deg - b.yaw_deg);
    const [x, y] = key.split("|");
    host.hidden = false;
    if (!items.length) {
      host.innerHTML = `<h3>Base x ${esc(Number(x).toFixed(0))}, y ${esc(Number(y).toFixed(0))} mm</h3><p class="hint">Not evaluated yet.</p>`;
      return;
    }
    const rows = items
      .map((item) => {
        const checks = item.checks || {};
        const failures = (item.failures || [])
          .map((f) => `<li>waypoint ${f.index + 1}: ${esc(reasonText(f.reason))}</li>`)
          .join("");
        const collisions = (item.collisions || [])
          .map((pair) => `<li>${esc(describeCollision(pair))}</li>`)
          .join("");
        const detail = failures || collisions ? `<ul class="failures">${failures}${collisions}</ul>` : "";
        const robust = robustStatusFor(item);
        return `<tr class="rowsel">
            <td>${item.yaw_deg.toFixed(0)}°</td>
            <td>${tag(item.status)}</td>
            <td>${pct(item.pass_rate)}</td>
            <td>${detailBadge(checks.path_continuity)}</td>
            <td>${detailBadge(checks.process_orientation)}</td>
            <td>${detailBadge(checks.collision)}</td>
            <td>${detailBadge(robust)}</td>
            <td>${pct(item.reach_fraction)}</td>
            <td>${pct(item.joint_margin)}</td>
            <td>${fixed(item.min_manipulability, 3)}</td>
            <td><button type="button" class="inspect" data-yaw="${esc(item.yaw_deg)}">Inspect</button></td>
          </tr>
          ${detail ? `<tr class="detailrow"><td colspan="11">${detail}</td></tr>` : ""}`;
      })
      .join("");
    const collisionChecked = items.some((item) => item.collision_checked);
    const samples = Math.max(0, ...items.map((item) => item.collision_samples || 0));
    const refined = Math.max(0, ...items.map((item) => item.collision_refined_samples || 0));
    const clearance = items
      .map((item) => item.min_clearance_m)
      .filter((value) => value !== null && value !== undefined);
    const sampling = collisionChecked
      ? `Collision checked for this cell · up to ${samples} path sample${samples === 1 ? "" : "s"}` +
        (refined ? ` (${refined} from refinement)` : "") +
        (clearance.length ? ` · closest ${(Math.min(...clearance) * 1000).toFixed(1)} mm` : "")
      : "Collision is not checked for this cell.";
    host.innerHTML = `
      <h3>Base x ${esc(Number(x).toFixed(0))}, y ${esc(Number(y).toFixed(0))} mm · ${items.length} yaw${items.length === 1 ? "" : "s"} checked</h3>
      <table>
        <thead><tr><th>yaw</th><th>outcome</th><th>pass</th><th>path</th><th>process</th>
        <th>collision</th><th>robust.</th><th>reach</th><th>joint margin</th><th>manip.</th><th></th></tr></thead>
        <tbody>${rows}</tbody>
      </table>
      <p class="hint">${esc(sampling)}</p>
      <p class="hint">Press <b>Inspect</b> to evaluate that single placement with full explanations.</p>`;
    host.querySelectorAll("button.inspect").forEach((button) => {
      button.addEventListener("click", () => {
        const yaw = Number(button.dataset.yaw);
        const item = items.find((entry) => Math.abs(entry.yaw_deg - yaw) < 1e-6);
        if (item) inspectPose(item, "cell");
      });
    });
  }

  $("heatMetric").addEventListener("change", (event) => {
    metric = event.target.value;
    paint(true);
  });
  $("heat").addEventListener("click", onClick);
  $("heat").addEventListener("keydown", onKey);

  function renderBest(list) {
    const host = $("runTable");
    if (!host) return;
    if (!list.length) {
      host.innerHTML = `<p class="hint">No candidate has passed every check yet.</p>`;
      return;
    }
    const rows = [...list]
      .sort((a, b) => (b.min_manipulability ?? 0) - (a.min_manipulability ?? 0))
      .slice(0, 8)
      .map(
        (c) => `<tr><td>${c.x_mm.toFixed(0)}</td><td>${c.y_mm.toFixed(0)}</td><td>${c.z_mm.toFixed(0)}</td><td>${c.yaw_deg.toFixed(0)}</td>
          <td>${pct(c.reach_fraction)}</td><td>${pct(c.joint_margin)}</td>
          <td>${(c.min_manipulability ?? 0).toFixed(3)}</td>
          <td><button type="button" class="inspect" data-x="${esc(c.x_mm)}" data-y="${esc(c.y_mm)}" data-z="${esc(c.z_mm)}" data-yaw="${esc(c.yaw_deg)}">Inspect</button></td></tr>`
      )
      .join("");
    host.innerHTML = `<table>
        <thead><tr><th>x (mm)</th><th>y (mm)</th><th>z (mm)</th><th>yaw (°)</th><th>reach</th>
        <th>joint margin</th><th>manip.</th><th></th></tr></thead>
        <tbody>${rows}</tbody></table>`;
    host.querySelectorAll("button.inspect").forEach((button) => {
      button.addEventListener("click", () => {
        inspectPose({
          x_mm: Number(button.dataset.x),
          y_mm: Number(button.dataset.y),
          z_mm: Number(button.dataset.z),
          yaw_deg: Number(button.dataset.yaw),
        });
      });
    });
  }

  paint(true);

  return {
    start(event) {
      total = event.count;
      $("runTotal").textContent = countText(total);
      const bits = [];
      bits.push(event.path_enabled ? "Path continuity is checked." : "Path continuity is not checked.");
      bits.push(
        event.process_enabled
          ? `Welding orientation is checked (${event.process_summary || "process limits"}).`
          : "Welding orientation is not applicable."
      );
      bits.push(
        event.collision_enabled
          ? `Collision is checked (${event.collision_sampling || "sampled path"}). Colliding pairs appear when you select a cell.`
          : "Collision is not checked."
      );
      $("heatMode").textContent = bits.join(" ");
      const d = state.scenario;
      const settings = [
        `base z ${(d.grid.zs_m[0] * 1000).toFixed(0)} mm`,
        `margin ${(d.criteria.joint_limit_margin * 100).toFixed(0)} %`,
        `${d.waypoints} waypoints`,
        `${d.seam.spin_samples} spin samples`,
        `${d.run.restarts} IK restarts`,
        `seed ${d.run.seed}`,
      ];
      if (d.path) settings.push(`max joint jump ${d.path.max_joint_jump_deg}°`);
      $("gridSettings").textContent = settings.join(" · ");
    },
    candidate(event) {
      const item = event.candidate;
      done = event.done;
      candidates.push(item);
      state.gridCandidates = candidates;
      const key = cellKey(item);
      if (!byCell.has(key)) byCell.set(key, []);
      byCell.get(key).push(item);
      $("runDone").textContent = done;
      if (total) {
        const percent = (done / total) * 100;
        $("runBar").style.width = `${percent}%`;
        $("runBarWrap").setAttribute("aria-valuenow", percent.toFixed(0));
      }
      if (item.feasible) {
        feasible.push(item);
        $("runFeasible").textContent = feasible.length;
        const best = feasible.reduce((a, b) =>
          (b.min_manipulability ?? 0) > (a.min_manipulability ?? 0) ? b : a
        );
        $("runBest").textContent = `best so far: x ${best.x_mm.toFixed(0)}, y ${best.y_mm.toFixed(0)} mm`;
      } else if (item.status === COLLISION_FAILURE) {
        collisionCount += 1;
        $("runCollision").textContent = collisionCount;
      } else if (item.status === ORIENTATION_FAILURE) {
        orientationCount += 1;
        $("runOrientation").textContent = orientationCount;
      } else {
        kinematicCount += 1;
        $("runKinematic").textContent = kinematicCount;
      }
      paint(false);
    },
    done(event) {
      clearInterval(tick);
      const seconds = event.runtime_s ?? (performance.now() - started) / 1000;
      $("runClock").textContent = `${seconds.toFixed(1)} s`;
      $("runTitle").textContent = `${feasible.length} of ${total} bases feasible`;
      paint(true);
      renderPlan();
    },
    fail(message) {
      clearInterval(tick);
      $("runTitle").textContent = "Search stopped";
      $("gridResult").insertAdjacentHTML("afterbegin", `<div class="errorbox" style="margin-bottom:10px">${esc(message)}</div>`);
      showError(message);
    },
    refresh() {
      paint(true);
    },
  };
}

function countText(value) {
  return String(value);
}

async function searchGrid() {
  if (!state.scenarioId) return;
  let scenarioPayload;
  try {
    scenarioPayload = payloadBase();
  } catch (err) {
    showError(err.message);
    return;
  }
  setBusy(true, "Searching the grid");
  const view = searchView();
  state.gridRefresh = () => view.refresh();
  showEmpty(false);
  const token = state.requestToken;
  try {
    const response = await fetch("/api/grid", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(scenarioPayload),
    });
    if (!response.ok) {
      const data = await response.json().catch(() => ({}));
      throw new Error(data.error || `server returned ${response.status}`);
    }
    const reader = response.body.getReader();
    const decoder = new TextDecoder();
    let buffer = "";
    for (;;) {
      const { value, done } = await reader.read();
      if (done) break;
      buffer += decoder.decode(value, { stream: true });
      let newline;
      while ((newline = buffer.indexOf("\n")) >= 0) {
        const line = buffer.slice(0, newline).trim();
        buffer = buffer.slice(newline + 1);
        if (!line) continue;
        const event = JSON.parse(line);
        if (event.type === "start") view.start(event);
        else if (event.type === "candidate") view.candidate(event);
        else if (event.type === "done") view.done(event);
        else if (event.type === "error") throw new Error(event.error);
      }
    }
    setBusy(false);
  } catch (err) {
    setBusy(false);
    view.fail(err.message);
  }
}

// ---------------------------------------------------------------- robustness

async function runRobustness() {
  if (!state.scenarioId || !state.scenario?.robustness) return;
  let trials;
  let seed;
  let maxPlacements;
  const custom = isCustomMode();
  try {
    trials = integer(custom ? "wcRobTrials" : "rtrials");
    seed = integer(custom ? "wcRobSeed" : "rseed");
    maxPlacements = integer(custom ? "wcRobPlacements" : "rplace");
  } catch (err) {
    showError(err.message);
    return;
  }
  if (trials < 1) {
    showError("Trials must be at least 1.");
    return;
  }
  if (trials > state.limits.max_trials) {
    showError(
      `Requested ${trials} trials; this server allows at most ${state.limits.max_trials}. Lower the trial count; the server will not reduce it silently.`
    );
    return;
  }
  if (seed < 0) {
    showError("Seed must be 0 or more.");
    return;
  }
  if (maxPlacements < 1 || maxPlacements > state.limits.max_robustness_placements) {
    showError(`Placements must be between 1 and ${state.limits.max_robustness_placements} on this server.`);
    return;
  }
  const collision = (custom ? $("wcRobCollision") : $("rcollision")).checked;
  let scenarioPayload;
  try {
    scenarioPayload = payloadBase();
  } catch (err) {
    showError(err.message);
    return;
  }
  setBusy(true, "Running robustness trials");
  showEmpty(false);
  try {
    const response = await fetch("/api/robustness", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        ...scenarioPayload,
        trials,
        seed,
        max_placements: maxPlacements,
        collision,
      }),
    });
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
    setBusy(false);
    renderRobustness(data);
    if (state.gridRefresh) state.gridRefresh();
    if (state.lastCheck) renderCheck(state.lastCheck.data, state.lastCheck.seconds);
  } catch (err) {
    setBusy(false);
    showError(err.message);
  }
}

function renderRobustness(data) {
  const r = data.robustness;
  const placements = r.placements || [];
  state.robustPlacements = placements.map((p) => ({
    x_mm: p.x_m * 1000,
    y_mm: p.y_m * 1000,
    z_mm: p.z_m * 1000,
    yaw_deg: p.yaw_deg,
    verdict: p.verdict,
  }));
  const totalTrials = placements.reduce((sum, p) => sum + p.trials, 0);
  const totalSuccesses = placements.reduce((sum, p) => sum + p.successes, 0);
  const totalRate = totalTrials ? totalSuccesses / totalTrials : null;

  const placementRows = placements
    .map((p) => {
      const interval = p.success_rate_interval;
      return `<tr>
        <td>${p.x_m.toFixed(3)}</td><td>${p.y_m.toFixed(3)}</td><td>${p.z_m.toFixed(3)}</td><td>${p.yaw_deg.toFixed(1)}°</td>
        <td>${p.successes} / ${p.trials}</td>
        <td>${(p.success_rate * 100).toFixed(1)} %</td>
        <td>${(interval.low * 100).toFixed(1)} % – ${(interval.high * 100).toFixed(1)} %</td>
        <td><span class="tag ${p.verdict === "pass" ? FEASIBLE : COLLISION_FAILURE}">${esc(p.verdict)}</span></td>
        <td>${p.collision_enabled ? p.collision_samples : "—"}</td>
        <td>${p.runtime_s.toFixed(2)} s</td>
      </tr>`;
    })
    .join("");

  const categoryRows = CATEGORY_NAMES.map(([key, label]) => {
    const entry = (r.failure_categories || {})[key] || { count: 0, percent: 0 };
    return `<tr><td>${esc(label)}</td><td>${entry.count}</td><td>${Number(entry.percent).toFixed(1)} %</td></tr>`;
  }).join("");

  const rangeText = (ranges) => {
    if (!ranges) return "none";
    const parts = [];
    (ranges.xyz_m || []).forEach((pair, index) => {
      if (pair[0] !== 0 || pair[1] !== 0) parts.push(`${["x", "y", "z"][index]} ${pair[0]}..${pair[1]} m`);
    });
    (ranges.rpy_deg || []).forEach((pair, index) => {
      if (pair[0] !== 0 || pair[1] !== 0) parts.push(`${["roll", "pitch", "yaw"][index]} ${pair[0]}..${pair[1]} deg`);
    });
    return parts.join(", ") || "none";
  };
  const ranges = (title, entry) => {
    if (!entry) return "";
    return `<p><b>${esc(title)}:</b> ${esc(rangeText(entry))}
      <span class="muted">(xyz m: ${esc(JSON.stringify(entry.xyz_m))}; rpy deg: ${esc(JSON.stringify(entry.rpy_deg))})</span></p>`;
  };

  $("robustResult").innerHTML = `
    <div class="card">
      <div class="runhead">
        <h2>Robustness <span class="meta">${esc(r.label)}</span></h2>
        <span class="meta">${Number(r.runtime_s).toFixed(2)} s total</span>
      </div>
      <div class="metrics robustgrid">
        <div class="metric"><span class="k">Tested placements</span><span class="v">${placements.length}</span><span class="n">of ${r.feasible_placements} feasible (max ${r.max_placements})</span></div>
        <div class="metric"><span class="k">Total trials</span><span class="v">${totalTrials}</span><span class="n">${r.trials} per placement · seed ${r.seed}</span></div>
        <div class="metric"><span class="k">Successful trials</span><span class="v">${totalSuccesses}</span><span class="n">observed, not a reliability guarantee</span></div>
        <div class="metric"><span class="k">Pass percentage</span><span class="v">${totalRate === null ? "—" : `${(totalRate * 100).toFixed(1)} %`}</span><span class="n">needs ${(r.required_success_rate * 100).toFixed(0)} % per placement</span></div>
      </div>
      ${
        placements.length
          ? `<h3>Per-placement results</h3>
        <div style="overflow-x:auto"><table>
          <thead><tr><th>x (m)</th><th>y (m)</th><th>z (m)</th><th>yaw</th><th>successes</th>
          <th>pass rate</th><th>95 % Wilson interval</th><th>verdict</th><th>collision samples</th><th>runtime</th></tr></thead>
          <tbody>${placementRows}</tbody>
        </table></div>`
          : `<p class="empty">No feasible placement was available for robustness trials.</p>`
      }
      <h3>Failure categories</h3>
      <table>
        <thead><tr><th>Category</th><th>Trials</th><th>Share of trials</th></tr></thead>
        <tbody>${categoryRows}</tbody>
      </table>
      <div class="note">
        <p><b>Collision enabled:</b> ${r.collision_enabled ? "yes" : "no"} · <b>Process constraints enabled:</b> ${r.process_enabled ? "yes" : "no"}
        · <b>Seed:</b> ${r.seed} · <b>Required success rate:</b> ${(r.required_success_rate * 100).toFixed(0)} %</p>
        ${ranges("Base ranges", r.base_ranges)}
        ${ranges("Part ranges", r.part_ranges)}
        ${r.collision_enabled ? `<p><b>Collision sampling:</b> ${esc(JSON.stringify(r.collision_sampling))} · ${r.collision_samples} samples (${r.collision_refined_samples} refined)</p>` : ""}
        <p>${esc(r.statistical_note)}</p>
        ${r.collision_enabled ? "<p>Collision is sampled at the stated settings in every trial. It is not continuous.</p>" : "<p>Collision is not checked in these trials.</p>"}
      </div>
    </div>`;
  showEmpty(false);
}

// ---------------------------------------------------------------- dense validation

async function runValidation() {
  if (!state.scenarioId || !state.scenario?.validation) return;
  let factor;
  let maxPlacements;
  const custom = isCustomMode();
  try {
    factor = integer(custom ? "wcDenseFactor" : "dfactor");
    maxPlacements = integer(custom ? "wcDensePlacements" : "dplace");
  } catch (err) {
    showError(err.message);
    return;
  }
  if (factor < 2 || factor > 20) {
    showError("Dense factor must be between 2 and 20.");
    return;
  }
  if (maxPlacements < 1 || maxPlacements > state.limits.max_dense_placements) {
    showError(`Max placements must be between 1 and ${state.limits.max_dense_placements} on this server.`);
    return;
  }
  let scenarioPayload;
  try {
    scenarioPayload = payloadBase();
  } catch (err) {
    showError(err.message);
    return;
  }
  setBusy(true, "Running dense continuity check");
  showEmpty(false);
  try {
    const response = await fetch("/api/validation", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        ...scenarioPayload,
        dense_factor: factor,
        max_placements: maxPlacements,
      }),
    });
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
    setBusy(false);
    renderValidation(data);
  } catch (err) {
    setBusy(false);
    showError(err.message);
  }
}

function renderValidation(data) {
  const v = data.validation;
  const rows = (v.placements || [])
    .map(
      (p) => `<tr>
        <td>${p.x_m.toFixed(3)}</td><td>${p.y_m.toFixed(3)}</td><td>${p.yaw_deg.toFixed(1)}°</td>
        <td><span class="tag ${p.feasible ? FEASIBLE : COLLISION_FAILURE}">${esc(p.verdict)}</span></td>
        <td>${esc(p.rejected_by || "—")}</td>
        <td>${p.sparse_waypoints} → ${p.dense_waypoints}</td>
        <td>${p.max_joint_step_deg === null ? "—" : `${p.max_joint_step_deg.toFixed(2)}°`}</td>
        <td>${p.max_tool_deviation_mm === null ? "—" : `${p.max_tool_deviation_mm.toFixed(3)} mm / ${p.max_tool_angle_deg.toFixed(3)}°`}</td>
        <td>${p.runtime_s.toFixed(2)} s</td>
      </tr>`
    )
    .join("");
  $("validationResult").innerHTML = `
    <div class="card">
      <div class="runhead">
        <h2>Dense continuity <span class="meta">${esc(v.label)}</span></h2>
        <span class="meta">${Number(v.runtime_s).toFixed(2)} s total</span>
      </div>
      <div class="runstats" style="margin-top:12px">
        <span><b>${v.tested_placements}</b> of ${v.feasible_placements} feasible placements tested</span>
        <span class="oktext"><b>${v.passed}</b> passed</span>
        <span>dense factor <b>${v.dense_factor}</b></span>
      </div>
      <p class="hint">${esc(v.scope)}</p>
      ${rows ? `<div style="overflow-x:auto"><table style="margin-top:12px">
        <thead><tr><th>x (m)</th><th>y (m)</th><th>yaw</th><th>verdict</th><th>rejected by</th>
        <th>waypoints</th><th>max joint step</th><th>max tool deviation</th><th>runtime</th></tr></thead>
        <tbody>${rows}</tbody></table></div>` : '<p class="empty">No placement was dense-checked.</p>'}
      <div class="note"><p>${esc(v.note)}</p></div>
    </div>`;
  showEmpty(false);
}

// ---------------------------------------------------------------- canvas grid

function rampColor(value, low, high) {
  if (!Number.isFinite(value)) return SWATCH[UNEVALUATED];
  const span = high - low;
  const t = span > 1e-9 ? Math.min(1, Math.max(0, (value - low) / span)) : 1;
  const start = [219, 234, 254];
  const end = [29, 78, 216];
  const mix = start.map((c, i) => Math.round(c + (end[i] - c) * t));
  return `rgb(${mix.join(",")})`;
}

function drawHeat(candidates, options = {}) {
  const canvas = $("heat");
  if (!canvas) return;
  const metric = options.metric || "outcome";
  const selectedKey = options.selectedKey || null;
  const xs = [...new Set(candidates.map((c) => c.x_mm))].sort((a, b) => a - b);
  const ys = [...new Set(candidates.map((c) => c.y_mm))].sort((a, b) => b - a);
  if (!xs.length || !ys.length) {
    canvas._layout = null;
    return;
  }

  const cell = 44;
  const pad = { left: 62, top: 14, right: 10, bottom: 38 };
  const width = pad.left + xs.length * cell + pad.right;
  const height = pad.top + ys.length * cell + pad.bottom;
  const dpr = window.devicePixelRatio || 1;

  canvas.width = width * dpr;
  canvas.height = height * dpr;
  canvas.style.width = `${width}px`;
  canvas.style.height = `${height}px`;

  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, width, height);
  ctx.font = "12px system-ui, -apple-system, sans-serif";
  ctx.textBaseline = "middle";

  const cells = new Map();
  for (const candidate of candidates) {
    const key = `${candidate.x_mm}|${candidate.y_mm}`;
    const before = cells.get(key) || [];
    before.push(candidate);
    cells.set(key, before);
  }

  const manipulability = [...cells.values()]
    .flat()
    .map((c) => c.min_manipulability)
    .filter((value) => value !== null && value !== undefined);
  const low = manipulability.length ? Math.min(...manipulability) : 0;
  const high = manipulability.length ? Math.max(...manipulability) : 1;

  ys.forEach((y, row) => {
    xs.forEach((x, column) => {
      const items = cells.get(`${x}|${y}`);
      const px = pad.left + column * cell;
      const py = pad.top + row * cell;
      if (!items) {
        ctx.fillStyle = SWATCH[UNEVALUATED];
      } else if (metric === "manipulability") {
        const best = items
          .filter((c) => c.feasible && c.min_manipulability != null)
          .reduce((a, b) => (b.min_manipulability > a.min_manipulability ? b : a), { min_manipulability: null });
        ctx.fillStyle =
          best.min_manipulability == null ? SWATCH[UNEVALUATED] : rampColor(best.min_manipulability, low, high);
      } else {
        ctx.fillStyle = SWATCH[cellStatusOf(items)];
      }
      ctx.fillRect(px + 1.5, py + 1.5, cell - 3, cell - 3);
      if (selectedKey === `${x}|${y}`) {
        ctx.strokeStyle = "#0f172a";
        ctx.lineWidth = 2.5;
        ctx.strokeRect(px + 1.5, py + 1.5, cell - 3, cell - 3);
      }
    });
  });

  ctx.fillStyle = "#475569";
  ctx.textAlign = "center";
  xs.forEach((x, column) => {
    ctx.fillText(x.toFixed(0), pad.left + column * cell + cell / 2, height - pad.bottom + 14);
  });
  ctx.textAlign = "right";
  ys.forEach((y, row) => {
    ctx.fillText(y.toFixed(0), pad.left - 8, pad.top + row * cell + cell / 2);
  });
  ctx.textAlign = "center";
  ctx.fillText("base x (mm)", pad.left + (xs.length * cell) / 2, height - 8);
  ctx.save();
  ctx.translate(14, pad.top + (ys.length * cell) / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText("base y (mm)", 0, 0);
  ctx.restore();

  canvas._layout = { xs, ys, cell, pad };
}

// ---------------------------------------------------------------- events

$("scenario").addEventListener("change", (event) => {
  if (!state.busy) loadScenario(event.target.value);
});
$("reloadScenario").addEventListener("click", () => {
  if (!state.busy && $("scenario").value) loadScenario($("scenario").value);
});
$("check").addEventListener("click", checkBase);
$("search").addEventListener("click", searchGrid);
$("robustness").addEventListener("click", runRobustness);
$("validation").addEventListener("click", runValidation);
$("rcollision").addEventListener("change", updateRobustNote);
["bx", "by", "bz", "byaw", "showReach"].forEach((id) => {
  $(id).addEventListener("input", renderPlan);
  $(id).addEventListener("change", renderPlan);
});
$("heatMetric")?.addEventListener("change", () => {});

loadScenarios().catch((err) => {
  showError(err.message);
});
