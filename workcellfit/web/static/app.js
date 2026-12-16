"use strict";

const $ = (id) => document.getElementById(id);
const output = $("output");
const statusEl = $("status");
const buttons = [$("check"), $("search")];
let clock = null;

// Outcome labels. The engine sends these; the export writes the same ones.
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

const LEGEND = {
  outcome: [
    [FEASIBLE, "feasible"],
    [KINEMATIC_FAILURE, "kinematic failure"],
    [COLLISION_FAILURE, "collision failure"],
    [ORIENTATION_FAILURE, "orientation failure"],
    [UNEVALUATED, "not evaluated"],
  ],
};

function number(id) {
  const field = $(id);
  const value = Number(field.value);
  if (!Number.isFinite(value)) {
    const label = field.closest("label")?.firstChild?.textContent?.trim() || id;
    throw new Error(`"${label}" needs a number`);
  }
  return value;
}

function collisionPayload() {
  if (!$("colcheck").checked) return { enabled: false };
  return {
    enabled: true,
    self_collision: $("colself").checked,
    resolution_rad: number("colres"),
    adaptive: $("coladaptive").checked,
    fixtures: [
      {
        name: "table",
        size: [number("ftw"), number("ftd"), number("fth")],
        xyz: [number("ftx"), number("fty"), number("ftz")],
        rpy_deg: [0, 0, 0],
        allow_tool_contact: false,
      },
    ],
  };
}

function payload() {
  return {
    seam: {
      start: [number("sx"), number("sy"), number("sz")],
      end: [number("ex"), number("ey"), number("ez")],
      axis: [number("ax"), number("ay"), number("az")],
      waypoints: number("wp"),
      spin_samples: number("spin"),
    },
    base: { x: number("bx"), y: number("by"), z: number("bz"), yaw: number("byaw") },
    criteria: { joint_limit_margin: number("margin") / 100 },
    restarts: number("restarts"),
    grid: {
      x: [number("gx0"), number("gx1")],
      y: [number("gy0"), number("gy1")],
      yaw: [number("gyaw0"), number("gyaw1")],
      step: number("gstep"),
      yaw_step: number("gyawstep"),
    },
    collision: collisionPayload(),
  };
}

function setBusy(busy, text = "") {
  buttons.forEach((button) => (button.disabled = busy));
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

function pct(value) {
  return value === null || value === undefined ? "—" : `${(value * 100).toFixed(1)} %`;
}

function reason(code) {
  switch (code) {
    case "joint_limit":
      return "IK solved it, but outside the joint-limit margin";
    case "collision":
      return "robot or tool is in collision at this waypoint";
    case "orientation":
      return "no tool orientation inside the process limits is reachable at this waypoint";
    case "discontinuous":
      return "the arm cannot move to this waypoint without a joint jump";
    default:
      return "no IK solution found";
  }
}

// "self:forearm_link-wrist_2_link" becomes "forearm hits wrist 2".
// "(between waypoints 2 and 3)" is kept as a suffix.
function humanLink(name) {
  return name.replace(/_link$/, "").replace(/_/g, " ");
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

function statusOf(candidate) {
  if (candidate.status) return candidate.status;
  if (candidate.feasible) return FEASIBLE;
  const reasons = new Set((candidate.failures || []).map((f) => f.reason));
  if (reasons.has("collision") || (!reasons.size && (candidate.collisions || []).length)) {
    return COLLISION_FAILURE;
  }
  if (reasons.has("orientation")) return ORIENTATION_FAILURE;
  return KINEMATIC_FAILURE;
}

function statusText(status) {
  return status === FEASIBLE
    ? "Feasible"
    : status === COLLISION_FAILURE
      ? "Collision failure"
      : status === ORIENTATION_FAILURE
        ? "Orientation failure"
        : status === KINEMATIC_FAILURE
          ? "Kinematic failure"
          : "Not evaluated";
}

function failureList(result) {
  const items = (result.failures || [])
    .map((f) => `<li>waypoint <b>${f.index + 1}</b>: ${reason(f.reason)}</li>`)
    .join("");
  const collisions = (result.collisions || [])
    .map((pair) => `<li>${describeCollision(pair)}</li>`)
    .join("");
  let html = "";
  if (items) html += `<h3>Failures</h3><ul class="failures">${items}</ul>`;
  if (collisions) html += `<h3>Colliding pairs</h3><ul class="failures">${collisions}</ul>`;
  return html;
}

function metricCards(result) {
  const cards = [
    ["Reach", pct(result.reach_fraction), "closest waypoint, of sampled max"],
    ["Joint margin", pct(result.joint_margin), "closest joint to its limit"],
    [
      "Manipulability",
      result.min_manipulability === null || result.min_manipulability === undefined
        ? "—"
        : result.min_manipulability.toFixed(3),
      "Yoshikawa, reported only",
    ],
  ];
  return `<div class="metrics">${cards
    .map(
      ([key, value, note]) =>
        `<div class="metric"><span class="k">${key}</span><span class="v">${value}</span><span class="n">${note}</span></div>`
    )
    .join("")}</div>`;
}

function renderCheck(result, seconds) {
  const ok = result.feasible;
  const status = statusOf(result);
  const collisionNote =
    result.collision_checked === false
      ? "Collision is not checked."
      : `<span class="tag ${status}">${statusText(status)}</span>`;
  output.innerHTML = `
    <div class="card">
      <div class="verdict ${ok ? "ok" : "bad"}">
        <span class="dot"></span>
        <span>${ok ? "Feasible" : statusText(status)}</span>
        <span class="meta">${(result.pass_rate * 100).toFixed(0)} % of waypoints pass
          (needs ${(result.required_pass_rate * 100).toFixed(0)} %) · ${seconds.toFixed(1)} s</span>
      </div>
      ${failureList(result)}
      ${metricCards(result)}
      <p class="hint">${collisionNote}</p>
    </div>`;
}

function settingsLine(body) {
  const collision = body.collision.enabled ? "collision on" : "collision off";
  return `base z ${body.base.z} mm · margin ${(body.criteria.joint_limit_margin * 100).toFixed(0)} % ·
    ${body.seam.waypoints} waypoints · ${body.seam.spin_samples} spin samples ·
    ${body.restarts} IK restarts · ${collision}`;
}

// The search card exists before the first byte arrives, so every event has a
// place to land: a progress bar, the live grid, and a short "best so far" table.
function searchView(body) {
  output.innerHTML = `
    <div class="card">
      <div class="runhead">
        <h2 id="runTitle">Searching the grid…</h2>
        <span class="meta" id="runClock">0.0 s</span>
      </div>
      <div class="bar" id="runBarWrap" role="progressbar"
           aria-valuemin="0" aria-valuemax="100" aria-valuenow="0"><i id="runBar"></i></div>
      <div class="runstats">
        <span><b id="runDone">0</b> of <span id="runTotal">?</span> bases</span>
        <span class="oktext"><b id="runFeasible">0</b> feasible</span>
        <span class="muted"><b id="runCollision">0</b> collision failures</span>
        <span id="runBest" class="muted">best so far: —</span>
      </div>
      <p class="hint" id="heatMode"></p>
      <div class="heatwrap">
        <canvas id="heat" tabindex="0" role="img"
                aria-label="Base placement grid. Click a cell to read its result."></canvas>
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
      <h3>Best feasible bases</h3>
      <div id="runTable"><p class="hint">No candidate has passed every waypoint yet.</p></div>
      <p class="hint">${settingsLine(body)}</p>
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
  const tick = setInterval(() => {
    $("runClock").textContent = `${((performance.now() - started) / 1000).toFixed(1)} s`;
  }, 100);

  function cellKey(candidate) {
    return `${candidate.x}|${candidate.y}`;
  }

  function legendHtml() {
    if (metric === "manipulability") {
      return `<span><i class="sw-low"></i>low</span><span><i class="sw-high"></i>high</span><span><i class="sw-none"></i>no feasible candidate</span>`;
    }
    return LEGEND.outcome
      .map(([status, text]) => `<span><i style="background:${SWATCH[status]}"></i>${text}</span>`)
      .join("");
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
    if (!selectedKey) return;
    const items = byCell.get(selectedKey) || [];
    if (!items.length) return;
    if (event.key === "Escape") select(selectedKey);
  }

  function renderDetail(key) {
    const host = $("cellDetail");
    const items = (byCell.get(key) || []).slice().sort((a, b) => a.yaw - b.yaw);
    const [x, y] = key.split("|");
    host.hidden = false;
    if (!items.length) {
      host.innerHTML = `<h3>Base x ${x}, y ${y}</h3><p class="hint">Not evaluated yet.</p>`;
      return;
    }
    const rows = items
      .map((item) => {
        const status = statusOf(item);
        const failures = (item.failures || [])
          .map((f) => `<li>waypoint ${f.index + 1}: ${reason(f.reason)}</li>`)
          .join("");
        const collisions = (item.collisions || [])
          .map((pair) => `<li>${describeCollision(pair)}</li>`)
          .join("");
        const detail = failures || collisions ? `<ul class="failures">${failures}${collisions}</ul>` : "";
        return `<tr>
            <td>${item.yaw.toFixed(0)}°</td>
            <td><span class="tag ${status}">${statusText(status)}</span></td>
            <td>${pct(item.pass_rate)}</td>
            <td>${pct(item.reach_fraction)}</td>
            <td>${pct(item.joint_margin)}</td>
            <td>${item.min_manipulability == null ? "—" : item.min_manipulability.toFixed(3)}</td>
          </tr>
          ${detail ? `<tr class="detailrow"><td colspan="6">${detail}</td></tr>` : ""}`;
      })
      .join("");
    const collisionChecked = items.some((item) => item.collision_checked);
    const samples = Math.max(0, ...items.map((item) => item.collision_samples || 0));
    const refined = Math.max(0, ...items.map((item) => item.collision_refined_samples || 0));
    const clearance = items
      .map((item) => item.min_clearance)
      .filter((value) => value !== null && value !== undefined);
    const sampling = collisionChecked
      ? `Collision checked for this cell · ${samples} path samples` +
        (refined ? ` (${refined} from refinement)` : "") +
        (clearance.length ? ` · closest ${(Math.min(...clearance) * 1000).toFixed(1)} mm` : "")
      : "Collision is not checked for this cell.";
    host.innerHTML = `
      <h3>Base x ${Number(x).toFixed(0)}, y ${Number(y).toFixed(0)} mm · ${items.length} yaw${items.length === 1 ? "" : "s"} checked</h3>
      <table>
        <thead><tr><th>yaw</th><th>outcome</th><th>pass</th><th>reach</th>
        <th>joint margin</th><th>manip.</th></tr></thead>
        <tbody>${rows}</tbody>
      </table>
      <p class="hint">${sampling}</p>`;
  }

  $("heatMetric").addEventListener("change", (event) => {
    metric = event.target.value;
    paint(true);
  });
  $("heat").addEventListener("click", onClick);
  $("heat").addEventListener("keydown", onKey);

  paint(true);

  return {
    start(count, collisionChecked, collisionSampling) {
      total = count;
      $("runTotal").textContent = count;
      $("heatMode").textContent = collisionChecked
        ? `Collision checking is on (${collisionSampling || "sampled path"}). Colliding pairs are listed when you select a cell.`
        : "Collision checking is off, so cells can only fail on reach or joint limits.";
    },
    candidate(event) {
      const item = event.candidate;
      done = event.done;
      candidates.push(item);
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
        $("runBest").textContent = `best so far: x ${best.x.toFixed(0)}, y ${best.y.toFixed(0)} mm`;
      }
      if (statusOf(item) === COLLISION_FAILURE) {
        $("runCollision").textContent =
          Number($("runCollision").textContent) + 1;
      }
      paint(false);
    },
    done(seconds) {
      clearInterval(tick);
      $("runClock").textContent = `${seconds.toFixed(1)} s`;
      $("runTitle").textContent = `${feasible.length} of ${total} bases feasible`;
      paint(true);
    },
    fail(message) {
      clearInterval(tick);
      $("runTitle").textContent = "Search stopped";
      showError(message);
      return true;
    },
  };
}

function renderBest(feasible) {
  const host = $("runTable");
  if (!feasible.length) {
    host.innerHTML = `<p class="hint">No candidate has passed every waypoint yet.</p>`;
    return;
  }
  const rows = [...feasible]
    .sort((a, b) => (b.min_manipulability ?? 0) - (a.min_manipulability ?? 0))
    .slice(0, 6)
    .map(
      (c) => `<tr><td>${c.x.toFixed(0)}</td><td>${c.y.toFixed(0)}</td><td>${c.yaw.toFixed(0)}</td>
        <td>${pct(c.reach_fraction)}</td><td>${pct(c.joint_margin)}</td>
        <td>${(c.min_manipulability ?? 0).toFixed(3)}</td></tr>`
    )
    .join("");
  host.innerHTML = `<table>
      <thead><tr><th>x (mm)</th><th>y (mm)</th><th>yaw (°)</th><th>reach</th>
      <th>joint margin</th><th>manip.</th></tr></thead>
      <tbody>${rows}</tbody></table>`;
}

async function checkBase() {
  let body;
  try {
    body = payload();
  } catch (err) {
    showError(err.message);
    return;
  }

  setBusy(true, "Checking the base");
  const started = performance.now();
  try {
    const response = await fetch("/api/evaluate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
    setBusy(false);
    renderCheck(data, (performance.now() - started) / 1000);
  } catch (err) {
    setBusy(false);
    showError(err.message);
  }
}

async function searchGrid() {
  let body;
  try {
    body = payload();
  } catch (err) {
    showError(err.message);
    return;
  }

  setBusy(true, "Searching the grid");
  const started = performance.now();
  const view = searchView(body);
  try {
    const response = await fetch("/api/search", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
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
        if (event.type === "start") view.start(event.count, event.collision_checked, event.collision_sampling);
        else if (event.type === "candidate") view.candidate(event);
        else if (event.type === "done") {
          view.done((performance.now() - started) / 1000);
        } else if (event.type === "error") throw new Error(event.error);
      }
    }
    setBusy(false);
  } catch (err) {
    setBusy(false);
    view.fail(err.message);
  }
}

function cellStatusOf(items) {
  if (!items.length) return UNEVALUATED;
  const statuses = items.map(statusOf);
  if (statuses.includes(FEASIBLE)) return FEASIBLE;
  if (statuses.includes(COLLISION_FAILURE)) return COLLISION_FAILURE;
  if (statuses.includes(ORIENTATION_FAILURE)) return ORIENTATION_FAILURE;
  if (statuses.includes(KINEMATIC_FAILURE)) return KINEMATIC_FAILURE;
  return UNEVALUATED;
}

// Blue ramp for an optional metric overlay.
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
  const xs = [...new Set(candidates.map((c) => c.x))].sort((a, b) => a - b);
  const ys = [...new Set(candidates.map((c) => c.y))].sort((a, b) => b - a);
  if (!xs.length || !ys.length) {
    canvas._layout = null;
    return;
  }

  const cell = 40;
  const pad = { left: 58, top: 14, right: 10, bottom: 34 };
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
    const key = `${candidate.x}|${candidate.y}`;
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
          .reduce((a, b) => (b.min_manipulability > a.min_manipulability ? b : a), {
            min_manipulability: null,
          });
        ctx.fillStyle =
          best.min_manipulability == null
            ? SWATCH[UNEVALUATED]
            : rampColor(best.min_manipulability, low, high);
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
    ctx.fillText(x.toFixed(0), pad.left + column * cell + cell / 2, height - pad.bottom + 12);
  });
  ctx.textAlign = "right";
  ys.forEach((y, row) => {
    ctx.fillText(y.toFixed(0), pad.left - 8, pad.top + row * cell + cell / 2);
  });
  ctx.textAlign = "center";
  ctx.fillText("base x (mm)", pad.left + (xs.length * cell) / 2, height - 6);
  ctx.save();
  ctx.translate(12, pad.top + (ys.length * cell) / 2);
  ctx.rotate(-Math.PI / 2);
  ctx.fillText("base y (mm)", 0, 0);
  ctx.restore();

  canvas._layout = { xs, ys, cell, pad };
}

$("check").addEventListener("click", checkBase);
$("search").addEventListener("click", searchGrid);
