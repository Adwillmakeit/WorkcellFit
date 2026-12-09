"use strict";

const $ = (id) => document.getElementById(id);
const output = $("output");
const statusEl = $("status");
const buttons = [$("check"), $("search")];
let clock = null;

function number(id) {
  const field = $(id);
  const value = Number(field.value);
  if (!Number.isFinite(value)) {
    const label = field.closest("label")?.firstChild?.textContent?.trim() || id;
    throw new Error(`"${label}" needs a number`);
  }
  return value;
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
  return code === "joint_limit"
    ? "IK solved it, but outside the joint-limit margin"
    : "no IK solution found";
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

function failureList(result) {
  const items = result.failures
    .map((f) => `<li>waypoint <b>${f.index + 1}</b>: ${reason(f.reason)}</li>`)
    .join("");
  return items ? `<h3>Failures</h3><ul class="failures">${items}</ul>` : "";
}

function metricCards(result) {
  const cards = [
    ["Reach", pct(result.reach_fraction), "closest waypoint, of sampled max"],
    ["Joint margin", pct(result.joint_margin), "closest joint to its limit"],
    [
      "Manipulability",
      result.min_manipulability === null ? "—" : result.min_manipulability.toFixed(3),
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
  output.innerHTML = `
    <div class="card">
      <div class="verdict ${ok ? "ok" : "bad"}">
        <span class="dot"></span>
        <span>${ok ? "Feasible" : "Not feasible"}</span>
        <span class="meta">${(result.pass_rate * 100).toFixed(0)} % of waypoints pass
          (needs ${(result.required_pass_rate * 100).toFixed(0)} %) · ${seconds.toFixed(1)} s</span>
      </div>
      ${failureList(result)}
      ${metricCards(result)}
    </div>`;
}

function settingsLine(body) {
  return `base z ${body.base.z} mm · margin ${(body.criteria.joint_limit_margin * 100).toFixed(0)} % ·
    ${body.seam.waypoints} waypoints · ${body.seam.spin_samples} spin samples ·
    ${body.restarts} IK restarts`;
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
        <span id="runBest" class="muted">best so far: —</span>
      </div>
      <div class="heatwrap">
        <canvas id="heat"></canvas>
        <p id="heatEmpty" class="hint">The grid paints as candidates finish.</p>
      </div>
      <div class="legend">
        <span><i class="sw-ok"></i>all waypoints pass</span>
        <span><i class="sw-part"></i>some pass</span>
        <span><i class="sw-none"></i>none pass</span>
      </div>
      <h3>Best feasible bases</h3>
      <div id="runTable"><p class="hint">No candidate has passed every waypoint yet.</p></div>
      <p class="hint">${settingsLine(body)}</p>
    </div>`;

  const candidates = [];
  const feasible = [];
  const started = performance.now();
  let total = 0;
  let done = 0;
  let lastPaint = 0;
  const tick = setInterval(() => {
    $("runClock").textContent = `${((performance.now() - started) / 1000).toFixed(1)} s`;
  }, 100);

  function paint(force) {
    const now = performance.now();
    if (!force && now - lastPaint < 120) return;
    lastPaint = now;
    $("heatEmpty").hidden = candidates.length > 0;
    drawHeat(candidates);
    renderBest(feasible);
  }

  paint(true);

  return {
    start(count) {
      total = count;
      $("runTotal").textContent = count;
    },
    candidate(event) {
      const item = event.candidate;
      done = event.done;
      candidates.push(item);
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
        if (event.type === "start") view.start(event.count);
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

function drawHeat(candidates) {
  const canvas = $("heat");
  if (!canvas) return;
  const xs = [...new Set(candidates.map((c) => c.x))].sort((a, b) => a - b);
  const ys = [...new Set(candidates.map((c) => c.y))].sort((a, b) => b - a);
  if (!xs.length || !ys.length) return;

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
    const before = cells.get(key) || { rate: 0, feasible: false };
    cells.set(key, {
      rate: Math.max(before.rate, candidate.pass_rate),
      feasible: before.feasible || candidate.feasible,
    });
  }

  ys.forEach((y, row) => {
    xs.forEach((x, column) => {
      const info = cells.get(`${x}|${y}`);
      const px = pad.left + column * cell;
      const py = pad.top + row * cell;
      ctx.fillStyle = !info ? "#eef2f7" : info.feasible ? "#22a06b" : info.rate > 0 ? "#e5a13a" : "#dd5a52";
      ctx.fillRect(px + 1.5, py + 1.5, cell - 3, cell - 3);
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
}

$("check").addEventListener("click", checkBase);
$("search").addEventListener("click", searchGrid);
