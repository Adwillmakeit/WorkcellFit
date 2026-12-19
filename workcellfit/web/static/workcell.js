"use strict";

// Custom workcell editor for WorkcellFit.
// This file reads the engineering form, asks the Python server to validate and
// compile the workcell, and draws the preview geometry the server returns.
// It does not do kinematics, transforms or welding calculations in the page.

const WC_STORAGE_KEY = "workcellfit.custom.v1";
const WC_BASE_IDS = ["wcBaseX", "wcBaseY", "wcBaseZ", "wcBaseYaw"];

let wcCompileSeq = 0;
let wcCompileTimer = null;
let wcSpecValid = false;
let wcLastBundle = null;
let wcDrag = null;

function wcDefaultSpec() {
  return {
    schema_version: 1,
    name: "custom_cell",
    robot: {
      model: "ur10e",
      mounting: "floor",
      search: {
        x_mm: [-150, 150],
        y_mm: [-150, 150],
        z_mm: [0, 0],
        yaw_deg: [0, 0],
        step_mm: 75,
        step_yaw_deg: 15,
      },
      fixed_pose: { x_mm: 0, y_mm: 0, z_mm: 0, yaw_deg: 0 },
      tcp_offset_mm: [0, 0, 0],
    },
    workpiece: {
      name: "workpiece",
      size_mm: [260, 160, 40],
      xyz_mm: [550, 0, 300],
      rpy_deg: [0, 0, 0],
      in_collision: true,
      allow_tool_contact: true,
    },
    fixtures: [],
    seam: {
      mode: "straight",
      face: "top",
      points_mm: [[-100, 0], [100, 0]],
      orientation_enabled: true,
      work_angle_deg: 10,
      travel_angle_deg: 10,
      work_tolerance_deg: 3,
      travel_tolerance_deg: 3,
      angle_step_deg: 3,
      spin_samples: 4,
    },
    collision: {
      enabled: true,
      self_collision: true,
      resolution_rad: 0.05,
      adaptive: true,
      min_resolution_rad: 0.01,
      max_samples: 20,
      max_refinements: 4,
      clearance_threshold_mm: 20,
    },
    evaluation: {
      joint_limit_margin: 0.05,
      restarts: 2,
      seed: 0,
      path_enabled: true,
      max_joint_jump_deg: 40,
      seeds_per_layer: 2,
      robustness_enabled: false,
      robustness_trials: 20,
      robustness_seed: 0,
      robustness_required_success_rate: 0.95,
      robustness_max_placements: 1,
      robustness_collision: false,
      robustness_base_xyz_mm: [2, 2, 0],
      robustness_base_rpy_deg: [0, 0, 1],
      robustness_part_xyz_mm: [1, 1, 0],
      robustness_part_rpy_deg: [0, 0, 0],
      dense_enabled: false,
      dense_factor: 2,
      dense_max_placements: 1,
      max_tool_deviation_mm: null,
    },
  };
}

function wcDeepCopy(value) {
  return JSON.parse(JSON.stringify(value));
}

function wcFillDefaults(spec) {
  const base = wcDefaultSpec();
  const source = spec && typeof spec === "object" ? wcDeepCopy(spec) : {};
  const robot = source.robot || {};
  const evaluation = source.evaluation || {};
  return {
    ...base,
    ...source,
    robot: {
      ...base.robot,
      ...robot,
      search: { ...base.robot.search, ...(robot.search || {}) },
      fixed_pose: { ...base.robot.fixed_pose, ...(robot.fixed_pose || {}) },
      tcp_offset_mm: Array.isArray(robot.tcp_offset_mm) ? robot.tcp_offset_mm : base.robot.tcp_offset_mm,
    },
    workpiece: { ...base.workpiece, ...(source.workpiece || {}) },
    fixtures: Array.isArray(source.fixtures) ? source.fixtures : [],
    seam: {
      ...base.seam,
      ...(source.seam || {}),
      points_mm: Array.isArray(source.seam?.points_mm) ? source.seam.points_mm : base.seam.points_mm,
    },
    collision: { ...base.collision, ...(source.collision || {}) },
    evaluation: {
      ...base.evaluation,
      ...evaluation,
      robustness_base_xyz_mm: Array.isArray(evaluation.robustness_base_xyz_mm)
        ? evaluation.robustness_base_xyz_mm
        : base.evaluation.robustness_base_xyz_mm,
      robustness_base_rpy_deg: Array.isArray(evaluation.robustness_base_rpy_deg)
        ? evaluation.robustness_base_rpy_deg
        : base.evaluation.robustness_base_rpy_deg,
      robustness_part_xyz_mm: Array.isArray(evaluation.robustness_part_xyz_mm)
        ? evaluation.robustness_part_xyz_mm
        : base.evaluation.robustness_part_xyz_mm,
      robustness_part_rpy_deg: Array.isArray(evaluation.robustness_part_rpy_deg)
        ? evaluation.robustness_part_rpy_deg
        : base.evaluation.robustness_part_rpy_deg,
    },
  };
}

// ---------------------------------------------------------------- form helpers

function wcFmt(value, digits = 6) {
  if (value === null || value === undefined) return "";
  const number = Number(value);
  if (!Number.isFinite(number)) return "";
  return String(Number(number.toFixed(digits)));
}

function wcSetValue(id, value) {
  const field = $(id);
  if (!field) return;
  if (field.type === "checkbox") field.checked = Boolean(value);
  else field.value = value === null || value === undefined ? "" : value;
}

function wcFieldLabel(field, fallback) {
  return field?.closest("label")?.firstChild?.textContent?.trim() || fallback || "Field";
}

function wcReadInput(field, label) {
  const value = Number(field?.value);
  if (!field || field.value.trim() === "" || !Number.isFinite(value)) {
    throw new Error(`"${label || wcFieldLabel(field)}" needs a number`);
  }
  return value;
}

function wcReadNumber(id, label) {
  return wcReadInput($(id), label || wcFieldLabel($(id), id));
}

function wcReadInteger(id, label) {
  const value = wcReadNumber(id, label);
  if (!Number.isInteger(value)) throw new Error(`"${label || id}" needs a whole number`);
  return value;
}

function wcReadBlankableNumber(id, label) {
  const field = $(id);
  if (!field || field.value.trim() === "") return null;
  return wcReadInput(field, label || wcFieldLabel(field, id));
}

function wcSetStatus(text, isError = false) {
  const el = $("wcStatus");
  if (!el) return;
  el.textContent = text;
  el.classList.toggle("err", Boolean(isError));
}

// ---------------------------------------------------------------- dynamic rows

function wcFixtureRowHtml(fixture, index) {
  const f = fixture;
  return `<div class="objrow" data-index="${index}">
    <div class="objhead">
      <strong>${f.kind === "obstacle" ? "Obstacle" : "Fixture"} ${index + 1}</strong>
      <button type="button" class="ghost objdel" data-action="remove-fixture" title="Remove this object">Remove</button>
    </div>
    <div class="row2">
      <label>Name<input data-field="name" type="text" maxlength="64" value="${esc(f.name)}"></label>
      <label>Type<select data-field="kind">
        <option value="fixture"${f.kind === "fixture" ? " selected" : ""}>Fixture</option>
        <option value="obstacle"${f.kind === "obstacle" ? " selected" : ""}>Obstacle</option>
      </select></label>
    </div>
    <div class="row3">
      <label>Size X (mm)<input data-field="sx" type="number" min="1" step="10" value="${wcFmt(f.size_mm[0])}"></label>
      <label>Size Y (mm)<input data-field="sy" type="number" min="1" step="10" value="${wcFmt(f.size_mm[1])}"></label>
      <label>Size Z (mm)<input data-field="sz" type="number" min="1" step="10" value="${wcFmt(f.size_mm[2])}"></label>
    </div>
    <div class="row3">
      <label>Centre X (mm)<input data-field="cx" type="number" step="10" value="${wcFmt(f.xyz_mm[0])}"></label>
      <label>Centre Y (mm)<input data-field="cy" type="number" step="10" value="${wcFmt(f.xyz_mm[1])}"></label>
      <label>Centre Z (mm)<input data-field="cz" type="number" step="10" value="${wcFmt(f.xyz_mm[2])}"></label>
    </div>
    <div class="row3">
      <label>Yaw about +Z (°)<input data-field="yaw" type="number" step="5" value="${wcFmt(f.rpy_deg[2])}"></label>
      <label>Roll (°)<input data-field="roll" type="number" step="1" value="${wcFmt(f.rpy_deg[0])}"></label>
      <label>Pitch (°)<input data-field="pitch" type="number" step="1" value="${wcFmt(f.rpy_deg[1])}"></label>
    </div>
    <label class="check"><input data-field="in_collision" type="checkbox"${f.in_collision ? " checked" : ""}> Participate in collision checking</label>
    <label class="check"><input data-field="allow_tool_contact" type="checkbox"${f.allow_tool_contact ? " checked" : ""}> Allow torch-side contact (ignore wrist_3)</label>
  </div>`;
}

function wcRenderFixtureRows(fixtures) {
  const host = $("wcFixtureList");
  if (!host) return;
  if (!fixtures.length) {
    host.innerHTML = `<p class="hint" id="wcNoFixtures">No fixtures or obstacles yet.</p>`;
    return;
  }
  host.innerHTML = fixtures.map(wcFixtureRowHtml).join("");
}

function wcReadFixtures() {
  return Array.from(document.querySelectorAll("#wcFixtureList .objrow")).map((row) => {
    const field = (name) => row.querySelector(`[data-field="${name}"]`);
    const input = (name, label) => wcReadInput(field(name), label);
    const nameField = field("name");
    const name = nameField ? nameField.value.trim() : "";
    if (!name) throw new Error("Every fixture or obstacle needs a name");
    return {
      name,
      kind: field("kind").value,
      size_mm: [input("sx", "Fixture size X"), input("sy", "Fixture size Y"), input("sz", "Fixture size Z")],
      xyz_mm: [input("cx", "Fixture centre X"), input("cy", "Fixture centre Y"), input("cz", "Fixture centre Z")],
      rpy_deg: [input("roll", "Fixture roll"), input("pitch", "Fixture pitch"), input("yaw", "Fixture yaw")],
      in_collision: field("in_collision").checked,
      allow_tool_contact: field("allow_tool_contact").checked,
    };
  });
}

function wcSeamRowHtml(point, index, count, straight) {
  return `<div class="seamrow" data-index="${index}">
    <span class="seamlabel">P${index + 1}</span>
    <label>u (mm)<input data-field="u" type="number" step="5" value="${wcFmt(point[0])}"></label>
    <label>v (mm)<input data-field="v" type="number" step="5" value="${wcFmt(point[1])}"></label>
    <button type="button" class="ghost seamdel" data-action="remove-point" title="Remove this waypoint"${straight || count <= 2 ? " disabled" : ""}>&times;</button>
  </div>`;
}

function wcRenderSeamRows(points) {
  const host = $("wcSeamPoints");
  if (!host) return;
  const straight = $("wcSeamMode")?.value === "straight";
  host.innerHTML = points.map((point, index) => wcSeamRowHtml(point, index, points.length, straight)).join("");
}

function wcReadSeamPoints() {
  const rows = Array.from(document.querySelectorAll("#wcSeamPoints .seamrow"));
  if (rows.length < 2) throw new Error("The seam needs at least two waypoints");
  return rows.map((row, index) => ({
    u: wcReadInput(row.querySelector('[data-field="u"]'), `Waypoint ${index + 1} u`),
    v: wcReadInput(row.querySelector('[data-field="v"]'), `Waypoint ${index + 1} v`),
  })).map((point) => [point.u, point.v]);
}

function wcRenumberFixtureRows() {
  document.querySelectorAll("#wcFixtureList .objrow").forEach((row, index) => {
    row.dataset.index = String(index);
    const kind = row.querySelector('[data-field="kind"]')?.value === "obstacle" ? "Obstacle" : "Fixture";
    const title = row.querySelector(".objhead strong");
    if (title) title.textContent = `${kind} ${index + 1}`;
  });
}

// ---------------------------------------------------------------- editor load / read

const WC_FACE_TEXT = {
  top: ["+Z", "local X (length)", "local Y (width)", 0, 1],
  bottom: ["-Z", "local X (length)", "local Y (width)", 0, 1],
  right: ["+X", "local Y (width)", "local Z (height)", 1, 2],
  left: ["-X", "local Y (width)", "local Z (height)", 1, 2],
  back: ["+Y", "local X (length)", "local Z (height)", 0, 2],
  front: ["-Y", "local X (length)", "local Z (height)", 0, 2],
};

function wcLoadEditor(spec) {
  const s = wcFillDefaults(spec);
  wcSetValue("wcName", s.name);
  wcSetValue("wcRobot", s.robot.model);
  wcSetValue("wcMounting", s.robot.mounting);
  wcSetValue("wcSxMin", wcFmt(s.robot.search.x_mm[0]));
  wcSetValue("wcSxMax", wcFmt(s.robot.search.x_mm[1]));
  wcSetValue("wcSyMin", wcFmt(s.robot.search.y_mm[0]));
  wcSetValue("wcSyMax", wcFmt(s.robot.search.y_mm[1]));
  wcSetValue("wcSzMin", wcFmt(s.robot.search.z_mm[0]));
  wcSetValue("wcSzMax", wcFmt(s.robot.search.z_mm[1]));
  wcSetValue("wcSyawMin", wcFmt(s.robot.search.yaw_deg[0]));
  wcSetValue("wcSyawMax", wcFmt(s.robot.search.yaw_deg[1]));
  wcSetValue("wcStep", wcFmt(s.robot.search.step_mm));
  wcSetValue("wcStepYaw", wcFmt(s.robot.search.step_yaw_deg));
  wcSetValue("wcFx", wcFmt(s.robot.fixed_pose.x_mm));
  wcSetValue("wcFy", wcFmt(s.robot.fixed_pose.y_mm));
  wcSetValue("wcFz", wcFmt(s.robot.fixed_pose.z_mm));
  wcSetValue("wcFyaw", wcFmt(s.robot.fixed_pose.yaw_deg));
  wcSetValue("wcTcpX", wcFmt(s.robot.tcp_offset_mm[0]));
  wcSetValue("wcTcpY", wcFmt(s.robot.tcp_offset_mm[1]));
  wcSetValue("wcTcpZ", wcFmt(s.robot.tcp_offset_mm[2]));

  wcSetValue("wcWpX", wcFmt(s.workpiece.size_mm[0]));
  wcSetValue("wcWpY", wcFmt(s.workpiece.size_mm[1]));
  wcSetValue("wcWpZ", wcFmt(s.workpiece.size_mm[2]));
  wcSetValue("wcWx", wcFmt(s.workpiece.xyz_mm[0]));
  wcSetValue("wcWy", wcFmt(s.workpiece.xyz_mm[1]));
  wcSetValue("wcWz", wcFmt(s.workpiece.xyz_mm[2]));
  wcSetValue("wcWroll", wcFmt(s.workpiece.rpy_deg[0]));
  wcSetValue("wcWpitch", wcFmt(s.workpiece.rpy_deg[1]));
  wcSetValue("wcWyaw", wcFmt(s.workpiece.rpy_deg[2]));
  wcSetValue("wcWpCollision", s.workpiece.in_collision);
  wcSetValue("wcWpAllowTool", s.workpiece.allow_tool_contact);

  wcRenderFixtureRows(s.fixtures);

  wcSetValue("wcSeamMode", s.seam.mode);
  wcSetValue("wcSeamFace", s.seam.face);
  wcRenderSeamRows(s.seam.points_mm);
  wcSetValue("wcOrient", s.seam.orientation_enabled);
  wcSetValue("wcWorkAngle", wcFmt(s.seam.work_angle_deg));
  wcSetValue("wcTravelAngle", wcFmt(s.seam.travel_angle_deg));
  wcSetValue("wcWorkTol", wcFmt(s.seam.work_tolerance_deg));
  wcSetValue("wcTravelTol", wcFmt(s.seam.travel_tolerance_deg));
  wcSetValue("wcAngleStep", s.seam.angle_step_deg === null ? "" : wcFmt(s.seam.angle_step_deg));
  wcSetValue("wcSpin", s.seam.spin_samples);

  wcSetValue("wcCollision", s.collision.enabled);
  wcSetValue("wcSelfCollision", s.collision.self_collision);
  wcSetValue("wcResolution", wcFmt(s.collision.resolution_rad));
  wcSetValue("wcAdaptive", s.collision.adaptive);
  wcSetValue("wcMinResolution", wcFmt(s.collision.min_resolution_rad));
  wcSetValue("wcMaxSamples", wcFmt(s.collision.max_samples));
  wcSetValue("wcMaxRefinements", wcFmt(s.collision.max_refinements));
  wcSetValue("wcClearance", wcFmt(s.collision.clearance_threshold_mm));

  const e = s.evaluation;
  wcSetValue("wcMargin", wcFmt(e.joint_limit_margin * 100));
  wcSetValue("wcRestarts", wcFmt(e.restarts));
  wcSetValue("wcSeed", wcFmt(e.seed));
  wcSetValue("wcPath", e.path_enabled);
  wcSetValue("wcJump", wcFmt(e.max_joint_jump_deg));
  wcSetValue("wcSeeds", wcFmt(e.seeds_per_layer));
  wcSetValue("wcRobust", e.robustness_enabled);
  wcSetValue("wcRobTrials", wcFmt(e.robustness_trials));
  wcSetValue("wcRobSeed", wcFmt(e.robustness_seed));
  wcSetValue("wcRobRate", wcFmt(e.robustness_required_success_rate * 100));
  wcSetValue("wcRobPlacements", wcFmt(e.robustness_max_placements));
  wcSetValue("wcRobCollision", e.robustness_collision);
  wcSetValue("wcRobustBaseX", wcFmt(e.robustness_base_xyz_mm[0]));
  wcSetValue("wcRobustBaseY", wcFmt(e.robustness_base_xyz_mm[1]));
  wcSetValue("wcRobustBaseZ", wcFmt(e.robustness_base_xyz_mm[2]));
  wcSetValue("wcRobustBaseRoll", wcFmt(e.robustness_base_rpy_deg[0]));
  wcSetValue("wcRobustBasePitch", wcFmt(e.robustness_base_rpy_deg[1]));
  wcSetValue("wcRobustBaseYaw", wcFmt(e.robustness_base_rpy_deg[2]));
  wcSetValue("wcRobustPartX", wcFmt(e.robustness_part_xyz_mm[0]));
  wcSetValue("wcRobustPartY", wcFmt(e.robustness_part_xyz_mm[1]));
  wcSetValue("wcRobustPartZ", wcFmt(e.robustness_part_xyz_mm[2]));
  wcSetValue("wcDense", e.dense_enabled);
  wcSetValue("wcDenseFactor", wcFmt(e.dense_factor));
  wcSetValue("wcDensePlacements", wcFmt(e.dense_max_placements));
  wcSetValue("wcMaxDeviation", e.max_tool_deviation_mm === null ? "" : wcFmt(e.max_tool_deviation_mm));

  wcUpdateDerivedUi();
}

function wcReadSpec() {
  const name = $("wcName").value.trim();
  if (!name) throw new Error("Name must not be empty.");
  const fixt = wcReadFixtures();
  const preservedPartRpy =
    state.workcellSpec?.evaluation?.robustness_part_rpy_deg || [0, 0, 0];
  return {
    schema_version: 1,
    name,
    robot: {
      model: $("wcRobot").value,
      mounting: $("wcMounting").value,
      search: {
        x_mm: [wcReadNumber("wcSxMin", "Search X min"), wcReadNumber("wcSxMax", "Search X max")],
        y_mm: [wcReadNumber("wcSyMin", "Search Y min"), wcReadNumber("wcSyMax", "Search Y max")],
        z_mm: [wcReadNumber("wcSzMin", "Search Z min"), wcReadNumber("wcSzMax", "Search Z max")],
        yaw_deg: [wcReadNumber("wcSyawMin", "Search yaw min"), wcReadNumber("wcSyawMax", "Search yaw max")],
        step_mm: wcReadNumber("wcStep", "Placement step"),
        step_yaw_deg: wcReadNumber("wcStepYaw", "Yaw step"),
      },
      fixed_pose: {
        x_mm: wcReadNumber("wcFx", "Fixed base X"),
        y_mm: wcReadNumber("wcFy", "Fixed base Y"),
        z_mm: wcReadNumber("wcFz", "Fixed base Z"),
        yaw_deg: wcReadNumber("wcFyaw", "Fixed base yaw"),
      },
      tcp_offset_mm: [
        wcReadNumber("wcTcpX", "TCP X"),
        wcReadNumber("wcTcpY", "TCP Y"),
        wcReadNumber("wcTcpZ", "TCP Z"),
      ],
    },
    workpiece: {
      name: "workpiece",
      size_mm: [
        wcReadNumber("wcWpX", "Workpiece length X"),
        wcReadNumber("wcWpY", "Workpiece width Y"),
        wcReadNumber("wcWpZ", "Workpiece height Z"),
      ],
      xyz_mm: [
        wcReadNumber("wcWx", "Workpiece centre X"),
        wcReadNumber("wcWy", "Workpiece centre Y"),
        wcReadNumber("wcWz", "Workpiece centre Z"),
      ],
      rpy_deg: [
        wcReadNumber("wcWroll", "Workpiece roll"),
        wcReadNumber("wcWpitch", "Workpiece pitch"),
        wcReadNumber("wcWyaw", "Workpiece yaw"),
      ],
      in_collision: $("wcWpCollision").checked,
      allow_tool_contact: $("wcWpAllowTool").checked,
    },
    fixtures: fixt,
    seam: {
      mode: $("wcSeamMode").value,
      face: $("wcSeamFace").value,
      points_mm: wcReadSeamPoints(),
      orientation_enabled: $("wcOrient").checked,
      work_angle_deg: wcReadNumber("wcWorkAngle", "Work angle"),
      travel_angle_deg: wcReadNumber("wcTravelAngle", "Travel angle"),
      work_tolerance_deg: wcReadNumber("wcWorkTol", "Work tolerance"),
      travel_tolerance_deg: wcReadNumber("wcTravelTol", "Travel tolerance"),
      angle_step_deg: wcReadBlankableNumber("wcAngleStep", "Angle step"),
      spin_samples: wcReadInteger("wcSpin", "Spin samples"),
    },
    collision: {
      enabled: $("wcCollision").checked,
      self_collision: $("wcSelfCollision").checked,
      resolution_rad: wcReadNumber("wcResolution", "Collision resolution"),
      adaptive: $("wcAdaptive").checked,
      min_resolution_rad: wcReadNumber("wcMinResolution", "Minimum resolution"),
      max_samples: wcReadInteger("wcMaxSamples", "Maximum samples"),
      max_refinements: wcReadInteger("wcMaxRefinements", "Maximum refinements"),
      clearance_threshold_mm: wcReadNumber("wcClearance", "Clearance threshold"),
    },
    evaluation: {
      joint_limit_margin: wcReadNumber("wcMargin", "Joint margin") / 100,
      restarts: wcReadInteger("wcRestarts", "IK restarts"),
      seed: wcReadInteger("wcSeed", "Run seed"),
      path_enabled: $("wcPath").checked,
      max_joint_jump_deg: wcReadNumber("wcJump", "Max joint jump"),
      seeds_per_layer: wcReadInteger("wcSeeds", "Seeds per layer"),
      robustness_enabled: $("wcRobust").checked,
      robustness_trials: wcReadInteger("wcRobTrials", "Robustness trials"),
      robustness_seed: wcReadInteger("wcRobSeed", "Robustness seed"),
      robustness_required_success_rate: wcReadNumber("wcRobRate", "Required success rate") / 100,
      robustness_max_placements: wcReadInteger("wcRobPlacements", "Robustness max placements"),
      robustness_collision: $("wcRobCollision").checked,
      robustness_base_xyz_mm: [
        wcReadNumber("wcRobustBaseX", "Base X ±"),
        wcReadNumber("wcRobustBaseY", "Base Y ±"),
        wcReadNumber("wcRobustBaseZ", "Base Z ±"),
      ],
      robustness_base_rpy_deg: [
        wcReadNumber("wcRobustBaseRoll", "Base roll ±"),
        wcReadNumber("wcRobustBasePitch", "Base pitch ±"),
        wcReadNumber("wcRobustBaseYaw", "Base yaw ±"),
      ],
      robustness_part_xyz_mm: [
        wcReadNumber("wcRobustPartX", "Part X ±"),
        wcReadNumber("wcRobustPartY", "Part Y ±"),
        wcReadNumber("wcRobustPartZ", "Part Z ±"),
      ],
      robustness_part_rpy_deg: preservedPartRpy,
      dense_enabled: $("wcDense").checked,
      dense_factor: wcReadInteger("wcDenseFactor", "Dense factor"),
      dense_max_placements: wcReadInteger("wcDensePlacements", "Dense max placements"),
      max_tool_deviation_mm: wcReadBlankableNumber("wcMaxDeviation", "Tool deviation gate"),
    },
  };
}

// ---------------------------------------------------------------- derived UI

function wcUpdateDerivedUi() {
  if (!$("wcName")) return;
  const mounting = $("wcMounting").value;
  $("wcWallNote").hidden = mounting !== "wall";
  $("wcFloorSearch").hidden = mounting !== "floor";
  $("wcFixedPose").hidden = mounting !== "custom_pose";

  const pathOn = $("wcPath").checked;
  $("wcPathOpts").hidden = !pathOn;
  if (!pathOn) {
    $("wcRobust").checked = false;
    $("wcDense").checked = false;
  }
  $("wcRobust").disabled = !pathOn;
  $("wcDense").disabled = !pathOn;
  const dep = $("wcDependencyNote");
  dep.hidden = pathOn;
  dep.textContent = pathOn
    ? ""
    : "Path continuity is off. Robustness and dense validation need path continuity, so they are disabled.";

  const collisionOn = $("wcCollision").checked;
  $("wcCollisionOpts").hidden = !collisionOn;
  if (!collisionOn) $("wcRobCollision").checked = false;
  $("wcRobCollision").disabled = !collisionOn;

  $("wcRobustOpts").hidden = !$("wcRobust").checked;
  $("wcDenseOpts").hidden = !$("wcDense").checked;

  $("wcOrientNote").textContent = $("wcOrient").checked
    ? "Tool +Z follows the sampled work and travel angles inside their tolerances."
    : "Orientation off: tool +Z is fixed to the inward face normal (-surface normal). Work and travel angle fields are ignored.";

  const face = $("wcSeamFace").value;
  const info = WC_FACE_TEXT[face] || WC_FACE_TEXT.top;
  const size = ["wcWpX", "wcWpY", "wcWpZ"].map((id) => Number($(id).value));
  const half = (axis) => (Number.isFinite(size[axis]) && size[axis] > 0 ? (size[axis] / 2).toFixed(1) : "?");
  $("wcSeamFrame").textContent =
    `Face ${face}: surface normal ${info[0]} in the workpiece frame. ` +
    `u = ${info[1]} (range ± ${half(info[3])} mm), v = ${info[2]} (range ± ${half(info[4])} mm). ` +
    "The coordinates are relative to the face centre. Travel follows P1 → Pn.";

  $("wcAddPoint").hidden = $("wcSeamMode").value !== "multi";
  $("wcCandidates").textContent = state.workcellPreview
    ? `Last compiled grid: ${state.workcellPreview.mounting.grid_count} base candidate(s), ` +
      `${state.workcellPreview.mounting.yaw_count} yaw value(s) per XY.`
    : "";
  $("wcSeamLength").textContent = state.workcellPreview
    ? `Last compiled seam: ${(state.workcellPreview.seam.length_m * 1000).toFixed(1)} mm on the ${state.workcellPreview.seam.face_label}.`
    : "";

  document.querySelectorAll("#wcSeamPoints .seamrow").forEach((row) => {
    const straight = $("wcSeamMode").value === "straight";
    const button = row.querySelector(".seamdel");
    if (button) button.disabled = straight || document.querySelectorAll("#wcSeamPoints .seamrow").length <= 2;
  });
}

// ---------------------------------------------------------------- compile / apply

function wcRefreshButtons() {
  const hasBundle = Boolean(wcSpecValid && wcLastBundle && state.mode === "custom");
  const limited = Boolean(wcLastBundle?.candidate_limit_exceeded);
  const constraints = {
    wcCheck: true,
    wcSearch: true,
    wcRobustness: Boolean(wcLastBundle?.scenario?.robustness),
    wcValidation: Boolean(wcLastBundle?.scenario?.validation),
  };
  Object.entries(constraints).forEach(([id, available]) => {
    const button = $(id);
    if (!button) return;
    const off = !hasBundle || limited || !available;
    button.dataset.off = off ? "1" : "0";
    button.disabled = Boolean(state.busy) || off;
  });
}

function wcSetModeUi(mode) {
  const custom = mode === "custom";
  [["modePremade", !custom], ["modeCustom", custom]].forEach(([id, on]) => {
    const button = $(id);
    if (!button) return;
    button.classList.toggle("on", on);
    button.setAttribute("aria-selected", on ? "true" : "false");
  });
  $("premadeBar").hidden = custom;
  $("customBar").hidden = !custom;
  $("premadePanel").hidden = custom;
  $("customPanel").hidden = !custom;
  $("premadeWorkcellCard").hidden = custom;
  $("customEditorCard").hidden = !custom;
}

async function wcPost(path, payload) {
  const response = await fetch(path, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  const data = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
  return data;
}

function wcApplyBundle(data, options = {}) {
  const resetBase = Boolean(options.resetBase) || $("wcBaseX").value === "";
  state.mode = "custom";
  state.workcellSpec = data.workcell;
  state.workcellPreview = data.preview;
  state.scenario = data.scenario;
  state.scenarioId = data.scenario.id;
  state.limits = data.limits || {};
  state.gridCandidates = [];
  state.gridRefresh = null;
  state.robustPlacements = [];
  state.lastCheck = null;
  renderScenario(resetBase);
  wcLastBundle = data;
  wcSpecValid = true;
  wcUpdateDerivedUi();
  wcRefreshButtons();
  clearResults();
  renderCustomPreview();
}

function wcScheduleCompile(delay = 250) {
  clearTimeout(wcCompileTimer);
  wcCompileTimer = setTimeout(() => {
    wcCompileTimer = null;
    wcCompileNow();
  }, delay);
}

async function wcCompileNow(options = {}) {
  clearTimeout(wcCompileTimer);
  wcCompileTimer = null;
  const seq = ++wcCompileSeq;
  let spec;
  try {
    spec = wcReadSpec();
  } catch (err) {
    wcSpecValid = false;
    wcSetStatus(err.message, true);
    wcRefreshButtons();
    return null;
  }
  wcSetStatus("Compiling…");
  try {
    const data = await wcPost("/api/workcells/compile", { workcell: spec });
    if (seq !== wcCompileSeq) return null;
    wcApplyBundle(data, { resetBase: options.resetBase });
    const total = data.preview.mounting.grid_count;
    const limitNote = data.candidate_limit_exceeded
      ? ` This grid has ${total} candidates, above this server's limit of ${data.limits.max_candidates}. Narrow the bounds or increase the step to run checks.`
      : "";
    wcSetStatus(
      `${data.candidate_limit_exceeded ? "Compiled with a limit warning" : "Compiled"}: ${total} base candidate${total === 1 ? "" : "s"}, ${data.scenario.waypoints} seam waypoint${data.scenario.waypoints === 1 ? "" : "s"}.${limitNote}`,
      data.candidate_limit_exceeded
    );
    wcRefreshButtons();
    return data;
  } catch (err) {
    if (seq !== wcCompileSeq) return null;
    wcSpecValid = false;
    wcSetStatus(err.message, true);
    wcRefreshButtons();
    return null;
  }
}

// ---------------------------------------------------------------- preview drawing

function wcVecText(list) {
  return `[${list.map((value) => Number(value).toFixed(4)).join(", ")}]`;
}

function wcDrawArrow(view, parts, from, to, color, label, options = {}) {
  const x1 = view.X(from[0]);
  const y1 = view.Y(from[1]);
  const x2 = view.X(to[0]);
  const y2 = view.Y(to[1]);
  if (Math.hypot(x2 - x1, y2 - y1) < 1.5) return;
  parts.push(
    `<line x1="${x1.toFixed(1)}" y1="${y1.toFixed(1)}" x2="${x2.toFixed(1)}" y2="${y2.toFixed(1)}" stroke="${color}" stroke-width="${options.width || 1.8}"${options.dash ? ` stroke-dasharray="${options.dash}"` : ""} marker-end="url(#${view.markerId})"/>`
  );
  if (label) {
    const t = options.labelAt === "start" ? 0.0 : 1.0;
    const lx = x1 + (x2 - x1) * t + (options.labelDx ?? 6);
    const ly = y1 + (y2 - y1) * t + (options.labelDy ?? -6);
    parts.push(`<text x="${lx.toFixed(1)}" y="${ly.toFixed(1)}" font-size="10" font-weight="600" fill="${color}">${esc(label)}</text>`);
  }
}

function wcRenderView(svg, viewName, preview, scenario, base) {
  const plan = viewName === "plan";
  const W = 640;
  const H = 400;
  const pad = 34;
  const wpOutline = plan ? preview.workpiece.footprint_m : preview.workpiece.xz_outline_m;
  const seamPoints = preview.seam.positions_world_m.map((p) => (plan ? [p[0], p[1]] : [p[0], p[2]]));
  const baseH = plan ? base.x_mm / 1000 : base.x_mm / 1000;
  const baseV = plan ? base.y_mm / 1000 : base.z_mm / 1000;
  const reach = Number(scenario?.plot?.reach_m) || 0;
  const showReach = $("wcShowReach")?.checked;

  const points = [];
  wpOutline.forEach((p) => points.push(p));
  preview.fixtures.forEach((f) => (plan ? f.footprint_m : f.xz_outline_m).forEach((p) => points.push(p)));
  seamPoints.forEach((p) => points.push(p));
  const baseZ = preview.mounting.zs_m[0] ?? 0;
  preview.mounting.candidates_xy_m.forEach((p) => points.push(plan ? [p[0], p[1]] : [p[0], baseZ]));
  if (Number.isFinite(baseH) && Number.isFinite(baseV)) {
    points.push([baseH, baseV]);
    if (showReach && reach > 0) {
      points.push([baseH - reach, baseV - reach], [baseH + reach, baseV + reach]);
    }
  }
  if (!points.length) points.push([0, 0]);

  let minH = Math.min(...points.map((p) => p[0]));
  let maxH = Math.max(...points.map((p) => p[0]));
  let minV = Math.min(...points.map((p) => p[1]));
  let maxV = Math.max(...points.map((p) => p[1]));
  const aspect = (W - 2 * pad) / (H - 2 * pad);
  const centreH = (minH + maxH) / 2;
  const centreV = (minV + maxV) / 2;
  let spanH = Math.max(maxH - minH, 0.25) * 1.18;
  let spanV = Math.max(maxV - minV, 0.25) * 1.18;
  if (spanH / spanV > aspect) spanV = spanH / aspect;
  else spanH = spanV * aspect;
  minH = centreH - spanH / 2;
  maxH = centreH + spanH / 2;
  minV = centreV - spanV / 2;
  maxV = centreV + spanV / 2;
  const scale = Math.min((W - 2 * pad) / (maxH - minH), (H - 2 * pad) / (maxV - minV));
  const drawW = (maxH - minH) * scale;
  const drawH = (maxV - minV) * scale;
  const ox = (W - drawW) / 2;
  const oy = (H - drawH) / 2;
  const X = (h) => ox + (h - minH) * scale;
  const Y = (v) => oy + drawH - (v - minV) * scale;
  const view = { X, Y, scale, ox, oy, drawW, drawH, minH, maxH, minV, maxV, markerId: `wcArrow-${viewName}` };
  const parts = [];

  parts.push(
    `<defs><marker id="${view.markerId}" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" fill="context-stroke"/></marker></defs>`
  );
  parts.push(`<rect x="${ox.toFixed(1)}" y="${oy.toFixed(1)}" width="${drawW.toFixed(1)}" height="${drawH.toFixed(1)}" fill="#ffffff" stroke="#e2e8f0"/>`);

  if (showReach && reach > 0 && Number.isFinite(baseH) && Number.isFinite(baseV)) {
    parts.push(
      `<circle cx="${X(baseH).toFixed(1)}" cy="${Y(baseV).toFixed(1)}" r="${(reach * scale).toFixed(1)}" fill="none" stroke="#1d4ed8" stroke-width="1.2" stroke-dasharray="6 5" opacity="0.55"/>`
    );
  }

  const poly = (outline) =>
    outline.map((p) => `${X(p[0]).toFixed(1)},${Y(p[1]).toFixed(1)}`).join(" ");
  const centroid = (outline) => [
    outline.reduce((sum, p) => sum + p[0], 0) / outline.length,
    outline.reduce((sum, p) => sum + p[1], 0) / outline.length,
  ];

  // Workpiece box, draggable.
  const wpCentre = centroid(wpOutline);
  parts.push(`<g class="wcdrag" data-drag-kind="workpiece" data-drag-index="0">
    <polygon points="${poly(wpOutline)}" fill="#e8efff" stroke="#1d4ed8" stroke-width="1.6"/>
    <text x="${X(wpCentre[0]).toFixed(1)}" y="${Y(wpCentre[1]).toFixed(1)}" text-anchor="middle" font-size="11" font-weight="600" fill="#1d4ed8">${esc(preview.workpiece.name)}</text>
  </g>`);

  // Fixtures and obstacles, draggable.
  preview.fixtures.forEach((fixture, index) => {
    const outline = plan ? fixture.footprint_m : fixture.xz_outline_m;
    const centre = centroid(outline);
    const cls = fixture.in_collision ? "wcobj-col" : "wcobj-preview";
    parts.push(`<g class="wcdrag" data-drag-kind="fixture" data-drag-index="${index}">
      <polygon points="${poly(outline)}" class="${cls}" stroke-width="1.3"/>
      <text x="${X(centre[0]).toFixed(1)}" y="${Y(centre[1]).toFixed(1)}" text-anchor="middle" font-size="10" fill="#475569">${esc(fixture.name)}</text>
    </g>`);
  });

  // Base grid candidates as points.
  const ys = new Set();
  preview.mounting.candidates_xy_m.forEach((p) => {
    const key = `${p[0]}|${p[1]}`;
    if (ys.has(key)) return;
    ys.add(key);
    const h = p[0];
    const v = plan ? p[1] : baseZ;
    parts.push(`<circle cx="${X(h).toFixed(1)}" cy="${Y(v).toFixed(1)}" r="3" fill="#ffffff" stroke="#64748b" stroke-width="1"/>`);
  });

  // Seam, waypoints and travel arrow.
  if (seamPoints.length > 1) {
    const pts = seamPoints.map((p) => `${X(p[0]).toFixed(1)},${Y(p[1]).toFixed(1)}`).join(" ");
    parts.push(`<polyline points="${pts}" fill="none" stroke="#0f172a" stroke-width="2.4" marker-end="url(#${view.markerId})"/>`);
  }
  seamPoints.forEach((p, index) => {
    parts.push(`<circle cx="${X(p[0]).toFixed(1)}" cy="${Y(p[1]).toFixed(1)}" r="4" fill="#0f172a" stroke="#ffffff" stroke-width="1.5"/>`);
    parts.push(`<text x="${(X(p[0]) + 7).toFixed(1)}" y="${(Y(p[1]) - 7).toFixed(1)}" font-size="10" font-weight="600" fill="#0f172a">P${index + 1}</text>`);
  });

  // Surface normal and torch axis at the seam midpoint.
  const seamMid = seamPoints.length
    ? [
        seamPoints.reduce((sum, p) => sum + p[0], 0) / seamPoints.length,
        seamPoints.reduce((sum, p) => sum + p[1], 0) / seamPoints.length,
      ]
    : null;
  const projectDir = (dir) => (plan ? [dir[0], dir[1]] : [dir[0], dir[2]]);
  const scaleDir = (d) => {
    const length = Math.hypot(d[0], d[1]);
    return length > 1e-6 ? [d[0] / length, d[1] / length] : [0, 0];
  };
  if (seamMid) {
    const normal2 = scaleDir(projectDir(preview.seam.surface_normal_world));
    wcDrawArrow(view, parts, seamMid, [seamMid[0] + normal2[0] * 0.09, seamMid[1] + normal2[1] * 0.09], "#0f766e", "N", { labelDx: 4, labelDy: -4 });
    const torch2 = scaleDir(projectDir(preview.seam.torch_axis_world));
    wcDrawArrow(view, parts, seamMid, [seamMid[0] + torch2[0] * 0.07, seamMid[1] + torch2[1] * 0.07], "#b45309", "tool +Z", { labelDx: 4, labelDy: 10 });
  }

  // Workpiece frame axes at its origin.
  const origin = plan ? preview.workpiece_frame.origin_m.slice(0, 2) : [preview.workpiece_frame.origin_m[0], preview.workpiece_frame.origin_m[2]];
  const axes = preview.workpiece_frame.axes_world;
  const axisSpecs = plan
    ? [["x", "x", "#1d4ed8"], ["y", "y", "#15803d"]]
    : [["x", "x", "#1d4ed8"], ["z", "z", "#b45309"]];
  axisSpecs.forEach(([key, label, color]) => {
    const dir3 = axes[key];
    const dir2 = scaleDir(projectDir(dir3));
    wcDrawArrow(view, parts, origin, [origin[0] + dir2[0] * 0.08, origin[1] + dir2[1] * 0.08], color, `wp ${label}`, { labelDx: 4, labelDy: 11, width: 1.5 });
  });
  parts.push(`<circle cx="${X(origin[0]).toFixed(1)}" cy="${Y(origin[1]).toFixed(1)}" r="2.6" fill="#0f172a"/>`);

  // Selected test base.
  if (Number.isFinite(baseH) && Number.isFinite(baseV)) {
    const sx = X(baseH);
    const sy = Y(baseV);
    parts.push(`<polygon points="${sx.toFixed(1)},${(sy - 8).toFixed(1)} ${(sx - 7).toFixed(1)},${(sy + 6).toFixed(1)} ${(sx + 7).toFixed(1)},${(sy + 6).toFixed(1)}" fill="#1d4ed8" stroke="#ffffff" stroke-width="1.5"/>`);
    const vName = plan ? "y" : "z";
    parts.push(`<text x="${(sx + 10).toFixed(1)}" y="${(sy + 15).toFixed(1)}" font-size="10" font-weight="600" fill="#1d4ed8">base (${(baseH * 1000).toFixed(0)}, ${(baseV * 1000).toFixed(0)}) mm</text>`);
    void vName;
  }

  parts.push(`<text x="${(ox + 8).toFixed(1)}" y="${(oy + 16).toFixed(1)}" font-size="10" fill="#64748b">x → (m)   ${plan ? "y" : "z"} ↑ (m)</text>`);

  svg.setAttribute("viewBox", `0 0 ${W} ${H}`);
  svg.innerHTML = parts.join("");
  svg._wcView = { view: viewName, minH, maxH, minV, maxV, scale, ox, oy, drawW, drawH };
}

function wcRenderFrameInfo(preview, scenario) {
  const host = $("wcFrameInfo");
  if (!host) return;
  const block = (title, rows) =>
    `<div class="configblock"><h3>${esc(title)}</h3><dl class="kv">${rows
      .map(([k, v]) => `<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`)
      .join("")}</dl></div>`;
  const seamWorld = preview.seam.positions_world_m.map((p) => wcVecText(p)).join(" ");
  const seamPart = preview.seam.positions_part_m.map((p) => wcVecText(p)).join(" ");
  const candidates = preview.mounting.candidates_xy_m.map((p) => `(${(p[0] * 1000).toFixed(0)}, ${(p[1] * 1000).toFixed(0)})`).join(" ");
  host.innerHTML = [
    block("Workpiece frame (world)", [
      ["Origin (m)", wcVecText(preview.workpiece_frame.origin_m)],
      ["+X axis", wcVecText(preview.workpiece_frame.axes_world.x)],
      ["+Y axis", wcVecText(preview.workpiece_frame.axes_world.y)],
      ["+Z axis", wcVecText(preview.workpiece_frame.axes_world.z)],
      ["Box size (mm)", preview.workpiece.size_mm.map((v) => wcFmt(v)).join(" × ")],
    ]),
    block("Seam on workpiece face", [
      ["Face", preview.seam.face_label],
      ["Waypoints on face (mm)", preview.seam.points_mm.map((p) => `(${wcFmt(p[0])}, ${wcFmt(p[1])})`).join(" → ")],
      ["Waypoints in workpiece frame (m)", seamPart],
      ["Waypoints in world frame (m)", seamWorld],
      ["Surface normal (world)", wcVecText(preview.seam.surface_normal_world)],
      ["Tool +Z axis (world, first waypoint)", wcVecText(preview.seam.torch_axis_world)],
      ["Seam length (mm)", (preview.seam.length_m * 1000).toFixed(1)],
    ]),
    block("Robot mounting and search", [
      ["Mounting", preview.mounting.type],
      ["Base candidates", String(preview.mounting.grid_count)],
      ["Unique base XY (mm)", candidates || "—"],
      ["Grid x values (mm)", preview.mounting.xs_m.map((v) => (v * 1000).toFixed(0)).join(", ")],
      ["Grid y values (mm)", preview.mounting.ys_m.map((v) => (v * 1000).toFixed(0)).join(", ")],
      ["Grid z values (mm)", preview.mounting.zs_m.map((v) => (v * 1000).toFixed(0)).join(", ")],
      ["Yaw values per XY", String(preview.mounting.yaw_count)],
      ["Max reach bound (mm)", ((Number(scenario?.plot?.reach_m) || 0) * 1000).toFixed(0)],
    ]),
  ].join("");
}

function wcRenderCompiledNote() {
  const host = $("wcCompiledNote");
  if (!host) return;
  const preview = state.workcellPreview;
  if (!preview) {
    host.innerHTML = "";
    return;
  }
  const notes = [
    "The workcell compiles through the normal scenario parser. Every check uses the same Python engine as the premade scenarios.",
    "Export YAML writes the compiled scenario YAML plus a comment block. The file still runs in the CLI. Import YAML validates the file safely and restores the editor fields.",
  ];
  if (wcLastBundle?.candidate_limit_exceeded) {
    notes.push(
      `This grid has ${preview.mounting.grid_count} candidates, above the server limit of ${wcLastBundle.limits.max_candidates}. Evaluation buttons stay disabled until you narrow the bounds or increase the step.`
    );
  }
  host.innerHTML = notes.map((text) => `<p>${esc(text)}</p>`).join("");
  host.classList.toggle("warnnote", Boolean(wcLastBundle?.candidate_limit_exceeded));
}

function renderCustomPreview() {
  const planSvg = $("wcPlan");
  const elevSvg = $("wcElev");
  if (!planSvg || !elevSvg) return;
  const preview = state.workcellPreview;
  const scenario = state.scenario;
  if (!preview || !scenario || state.mode !== "custom") {
    planSvg.innerHTML = "";
    elevSvg.innerHTML = "";
    return;
  }
  const base = {
    x_mm: Number($("wcBaseX").value) || 0,
    y_mm: Number($("wcBaseY").value) || 0,
    z_mm: Number($("wcBaseZ").value) || 0,
    yaw_deg: Number($("wcBaseYaw").value) || 0,
  };
  wcRenderView(planSvg, "plan", preview, scenario, base);
  wcRenderView(elevSvg, "elev", preview, scenario, base);

  const total = preview.mounting.grid_count;
  $("wcPreviewMeta").textContent = `${preview.workpiece.name} · ${total} candidate${total === 1 ? "" : "s"} · ${scenario.waypoints} waypoint${scenario.waypoints === 1 ? "" : "s"}${wcSpecValid ? "" : " · last valid compile"}`;
  $("wcPreviewNote").textContent =
    "Drag the workpiece or a fixture box in either view. Plan drag changes X and Y; elevation drag changes X and Z. " +
    "The reach circle is the maximum UR10e reach bound, not a workspace guarantee. Preview shapes come from the Python compiler." +
    (wcSpecValid ? "" : " The form has changes that did not compile; this preview shows the last valid compile.");
  $("wcPrevLegend").innerHTML = [
    `<span><i style="background:#e8efff;border:1px solid #1d4ed8"></i>workpiece box</span>`,
    `<span><i style="background:#e2e8f0;border:1px solid #64748b"></i>fixture / obstacle in collision</span>`,
    `<span><i style="background:#ffffff;border:1px dashed #94a3b8"></i>preview only (not in collision)</span>`,
    `<span><i style="background:#0f172a"></i>seam and travel arrow</span>`,
    `<span><i style="background:#1d4ed8"></i>selected test base</span>`,
    `<span><i style="background:#0f766e"></i>surface normal N</span>`,
    `<span><i style="background:#b45309"></i>tool +Z axis</span>`,
  ].join("");
  wcRenderFrameInfo(preview, scenario);
  wcRenderCompiledNote();
}

window.renderCustomPreview = renderCustomPreview;

// ---------------------------------------------------------------- preview drag

function wcClientToView(svg, event) {
  const layout = svg._wcView;
  if (!layout) return null;
  const matrix = svg.getScreenCTM();
  if (!matrix) return null;
  const point = svg.createSVGPoint();
  point.x = event.clientX;
  point.y = event.clientY;
  const local = point.matrixTransform(matrix.inverse());
  return {
    h: layout.minH + (local.x - layout.ox) / layout.scale,
    v: layout.minV + (layout.oy + layout.drawH - local.y) / layout.scale,
  };
}

function wcDragTargets(kind, index) {
  if (kind === "workpiece") {
    return { x: $("wcWx"), y: $("wcWy"), z: $("wcWz") };
  }
  const row = document.querySelector(`#wcFixtureList .objrow[data-index="${index}"]`);
  if (!row) return null;
  return {
    x: row.querySelector('[data-field="cx"]'),
    y: row.querySelector('[data-field="cy"]'),
    z: row.querySelector('[data-field="cz"]'),
  };
}

function wcAttachDragHandlers(svg) {
  if (!svg || svg._wcDragAttached) return;
  svg._wcDragAttached = true;

  svg.addEventListener("pointerdown", (event) => {
    if (state.busy || wcDrag) return;
    const group = event.target.closest?.("[data-drag-kind]");
    if (!group || !svg.contains(group)) return;
    const layout = svg._wcView;
    if (!layout) return;
    const start = wcClientToView(svg, event);
    if (!start) return;
    const kind = group.dataset.dragKind;
    const index = Number(group.dataset.dragIndex || 0);
    const targets = wcDragTargets(kind, index);
    if (!targets || !targets.x || !targets.y || !targets.z) return;
    const startX = Number(targets.x.value);
    const startY = Number(targets.y.value);
    const startZ = Number(targets.z.value);
    if (![startX, startY, startZ].every(Number.isFinite)) return;
    event.preventDefault();
    wcDrag = {
      svg,
      group,
      layout,
      kind,
      index,
      startH: start.h,
      startV: start.v,
      startX,
      startY,
      startZ,
      targets,
      pointerId: event.pointerId,
      moved: false,
    };
    try {
      svg.setPointerCapture(event.pointerId);
    } catch (err) {
      void err;
    }
    svg.classList.add("wc-dragging");
  });

  svg.addEventListener("pointermove", (event) => {
    if (!wcDrag || wcDrag.svg !== svg || event.pointerId !== wcDrag.pointerId) return;
    const current = wcClientToView(svg, event);
    if (!current) return;
    const deltaH = current.h - wcDrag.startH;
    const deltaV = current.v - wcDrag.startV;
    if (Math.abs(deltaH) < 1e-9 && Math.abs(deltaV) < 1e-9) return;
    wcDrag.moved = true;
    wcDrag.targets.x.value = String(Math.round(wcDrag.startX + deltaH * 1000));
    if (wcDrag.layout.view === "plan") {
      wcDrag.targets.y.value = String(Math.round(wcDrag.startY + deltaV * 1000));
    } else {
      wcDrag.targets.z.value = String(Math.round(wcDrag.startZ + deltaV * 1000));
    }
    const dx = deltaH * wcDrag.layout.scale;
    const dy = -deltaV * wcDrag.layout.scale;
    wcDrag.group.setAttribute("transform", `translate(${dx.toFixed(1)}, ${dy.toFixed(1)})`);
  });

  const finish = (event) => {
    if (!wcDrag || wcDrag.svg !== svg) return;
    const drag = wcDrag;
    wcDrag = null;
    try {
      svg.releasePointerCapture(event.pointerId);
    } catch (err) {
      void err;
    }
    svg.classList.remove("wc-dragging");
    if (drag.moved) {
      wcUpdateDerivedUi();
      wcScheduleCompile(30);
    }
  };
  svg.addEventListener("pointerup", finish);
  svg.addEventListener("pointercancel", finish);
}

// ---------------------------------------------------------------- saved workcells

function wcLoadLibrary() {
  try {
    const raw = localStorage.getItem(WC_STORAGE_KEY);
    if (!raw) return { current: "", items: [] };
    const parsed = JSON.parse(raw);
    const items = Array.isArray(parsed.items)
      ? parsed.items.filter((item) => item && typeof item.name === "string" && item.spec)
      : [];
    return { current: typeof parsed.current === "string" ? parsed.current : "", items };
  } catch (err) {
    void err;
    return { current: "", items: [] };
  }
}

function wcStoreLibrary(library) {
  try {
    localStorage.setItem(WC_STORAGE_KEY, JSON.stringify(library));
    return true;
  } catch (err) {
    wcSetStatus(`This browser blocked local storage: ${err.message}`, true);
    return false;
  }
}

function wcUniqueName(base, library, ignore = null) {
  let clean = String(base || "custom_cell").replace(/[^A-Za-z0-9._-]/g, "_").slice(0, 58) || "custom_cell";
  const taken = new Set(
    library.items
      .filter((item) => item.name.toLowerCase() !== String(ignore || "").toLowerCase())
      .map((item) => item.name.toLowerCase())
  );
  if (!taken.has(clean.toLowerCase())) return clean;
  for (let index = 2; index < 1000; index += 1) {
    const candidate = `${clean}_${index}`.slice(0, 64);
    if (!taken.has(candidate.toLowerCase())) return candidate;
  }
  return `${clean.slice(0, 48)}_${Date.now()}`;
}

function wcRenderSaved() {
  const select = $("wcSaved");
  if (!select) return;
  const library = wcLoadLibrary();
  const options = [`<option value="">— unsaved —</option>`].concat(
    library.items.map((item) => `<option value="${esc(item.name)}">${esc(item.name)}</option>`)
  );
  select.innerHTML = options.join("");
  const current = library.items.some((item) => item.name === library.current) ? library.current : "";
  select.value = current;
  $("wcSavedDesc").textContent = library.items.length
    ? `${library.items.length} saved workcell${library.items.length === 1 ? "" : "s"} in this browser. Export YAML for a portable copy.`
    : "Saved definitions stay in this browser. Export YAML for a portable copy.";
}

async function wcSaveCurrent() {
  const data = await wcCompileNow({ quiet: true });
  if (!data) return;
  const library = wcLoadLibrary();
  const name = data.workcell.name;
  library.items = library.items.filter((item) => item.name.toLowerCase() !== name.toLowerCase());
  library.items.push({ name, spec: data.workcell });
  library.current = name;
  if (wcStoreLibrary(library)) {
    wcRenderSaved();
    wcSetStatus(`Saved "${name}" in this browser. ${data.preview.mounting.grid_count} base candidate(s).`);
  }
}

async function wcNewWorkcell() {
  if (state.busy) return;
  const library = wcLoadLibrary();
  const spec = wcDefaultSpec();
  spec.name = wcUniqueName("custom_cell", library);
  wcLoadEditor(spec);
  library.current = "";
  if (wcStoreLibrary(library)) wcRenderSaved();
  await wcCompileNow({ resetBase: true });
}

async function wcDuplicateCurrent() {
  if (state.busy) return;
  let spec;
  try {
    spec = wcReadSpec();
  } catch (err) {
    wcSetStatus(err.message, true);
    return;
  }
  const library = wcLoadLibrary();
  spec.name = wcUniqueName(`${spec.name}_copy`, library);
  wcLoadEditor(spec);
  const data = await wcCompileNow({ resetBase: true, quiet: true });
  if (!data) return;
  const saved = wcLoadLibrary();
  const name = data.workcell.name;
  saved.items = saved.items.filter((item) => item.name.toLowerCase() !== name.toLowerCase());
  saved.items.push({ name, spec: data.workcell });
  saved.current = name;
  if (wcStoreLibrary(saved)) {
    wcRenderSaved();
    wcSetStatus(`Created "${name}" and saved it in this browser. ${data.preview.mounting.grid_count} base candidate(s).`);
  }
}

async function wcExportYaml() {
  if (state.busy) return;
  const data = await wcCompileNow({ quiet: true });
  if (!data) return;
  const blob = new Blob([data.yaml], { type: "text/yaml;charset=utf-8" });
  const url = URL.createObjectURL(blob);
  const anchor = document.createElement("a");
  anchor.href = url;
  anchor.download = `${data.workcell.name}.yaml`;
  document.body.appendChild(anchor);
  anchor.click();
  anchor.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
  wcSetStatus(`Exported ${data.workcell.name}.yaml (${data.yaml.length} characters).`);
}

async function wcImportYamlFile(event) {
  const input = event.target;
  const file = input.files && input.files[0];
  input.value = "";
  if (!file) return;
  if (file.size > 32000) {
    wcSetStatus("YAML file is too large. The server request body limit is 32 KiB.", true);
    return;
  }
  let text;
  try {
    text = await file.text();
  } catch (err) {
    wcSetStatus(`Could not read ${file.name}: ${err.message}`, true);
    return;
  }
  wcSetStatus(`Checking ${file.name}…`);
  try {
    const data = await wcPost("/api/workcells/validate", { yaml: text });
    wcSetModeUi("custom");
    state.mode = "custom";
    wcLoadEditor(data.workcell);
    wcApplyBundle(data, { resetBase: true });
    wcSetStatus(
      `Imported "${data.workcell.name}" from ${file.name}. ${data.preview.mounting.grid_count} base candidate(s), ${data.scenario.waypoints} seam waypoint(s).`
    );
  } catch (err) {
    wcSetStatus(err.message, true);
  }
}

// ---------------------------------------------------------------- mode switching

async function wcSwitchToCustom() {
  if (state.busy || state.mode === "custom") return;
  const library = wcLoadLibrary();
  let spec = null;
  const current = library.items.find((item) => item.name === library.current);
  if (current) spec = wcDeepCopy(current.spec);
  else if (library.items.length) spec = wcDeepCopy(library.items[library.items.length - 1].spec);
  else spec = wcDefaultSpec();
  wcSetModeUi("custom");
  state.mode = "custom";
  wcSpecValid = false;
  wcLastBundle = null;
  state.workcellSpec = null;
  state.workcellPreview = null;
  clearResults();
  wcLoadEditor(spec);
  wcRenderSaved();
  wcSetStatus("");
  await wcCompileNow({ resetBase: true });
}

async function wcSwitchToPremade() {
  if (state.busy || state.mode === "premade") return;
  clearTimeout(wcCompileTimer);
  wcCompileTimer = null;
  wcCompileSeq += 1;
  wcSpecValid = false;
  wcLastBundle = null;
  wcSetModeUi("premade");
  state.mode = "premade";
  state.workcellSpec = null;
  state.workcellPreview = null;
  state.lastCheck = null;
  clearResults();
  const id = state.premadeId || $("scenario").value;
  if (id) await loadScenario(id);
}

async function wcEnterCustomWithSpec(spec, statusText) {
  wcSetModeUi("custom");
  state.mode = "custom";
  wcSpecValid = false;
  wcLastBundle = null;
  state.workcellSpec = null;
  state.workcellPreview = null;
  clearResults();
  wcLoadEditor(spec);
  wcRenderSaved();
  const data = await wcCompileNow({ resetBase: true });
  if (data && statusText) wcSetStatus(statusText);
  return data;
}

async function wcDuplicatePremade() {
  if (state.busy) return;
  const id = $("scenario").value;
  if (!id) return;
  try {
    const response = await fetch(`/api/scenarios/${encodeURIComponent(id)}/workcell`);
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `server returned ${response.status}`);
    const name = data.workcell.name;
    await wcEnterCustomWithSpec(
      data.workcell,
      `Copied premade scenario "${id}" into the custom editor as "${name}". The workpiece box is a screen around its seam; collision behaviour is preserved.`
    );
  } catch (err) {
    showError(err.message);
  }
}

// ---------------------------------------------------------------- editor events

function wcOnEditorChange(event) {
  const target = event.target;
  if (!target || !target.closest) return;
  if (WC_BASE_IDS.includes(target.id)) {
    renderCustomPreview();
    return;
  }
  if (target.id === "wcSeamMode" && target.value === "straight") {
    try {
      const points = wcReadSeamPoints().slice(0, 2);
      if (points.length === 2) wcRenderSeamRows(points);
    } catch (err) {
      wcSetStatus(err.message, true);
      return;
    }
  }
  wcUpdateDerivedUi();
  const immediate = target.tagName === "SELECT" || target.type === "checkbox";
  wcScheduleCompile(immediate ? 0 : 250);
}

function wcOnEditorClick(event) {
  const button = event.target.closest?.("button");
  if (!button) return;
  if (button.id === "wcAddFixture") {
    const rows = document.querySelectorAll("#wcFixtureList .objrow");
    if (rows.length >= 8) {
      wcSetStatus("At most 8 fixtures or obstacles are supported.", true);
      return;
    }
    let fixtures;
    try {
      fixtures = wcReadFixtures();
    } catch (err) {
      wcSetStatus(err.message, true);
      return;
    }
    const existing = new Set(fixtures.map((item) => item.name.toLowerCase()));
    let index = fixtures.length + 1;
    let name = `fixture_${index}`;
    while (existing.has(name.toLowerCase())) {
      index += 1;
      name = `fixture_${index}`;
    }
    fixtures.push({
      name,
      kind: "fixture",
      size_mm: [160, 120, 100],
      xyz_mm: [450, 180, 150],
      rpy_deg: [0, 0, 0],
      in_collision: true,
      allow_tool_contact: false,
    });
    wcRenderFixtureRows(fixtures);
    wcUpdateDerivedUi();
    wcScheduleCompile(30);
    return;
  }
  const action = button.dataset.action;
  if (action === "remove-fixture") {
    const row = button.closest(".objrow");
    if (!row) return;
    row.remove();
    wcRenumberFixtureRows();
    if (!document.querySelector("#wcFixtureList .objrow")) {
      wcRenderFixtureRows([]);
    }
    wcUpdateDerivedUi();
    wcScheduleCompile(30);
    return;
  }
  if (action === "remove-point") {
    if (button.disabled) return;
    const row = button.closest(".seamrow");
    if (!row) return;
    try {
      const points = wcReadSeamPoints();
      if (points.length <= 2) return;
      points.splice(Number(row.dataset.index), 1);
      wcRenderSeamRows(points);
      wcUpdateDerivedUi();
      wcScheduleCompile(30);
    } catch (err) {
      wcSetStatus(err.message, true);
    }
  }
}

function wcBindEvents() {
  $("modePremade")?.addEventListener("click", wcSwitchToPremade);
  $("modeCustom")?.addEventListener("click", wcSwitchToCustom);
  $("duplicatePremade")?.addEventListener("click", wcDuplicatePremade);
  $("reloadScenario")?.addEventListener("click", () => {
    // app.js already binds Reload; this keeps the mode bar state in sync.
  });

  const form = $("wcEditorForm");
  if (form) {
    form.addEventListener("input", wcOnEditorChange);
    form.addEventListener("change", wcOnEditorChange);
    form.addEventListener("click", wcOnEditorClick);
  }
  WC_BASE_IDS.forEach((id) => {
    $(id)?.addEventListener("input", renderCustomPreview);
    $(id)?.addEventListener("change", renderCustomPreview);
  });
  $("wcShowReach")?.addEventListener("change", renderCustomPreview);

  $("wcCheck")?.addEventListener("click", checkBase);
  $("wcSearch")?.addEventListener("click", searchGrid);
  $("wcRobustness")?.addEventListener("click", runRobustness);
  $("wcValidation")?.addEventListener("click", runValidation);
  $("wcNew")?.addEventListener("click", wcNewWorkcell);
  $("wcSave")?.addEventListener("click", wcSaveCurrent);
  $("wcDuplicate")?.addEventListener("click", wcDuplicateCurrent);
  $("wcExport")?.addEventListener("click", wcExportYaml);
  $("wcImportBtn")?.addEventListener("click", () => $("wcImport")?.click());
  $("wcImport")?.addEventListener("change", wcImportYamlFile);
  $("wcSaved")?.addEventListener("change", async (event) => {
    if (state.busy) return;
    const name = event.target.value;
    const library = wcLoadLibrary();
    const item = library.items.find((entry) => entry.name === name);
    if (!item) return;
    wcLoadEditor(wcDeepCopy(item.spec));
    library.current = name;
    if (wcStoreLibrary(library)) wcRenderSaved();
    await wcCompileNow({ resetBase: true });
    const data = wcLastBundle;
    if (data && wcSpecValid) {
      wcSetStatus(`Loaded saved workcell "${name}". ${data.preview.mounting.grid_count} base candidate(s).`);
    }
  });

  $("wcAddPoint")?.addEventListener("click", () => {
    try {
      const points = wcReadSeamPoints();
      if (points.length >= 200) {
        wcSetStatus("At most 200 seam waypoints are supported.", true);
        return;
      }
      const last = points[points.length - 1];
      points.push([last[0] + 10, last[1]]);
      wcRenderSeamRows(points);
      wcUpdateDerivedUi();
      wcScheduleCompile(30);
    } catch (err) {
      wcSetStatus(err.message, true);
    }
  });
  $("wcReverseSeam")?.addEventListener("click", () => {
    try {
      const points = wcReadSeamPoints();
      points.reverse();
      wcRenderSeamRows(points);
      wcUpdateDerivedUi();
      wcScheduleCompile(30);
    } catch (err) {
      wcSetStatus(err.message, true);
    }
  });

  wcAttachDragHandlers($("wcPlan"));
  wcAttachDragHandlers($("wcElev"));

  wcRefreshButtons();
  wcRenderSaved();

  const params = new URLSearchParams(location.search);
  if (params.get("mode") === "custom") {
    const started = Date.now();
    const wait = () => {
      if (state.scenario || Date.now() - started > 15000) {
        wcSwitchToCustom();
        return;
      }
      setTimeout(wait, 50);
    };
    wait();
  }
}

wcBindEvents();
