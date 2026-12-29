/**
 * ir.js — Declarative Homoiconic Machine Spec IR (LBL 0.2 Prototype)
 *
 * "Data-as-code without Turing-complete bloat":
 * Every machine class is pure JSON-serializable data composed from 4 fixed primitives:
 *   1. `nodes`       : named anchor points [x, y, z?] (+ optional `fixed: true`)
 *   2. `controls`    : declared interactive inputs / sliders / animated drivers
 *   3. `drivers`     : pure-data kinematics linking a node to a control (`orbit`, `linear`)
 *   4. `constraints` : only 4 universal kinds — `distance`, `ratio`, `actuator`, `weld`
 *
 * ONE single evaluator (`evaluateMachine`) executes ANY spec through `engine.js`.
 * No `if (activeMech.mode === "...")` whackamole!
 */

const IR_LANGUAGE = "frontier.lego.machine";
const IR_VERSION = "0.2";
export const LAYER_SPACING = 20;
const ALLOWED_CONSTRAINTS = new Set(["distance", "ratio", "actuator", "weld"]);
const ALLOWED_DRIVERS = new Set(["orbit"]);

export function validateMachineSpec(spec) {
  if (!spec || typeof spec !== "object") {
    throw new Error("Machine spec must be a JSON object.");
  }
  if (spec.language !== IR_LANGUAGE || spec.version !== IR_VERSION) {
    throw new Error(`Expected ${IR_LANGUAGE} v${IR_VERSION} machine spec.`);
  }
  if (typeof spec.id !== "string" || !spec.id) {
    throw new Error("Machine spec requires a nonempty string id.");
  }
  if (!spec.nodes || typeof spec.nodes !== "object") {
    throw new Error("Machine spec requires a nodes dictionary.");
  }

  const nodeIds = new Set(Object.keys(spec.nodes));
  for (const [id, node] of Object.entries(spec.nodes)) {
    if (!Array.isArray(node?.pos) || node.pos.length < 2 || !node.pos.every(Number.isFinite)) {
      throw new Error(`Node "${id}" must have a numeric pos array [x, y] or [x, y, z].`);
    }
  }

  const controlIds = new Set(Object.keys(spec.controls || {}));
  for (const [id, ctrl] of Object.entries(spec.controls || {})) {
    if (!Number.isFinite(ctrl?.min) || !Number.isFinite(ctrl?.max) || !Number.isFinite(ctrl?.default)) {
      throw new Error(`Control "${id}" must define finite min, max, and default.`);
    }
  }

  for (const drv of spec.drivers || []) {
    if (!ALLOWED_DRIVERS.has(drv?.type)) {
      throw new Error(`Unsupported driver type "${String(drv?.type)}".`);
    }
    if (!nodeIds.has(drv.node)) {
      throw new Error(`Driver references unknown node "${String(drv.node)}".`);
    }
    if (!nodeIds.has(drv.center)) {
      throw new Error(`Driver references unknown center node "${String(drv.center)}".`);
    }
    if (!controlIds.has(drv.control)) {
      throw new Error(`Driver references unknown control "${String(drv.control)}".`);
    }
  }

  for (const c of spec.constraints || []) {
    if (!ALLOWED_CONSTRAINTS.has(c?.type)) {
      throw new Error(`Unsupported constraint type "${String(c?.type)}".`);
    }
    if (c.type === "distance" || c.type === "actuator" || c.type === "weld") {
      if (!nodeIds.has(c.a) || !nodeIds.has(c.b)) {
        throw new Error(`Constraint "${c.id || c.type}" references unknown node(s).`);
      }
      if (c.type === "distance" && (!Number.isFinite(c.length) || c.length <= 0)) {
        throw new Error(`Distance constraint "${c.a}-${c.b}" requires positive length.`);
      }
    }
    if (c.type === "ratio") {
      if (!c.terms || typeof c.terms !== "object" || Object.keys(c.terms).length === 0) {
        throw new Error(`Ratio constraint "${c.id || "ratio"}" requires non-empty terms.`);
      }
    }
  }

  for (const bar of spec.bars || []) {
    if (!nodeIds.has(bar.a) || !nodeIds.has(bar.b)) {
      throw new Error(`Bar "${bar.id || ""}" references unknown node(s).`);
    }
  }

  return spec;
}

/**
 * Evaluate ANY validated declarative machine spec through the unified `engine.js` primitives.
 */
export function evaluateMachine(spec, {
  engine,
  t = 0,
  controlValues = {},
  prevNodes = null,
  iterations = 64,
  tol = 0.15,
} = {}) {
  if (!engine) throw new Error("evaluateMachine requires an engine instance.");
  validateMachineSpec(spec);

  // 1. Resolve control values (explicit override > animation rule > default)
  const controls = {};
  for (const [id, ctrl] of Object.entries(spec.controls || {})) {
    if (Number.isFinite(controlValues[id])) {
      controls[id] = Math.max(ctrl.min, Math.min(ctrl.max, controlValues[id]));
    } else if (ctrl.animate) {
      const { kind = "sin", rate = 1, amp = 1, bias = ctrl.default, phase = 0 } = ctrl.animate;
      const raw = kind === "linear"
        ? bias + t * rate
        : bias + Math.sin(t * rate + phase) * amp;
      controls[id] = Math.max(ctrl.min, Math.min(ctrl.max, raw));
    } else {
      controls[id] = ctrl.default;
    }
  }

  // 2. Seed 3D node positions (warm-start from prevNodes if provided!)
  const nodes = {};
  const pinned = {};
  for (const [id, def] of Object.entries(spec.nodes)) {
    const start = prevNodes?.[id] || def.pos;
    nodes[id] = [start[0], start[1], start[2] ?? 0];
    if (def.fixed) pinned[id] = [def.pos[0], def.pos[1], def.pos[2] ?? 0];
  }

  // 3. Apply declarative drivers (2D planar XY or 3D vertical radial plane via `azimuth`)
  for (const drv of spec.drivers || []) {
    if (drv.type === "orbit") {
      const center = pinned[drv.center] || nodes[drv.center];
      const angle = (controls[drv.control] || 0) + (drv.phase || 0);
      const radius = drv.radius ?? 20;
      const pos = Number.isFinite(drv.azimuth)
        ? [
            center[0] + Math.cos(drv.azimuth) * Math.cos(angle) * radius,
            center[1] + Math.sin(angle) * radius,
            center[2] + Math.sin(drv.azimuth) * Math.cos(angle) * radius,
          ]
        : [
            center[0] + Math.cos(angle) * radius,
            center[1] + Math.sin(angle) * radius,
            center[2] ?? 0,
          ];
      nodes[drv.node] = pos;
      pinned[drv.node] = pos;
    }
  }

  // 4. Solve 3D distance-constraint graph (4-bar, 6-bar, walking leg, 3D delta robot...)
  const distEdges = (spec.constraints || [])
    .filter((c) => c.type === "distance")
    .map((c) => ({ a: c.a, b: c.b, length: c.length }));

  let distResult = { nodes, maxResidual: 0, converged: true, unmetEdges: [] };
  if (distEdges.length > 0) {
    distResult = engine.solveDistanceConstraints({
      nodes,
      edges: distEdges,
      pinned,
      iterations,
      tol,
    });
  }
  const solvedNodes = distResult.nodes;

  // 5. Evaluate derived nodes (pure collinear / offset expressions for feet, tips, couplers)
  for (const [id, def] of Object.entries(spec.nodes)) {
    if (def.derive?.type === "extrapolate") {
      const pA = solvedNodes[def.derive.from];
      const pB = solvedNodes[def.derive.through];
      const s = def.derive.scale ?? 1;
      if (pA && pB) {
        solvedNodes[id] = [
          pB[0] + (pB[0] - pA[0]) * s,
          pB[1] + (pB[1] - pA[1]) * s,
          (pB[2] ?? 0) + ((pB[2] ?? 0) - (pA[2] ?? 0)) * s,
        ];
      }
    }
  }

  // 6. Solve linear ratio constraints (gears, Willis planetary, open differentials...)
  const ratioConstraints = (spec.constraints || [])
    .filter((c) => c.type === "ratio")
    .map((c) => ({ id: c.id || "ratio", terms: c.terms, rhs: c.rhs ?? 0 }));
  let ratioResult = null;
  if (ratioConstraints.length > 0) {
    const ratioPinned = {};
    for (const [k, v] of Object.entries(spec.pinnedRatios || {})) {
      ratioPinned[k] = Number.isFinite(controlValues[k]) ? controlValues[k] : v;
    }
    ratioResult = engine.solveLinearConstraints({
      constraints: ratioConstraints,
      pinned: ratioPinned,
    });
  }

  // 7. Solve actuator triangles (hydraulic pistons, coilovers...)
  const actuators = {};
  for (const c of spec.constraints || []) {
    if (c.type !== "actuator") continue;
    const pA = solvedNodes[c.a];
    const pB = solvedNodes[c.b];
    if (pA && pB) {
      actuators[c.id || `${c.a}-${c.b}`] = engine.solveActuatorTriangle({
        anchorA: [pA[0], pA[1], 0],
        anchorB: [pB[0], pB[1], 0],
        restLength: c.restLength || 100,
      });
    }
  }

  return {
    id: spec.id,
    name: spec.name || spec.id,
    controls,
    nodes: solvedNodes,
    actuators,
    ratios: ratioResult,
    maxResidual: distResult.maxResidual,
    converged: distResult.converged && (ratioResult ? ratioResult.converged : true),
    unmetEdges: distResult.unmetEdges,
  };
}

/**
 * Pure-data example 1: Closed Parallelogram 4-Bar Linkage (LBL 0.2 IR)
 */
export const FOUR_BAR_SPEC = {
  language: IR_LANGUAGE,
  version: IR_VERSION,
  id: "four-bar-ir",
  name: "4-Bar Linkage (Pure Data IR)",
  controls: {
    crankAngle: {
      label: "Crank",
      min: -Math.PI,
      max: Math.PI,
      default: 0.9,
      unit: "rad",
      animate: { kind: "linear", rate: 1.8, bias: 0 },
    },
  },
  nodes: {
    o2: { pos: [-44, 60], fixed: true },
    o4: { pos: [44, 60], fixed: true },
    b: { pos: [-20, 96] },
    c: { pos: [68, 96] },
  },
  drivers: [
    { type: "orbit", node: "b", center: "o2", control: "crankAngle", radius: 44 },
  ],
  constraints: [
    { type: "distance", a: "b", b: "c", length: 88 },
    { type: "distance", a: "o4", b: "c", length: 44 },
  ],
  bars: [
    { id: "ground", a: "o2", b: "o4", color: 0x333c48, layer: 0 },
    { id: "crank", a: "o2", b: "b", color: 0xe86b2b, layer: 1 },
    { id: "rocker", a: "o4", b: "c", color: 0x1670d2, layer: 1 },
    { id: "coupler", a: "b", b: "c", color: 0x1670d2, layer: 2 },
  ],
};

/**
 * Pure-data example 2: 2-Loop Walking Leg (LBL 0.2 IR — zero bespoke JS!)
 */
export const WALKING_LEG_SPEC = {
  language: IR_LANGUAGE,
  version: IR_VERSION,
  id: "walking-leg-ir",
  name: "Walking Leg (Pure Data IR)",
  controls: {
    crankAngle: {
      label: "Crank",
      min: 0,
      max: Math.PI * 2,
      default: 0,
      unit: "rad",
      animate: { kind: "linear", rate: 2.1, bias: 0 },
    },
  },
  nodes: {
    ground: { pos: [0, 118], fixed: true },
    crankCenter: { pos: [56, 120], fixed: true },
    crankPin: { pos: [82, 120] },
    knee: { pos: [-8, 136] },
    ankle: { pos: [-24, 84] },
    foot: { pos: [-38, 37], derive: { type: "extrapolate", from: "knee", through: "ankle", scale: 0.9 } },
  },
  drivers: [
    { type: "orbit", node: "crankPin", center: "crankCenter", control: "crankAngle", radius: 26 },
  ],
  constraints: [
    { type: "distance", a: "ground", b: "knee", length: 68 },
    { type: "distance", a: "crankPin", b: "knee", length: 66 },
    { type: "distance", a: "crankPin", b: "ankle", length: 92 },
    { type: "distance", a: "knee", b: "ankle", length: 58 },
  ],
  bars: [
    { id: "crank", a: "crankCenter", b: "crankPin", color: 0xe86b2b, layer: 0 },
    { id: "couplerA", a: "crankPin", b: "knee", color: 0x1670d2, layer: 1 },
    { id: "rocker", a: "ground", b: "knee", color: 0x1670d2, layer: 2 },
    { id: "couplerB", a: "crankPin", b: "ankle", color: 0xe86b2b, layer: 3 },
    { id: "shin", a: "knee", b: "foot", color: 0x1670d2, layer: 4 },
  ],
};

/**
 * Pure-data example 3: Coupled Planetary + Open Differential Ratio Spec (LBL 0.2 IR)
 */
export const DRIVETRAIN_RATIO_SPEC = {
  language: IR_LANGUAGE,
  version: IR_VERSION,
  id: "drivetrain-ratio-ir",
  name: "Planetary + Diff Drivetrain (IR)",
  controls: {
    wSun: { label: "Sun Input", min: -10, max: 10, default: 4, unit: "rad/s" },
    wLeft: { label: "Left Wheel", min: -10, max: 10, default: 0.5, unit: "rad/s" },
  },
  nodes: {
    hub: { pos: [0, 0], fixed: true },
  },
  pinnedRatios: { wSun: 4, wRing: 0, wLeft: 0.5 },
  constraints: [
    { type: "ratio", id: "willis-4to1", terms: { wSun: 12, wRing: 36, wCarrier: -48 }, rhs: 0 },
    { type: "ratio", id: "open-diff", terms: { wLeft: 1, wRight: 1, wCarrier: -2 }, rhs: 0 },
  ],
};

/**
 * Pure-data example 4: 3-Arm Parallel 3D Delta Robot (LBL 0.2 IR)
 * Three shoulder motors spaced 120° apart swing upper arms radially in 3D,
 * pulling a single end-effector (`ee`) via three spherical-joint lower rods!
 */
export const DELTA_ROBOT_SPEC = (() => {
  const R = 64;
  const Y = 148;
  const a0 = 0;
  const a1 = (2 * Math.PI) / 3;
  const a2 = (4 * Math.PI) / 3;
  const pt = (a) => [Number((Math.cos(a) * R).toFixed(2)), Y, Number((Math.sin(a) * R).toFixed(2))];
  return {
    language: IR_LANGUAGE,
    version: IR_VERSION,
    id: "delta-3d-ir",
    name: "3D Delta Robot (Pure Data IR)",
    controls: {
      armA: {
        label: "Arm A",
        min: -0.75,
        max: 0.75,
        default: -0.15,
        unit: "rad",
        animate: { kind: "sin", rate: 1.5, amp: 0.55, phase: 0, bias: -0.1 },
      },
      armB: {
        label: "Arm B",
        min: -0.75,
        max: 0.75,
        default: -0.15,
        unit: "rad",
        animate: { kind: "sin", rate: 1.5, amp: 0.55, phase: 2.094, bias: -0.1 },
      },
      armC: {
        label: "Arm C",
        min: -0.75,
        max: 0.75,
        default: -0.15,
        unit: "rad",
        animate: { kind: "sin", rate: 1.5, amp: 0.55, phase: 4.188, bias: -0.1 },
      },
    },
    nodes: {
      sA: { pos: pt(a0), fixed: true },
      sB: { pos: pt(a1), fixed: true },
      sC: { pos: pt(a2), fixed: true },
      eA: { pos: [R + 42, Y, 0] },
      eB: { pos: [Math.cos(a1) * (R + 42), Y, Math.sin(a1) * (R + 42)] },
      eC: { pos: [Math.cos(a2) * (R + 42), Y, Math.sin(a2) * (R + 42)] },
      ee: { pos: [0, 62, 0] },
    },
    drivers: [
      { type: "orbit", node: "eA", center: "sA", control: "armA", radius: 44, azimuth: a0 },
      { type: "orbit", node: "eB", center: "sB", control: "armB", radius: 44, azimuth: a1 },
      { type: "orbit", node: "eC", center: "sC", control: "armC", radius: 44, azimuth: a2 },
    ],
    constraints: [
      { type: "distance", a: "eA", b: "ee", length: 132 },
      { type: "distance", a: "eB", b: "ee", length: 132 },
      { type: "distance", a: "eC", b: "ee", length: 132 },
    ],
    bars: [
      { id: "ringAB", a: "sA", b: "sB", color: 0x262f3b },
      { id: "ringBC", a: "sB", b: "sC", color: 0x262f3b },
      { id: "ringCA", a: "sC", b: "sA", color: 0x262f3b },
      { id: "upperA", a: "sA", b: "eA", color: 0xe86b2b },
      { id: "upperB", a: "sB", b: "eB", color: 0xe86b2b },
      { id: "upperC", a: "sC", b: "eC", color: 0xe86b2b },
      { id: "rodA", a: "eA", b: "ee", color: 0x1670d2 },
      { id: "rodB", a: "eB", b: "ee", color: 0x1670d2 },
      { id: "rodC", a: "eC", b: "ee", color: 0x1670d2 },
    ],
  };
})();
