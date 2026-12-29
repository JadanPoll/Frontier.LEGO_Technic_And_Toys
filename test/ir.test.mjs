import assert from "node:assert/strict";
import test from "node:test";

import { createEngine } from "../engine.js";
import {
  LAYER_SPACING,
  validateMachineSpec,
  evaluateMachine,
  FOUR_BAR_SPEC,
  WALKING_LEG_SPEC,
  DRIVETRAIN_RATIO_SPEC,
  DELTA_ROBOT_SPEC,
} from "../ir.js";
import { createLODPipeline } from "../lod.js";
import { createConnectorSystem } from "../connectors.js";

// Minimal math shim for createEngine
const THREE = {
  Vector3: class Vector3 {
    constructor(x = 0, y = 0, z = 0) { this.x = x; this.y = y; this.z = z; }
    clone() { return new Vector3(this.x, this.y, this.z); }
    set(x, y, z) { this.x = x; this.y = y; this.z = z; return this; }
    normalize() {
      const l = Math.hypot(this.x, this.y, this.z) || 1;
      this.x /= l; this.y /= l; this.z /= l;
      return this;
    }
  },
  Quaternion: class Quaternion {
    constructor(x = 0, y = 0, z = 0, w = 1) { this.x = x; this.y = y; this.z = z; this.w = w; }
    clone() { return new Quaternion(this.x, this.y, this.z, this.w); }
  },
};

const engine = createEngine({ THREE, partMap: new Map(), pitch: 22 });

test("homoiconic guarantee: all machine specs are 100% JSON-serializable pure data", () => {
  for (const spec of [FOUR_BAR_SPEC, WALKING_LEG_SPEC, DRIVETRAIN_RATIO_SPEC]) {
    const roundTripped = JSON.parse(JSON.stringify(spec));
    validateMachineSpec(roundTripped);
    assert.equal(roundTripped.id, spec.id);
  }
});

test("unified evaluateMachine solves 4-bar linkage from pure data", () => {
  const res = evaluateMachine(FOUR_BAR_SPEC, {
    engine,
    controlValues: { crankAngle: 0.9 },
  });
  assert.equal(res.converged, true);
  assert.ok(res.maxResidual < 0.15, `residual too high: ${res.maxResidual}`);
  const couplerLen = Math.hypot(res.nodes.c[0] - res.nodes.b[0], res.nodes.c[1] - res.nodes.b[1]);
  assert.ok(Math.abs(couplerLen - 88) < 0.2, "coupler length must be preserved");
});

test("unified evaluateMachine solves 2-loop Walking Leg across full 360° from pure data", () => {
  let prev = null;
  let minY = Infinity, maxY = -Infinity;
  for (let i = 0; i < 36; i++) {
    const angle = (i * Math.PI * 2) / 36;
    const res = evaluateMachine(WALKING_LEG_SPEC, {
      engine,
      controlValues: { crankAngle: angle },
      prevNodes: prev,
    });
    assert.equal(res.converged, true, `angle ${angle.toFixed(2)} failed to converge`);
    prev = res.nodes;
    minY = Math.min(minY, res.nodes.foot[1]);
    maxY = Math.max(maxY, res.nodes.foot[1]);
  }
  assert.ok(maxY - minY > 15, "derived foot node must trace real vertical lift");
});

test("unified evaluateMachine solves coupled Willis planetary + open differential ratio graph", () => {
  const res = evaluateMachine(DRIVETRAIN_RATIO_SPEC, {
    engine,
    controlValues: { wSun: 4, wLeft: 0.5 },
  });
  assert.equal(res.converged, true);
  assert.ok(Math.abs(res.ratios.values.wCarrier - 1) < 1e-3, "4:1 planetary carrier must equal 1");
  assert.ok(Math.abs(res.ratios.values.wRight - 1.5) < 1e-3, "open diff must satisfy wL + wR = 2*wC");
});

test("validateMachineSpec rejects unknown constraint types and missing nodes loudly", () => {
  assert.throws(() => validateMachineSpec({
    language: "frontier.lego.machine",
    version: "0.2",
    id: "bad-constraint",
    nodes: { a: { pos: [0, 0] } },
    constraints: [{ type: "magic-teleport", a: "a", b: "a" }],
  }), /Unsupported constraint type/);

  assert.throws(() => validateMachineSpec({
    language: "frontier.lego.machine",
    version: "0.2",
    id: "missing-node",
    nodes: { a: { pos: [0, 0] } },
    constraints: [{ type: "distance", a: "a", b: "ghost", length: 10 }],
  }), /unknown node/);
});

test("3D Delta Robot pure-data IR: converges in full 3D and moves end-effector in X/Y/Z", () => {
  const roundTripped = JSON.parse(JSON.stringify(DELTA_ROBOT_SPEC));
  validateMachineSpec(roundTripped);

  const neutral = evaluateMachine(roundTripped, {
    engine,
    controlValues: { armA: -0.1, armB: -0.1, armC: -0.1 },
  });
  assert.equal(neutral.converged, true, `neutral 3D Delta failed (res=${neutral.maxResidual})`);
  assert.ok(neutral.maxResidual < 0.15);

  // Pull Arm A down and Arms B/C up -> end-effector MUST shift laterally in X and preserve all 3 rod lengths!
  const tilted = evaluateMachine(roundTripped, {
    engine,
    controlValues: { armA: -0.55, armB: 0.35, armC: 0.35 },
    prevNodes: neutral.nodes,
  });
  assert.equal(tilted.converged, true, `tilted 3D Delta failed (res=${tilted.maxResidual})`);
  assert.ok(
    Math.hypot(
      tilted.nodes.ee[0] - neutral.nodes.ee[0],
      tilted.nodes.ee[1] - neutral.nodes.ee[1],
      tilted.nodes.ee[2] - neutral.nodes.ee[2],
    ) > 10,
    "asymmetric arm controls must move 3D end-effector significantly",
  );
  // Confirm exact 3D rod lengths
  for (const elbowId of ["eA", "eB", "eC"]) {
    const e = tilted.nodes[elbowId];
    const ee = tilted.nodes.ee;
    const len = Math.hypot(ee[0] - e[0], ee[1] - e[1], ee[2] - e[2]);
    assert.ok(Math.abs(len - 132) < 0.2, `3D rod ${elbowId}->ee length drift: ${len}`);
  }
});

test("Z-layer stacking: stacked 4-Bar & Walking Leg clear 360° with 0 clips; flat layer:0 fails loudly", () => {
  const lod = createLODPipeline({
    THREE,
    connectors: createConnectorSystem({ THREE, pitch: 22, partMap: new Map(), instances: [], connections: [] }),
    partMap: new Map(),
    pitch: 22,
  });

  function checkSpecSweep(spec) {
    let prev = null;
    const ignorePairs = [];
    for (let i = 0; i < spec.bars.length; i++) {
      for (let j = i + 1; j < spec.bars.length; j++) {
        const a = spec.bars[i], b = spec.bars[j];
        if (a.a === b.a || a.a === b.b || a.b === b.a || a.b === b.b) {
          ignorePairs.push([a.id, b.id]);
        }
      }
    }
    return lod.sweptClearanceCheck({
      samples: 24,
      inflation: 4,
      realRadius: 5.5,
      ignorePairs,
      poseFn: (t) => {
        const res = evaluateMachine(spec, {
          engine,
          controlValues: { crankAngle: t * Math.PI * 2 },
          prevNodes: prev,
        });
        prev = res.nodes;
        return spec.bars.map((b) => {
          const z = (b.layer ?? 0) * LAYER_SPACING;
          const pA = res.nodes[b.a], pB = res.nodes[b.b];
          return { id: b.id, endA: [pA[0], pA[1], z], endB: [pB[0], pB[1], z], radius: 5.5 };
        });
      },
    });
  }

  // Stacked specs MUST pass with ZERO violations across full 360°
  const fourBarStacked = checkSpecSweep(FOUR_BAR_SPEC);
  assert.equal(fourBarStacked.passed, true, `stacked 4-Bar clipped: ${JSON.stringify(fourBarStacked.violations[0])}`);
  const walkerStacked = checkSpecSweep(WALKING_LEG_SPEC);
  assert.equal(walkerStacked.passed, true, `stacked Walker clipped: ${JSON.stringify(walkerStacked.violations[0])}`);

  // Flattened layer:0 specs MUST fail loudly (proving the bug is genuinely fixed, not hidden!)
  const flatWalker = { ...WALKING_LEG_SPEC, bars: WALKING_LEG_SPEC.bars.map((b) => ({ ...b, layer: 0 })) };
  const walkerFlat = checkSpecSweep(flatWalker);
  assert.equal(walkerFlat.passed, false, "flattened Walker at layer:0 MUST be caught clipping");
  assert.ok(walkerFlat.violationCount > 0);
});
