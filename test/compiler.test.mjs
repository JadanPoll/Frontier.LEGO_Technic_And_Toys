import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import { fileURLToPath } from "node:url";

import { createConnectorSystem } from "../connectors.js";
import { createBuildLanguage } from "../build-language.js";
import { createMechanismCompiler } from "../compiler.js";
import { createLODPipeline } from "../lod.js";
import { createEngine } from "../engine.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(__dirname, "..");

// Minimal Three.js math shim for headless Node verification
const THREE = (() => {
  class Vector3 {
    constructor(x = 0, y = 0, z = 0) {
      this.x = x;
      this.y = y;
      this.z = z;
    }
    set(x, y, z) { this.x = x; this.y = y; this.z = z; return this; }
    clone() { return new Vector3(this.x, this.y, this.z); }
    copy(v) { this.x = v.x; this.y = v.y; this.z = v.z; return this; }
    add(v) { this.x += v.x; this.y += v.y; this.z += v.z; return this; }
    sub(v) { this.x -= v.x; this.y -= v.y; this.z -= v.z; return this; }
    multiplyScalar(s) { this.x *= s; this.y *= s; this.z *= s; return this; }
    divideScalar(s) { this.x /= s; this.y /= s; this.z /= s; return this; }
    addScaledVector(v, s) { this.x += v.x * s; this.y += v.y * s; this.z += v.z * s; return this; }
    dot(v) { return this.x * v.x + this.y * v.y + this.z * v.z; }
    length() { return Math.hypot(this.x, this.y, this.z); }
    distanceTo(v) { return Math.hypot(this.x - v.x, this.y - v.y, this.z - v.z); }
    normalize() {
      const l = this.length() || 1;
      this.x /= l; this.y /= l; this.z /= l;
      return this;
    }
    applyQuaternion(q) {
      const x = this.x, y = this.y, z = this.z;
      const qx = q.x, qy = q.y, qz = q.z, qw = q.w;
      const ix = qw * x + qy * z - qz * y;
      const iy = qw * y + qz * x - qx * z;
      const iz = qw * z + qx * y - qy * x;
      const iw = -qx * x - qy * y - qz * z;
      this.x = ix * qw + iw * -qx + iy * -qz - iz * -qy;
      this.y = iy * qw + iw * -qy + iz * -qx - ix * -qz;
      this.z = iz * qw + iw * -qz + ix * -qy - iy * -qx;
      return this;
    }
    applyEuler(e) {
      return this.applyQuaternion(new Quaternion().setFromEuler(e));
    }
  }

  class Euler {
    constructor(x = 0, y = 0, z = 0, order = "XYZ") {
      this.x = x; this.y = y; this.z = z; this.order = order;
    }
    setFromQuaternion(q) {
      const m11 = 1 - 2 * (q.y * q.y + q.z * q.z);
      const m12 = 2 * (q.x * q.y - q.z * q.w);
      const m13 = 2 * (q.x * q.z + q.y * q.w);
      const m22 = 1 - 2 * (q.x * q.x + q.z * q.z);
      const m23 = 2 * (q.y * q.z - q.x * q.w);
      const m32 = 2 * (q.y * q.z + q.x * q.w);
      const m33 = 1 - 2 * (q.x * q.x + q.y * q.y);
      this.y = Math.asin(Math.max(-1, Math.min(1, m13)));
      if (Math.abs(m13) < 0.9999999) {
        this.x = Math.atan2(-m23, m33);
        this.z = Math.atan2(-m12, m11);
      } else {
        this.x = Math.atan2(m32, m22);
        this.z = 0;
      }
      return this;
    }
  }

  class Quaternion {
    constructor(x = 0, y = 0, z = 0, w = 1) {
      this.x = x; this.y = y; this.z = z; this.w = w;
    }
    clone() { return new Quaternion(this.x, this.y, this.z, this.w); }
    copy(q) { this.x = q.x; this.y = q.y; this.z = q.z; this.w = q.w; return this; }
    invert() { this.x = -this.x; this.y = -this.y; this.z = -this.z; return this; }
    setFromEuler(e) {
      const c1 = Math.cos(e.x / 2), c2 = Math.cos(e.y / 2), c3 = Math.cos(e.z / 2);
      const s1 = Math.sin(e.x / 2), s2 = Math.sin(e.y / 2), s3 = Math.sin(e.z / 2);
      this.x = s1 * c2 * c3 + c1 * s2 * s3;
      this.y = c1 * s2 * c3 - s1 * c2 * s3;
      this.z = c1 * c2 * s3 + s1 * s2 * c3;
      this.w = c1 * c2 * c3 - s1 * s2 * s3;
      return this;
    }
    multiply(b) {
      const ax = this.x, ay = this.y, az = this.z, aw = this.w;
      const bx = b.x, by = b.y, bz = b.z, bw = b.w;
      this.x = ax * bw + aw * bx + ay * bz - az * by;
      this.y = ay * bw + aw * by + az * bx - ax * bz;
      this.z = az * bw + aw * bz + ax * by - ay * bx;
      this.w = aw * bw - ax * bx - ay * by - az * bz;
      return this;
    }
  }

  return { Vector3, Euler, Quaternion };
})();

const PITCH = 22;
const catalog = [
  { id: "beam5", name: "Technic beam 5L", kind: "beam", holes: 5 },
  { id: "pin", name: "Friction pin", kind: "pin" },
  { id: "32523.dat", name: "Technic beam 3L", kind: "beam", holes: 3 },
  { id: "32316.dat", name: "Technic beam 5L", kind: "beam", holes: 5 },
  { id: "32524.dat", name: "Technic beam 7L", kind: "beam", holes: 7 },
  { id: "2780.dat", name: "Friction pin", kind: "pin" },
  { id: "3705.dat", name: "Cross axle 4L", kind: "axle", length: 44 },
  { id: "32270.dat", name: "Bevel gear 12T", kind: "gear", teeth: 12 },
];
const partMap = new Map(catalog.map((p) => [p.id, p]));
const connectors = createConnectorSystem({ THREE, pitch: PITCH, partMap, instances: [], connections: [] });
const buildLanguage = createBuildLanguage({ partMap, connectors, pitch: PITCH });
const compiler = createMechanismCompiler({ THREE, connectors, partMap, pitch: PITCH });

test("backward compatibility: pinned-beam.lbl.json validates", () => {
  const raw = fs.readFileSync(path.join(repoRoot, "build-language/examples/pinned-beam.lbl.json"), "utf8");
  const doc = JSON.parse(raw);
  const validated = buildLanguage.validate(doc);
  assert.equal(validated.parts.length, 2);
});

test("declarative ports and multi-joint compatibility", () => {
  const gearPorts = connectors.getPartPorts(partMap.get("32270.dat"));
  assert.deepEqual(gearPorts.map((p) => p.name), ["hub", "teeth"]);

  const axleShaft = connectors.getPortDefinition(partMap.get("3705.dat"), "shaft");
  const gearHub = connectors.getPortDefinition(partMap.get("32270.dat"), "hub");
  const beamHole = connectors.getPortDefinition(partMap.get("32316.dat"), "hole:1");

  assert.equal(connectors.arePortsCompatible(axleShaft, gearHub, "axle-in-hub", "fixed"), true);
  assert.equal(connectors.arePortsCompatible(axleShaft, beamHole, "axle-through-hole", "revolute"), true);
  assert.equal(connectors.arePortsCompatible(axleShaft, gearHub, "pin-through-hole", "fixed"), false);
});

test("compiler DP memoization, rigid condensation, and cross-module linking", () => {
  compiler.clearCache();

  const fourBarUnit = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "four-bar-unit", name: "4-Bar Submechanism", coordinateUnit: "stud" },
    parts: [
      { id: "ground", part: "32524.dat", assemblyId: "four-bar-unit", step: 0, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
      { id: "crank", part: "32523.dat", assemblyId: "four-bar-unit", step: 1, pose: { position: [-2, 0, 1], rotation: [0, Math.PI / 2, 0] } },
      { id: "rocker", part: "32316.dat", assemblyId: "four-bar-unit", step: 1, pose: { position: [2, 0, 2], rotation: [0, Math.PI / 2, 0] } },
      { id: "coupler", part: "32316.dat", assemblyId: "four-bar-unit", step: 2, pose: { position: [0, 0, 3], rotation: [0, 0, 0] } },
      { id: "pin-o2", part: "2780.dat", assemblyId: "four-bar-unit", step: 1, pose: { position: [-2, 0, 0], rotation: [0, 0, 0] } },
      { id: "pin-o4", part: "2780.dat", assemblyId: "four-bar-unit", step: 1, pose: { position: [2, 0, 0], rotation: [0, 0, 0] } },
      { id: "pin-b", part: "2780.dat", assemblyId: "four-bar-unit", step: 2, pose: { position: [-2, 0, 2], rotation: [0, 0, 0] } },
      { id: "pin-c", part: "2780.dat", assemblyId: "four-bar-unit", step: 2, pose: { position: [2, 0, 4], rotation: [0, 0, 0] } },
    ],
    connections: [
      { id: "c1", type: "pin-through-hole", from: { partId: "pin-o2", port: "shaft", offset: 0 }, to: { partId: "ground", port: "hole:2" }, mobility: "fixed" },
      { id: "c2", type: "pin-through-hole", from: { partId: "pin-o4", port: "shaft", offset: 0 }, to: { partId: "ground", port: "hole:6" }, mobility: "fixed" },
      { id: "c3", type: "pin-through-hole", from: { partId: "pin-b", port: "shaft", offset: 0 }, to: { partId: "crank", port: "hole:1" }, mobility: "revolute" },
      { id: "c4", type: "pin-through-hole", from: { partId: "pin-c", port: "shaft", offset: 0 }, to: { partId: "rocker", port: "hole:1" }, mobility: "revolute" },
    ],
    exports: {
      ground_left: { partId: "ground", port: "hole:1" },
      coupler_mid: { partId: "coupler", port: "hole:3" },
    },
  };

  const objA = compiler.compileModule(fourBarUnit);
  const objB = compiler.compileModule(fourBarUnit);

  assert.equal(objA, objB, "identical submechanism should return memoized CompiledObject");
  assert.equal(compiler.getStats().cacheHits, 1);
  assert.equal(compiler.getStats().cacheMisses, 1);
  assert.equal(objA.metrics.rawParts, 8);
  assert.equal(objA.metrics.condensedBodies, 6, "2 fixed pins should condense into ground");
  assert.equal(objA.metrics.activeJoints, 2);

  const tieUnit = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "tie", name: "Tie", coordinateUnit: "stud" },
    parts: [{ id: "tie-pin", part: "2780.dat", assemblyId: "tie", step: 0, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } }],
    connections: [],
    exports: { shaft: { partId: "tie-pin", port: "shaft" } },
  };
  const tieObj = compiler.compileModule(tieUnit);

  const linked = compiler.linkModules({
    name: "Linked Twin 4-Bar",
    instances: [
      { id: "left", object: objA, pose: { position: [-4.5, 0, 0], rotation: [0, 0, 0] } },
      { id: "right", object: objB, pose: { position: [4.5, 0, 0], rotation: [0, 0, 0] } },
      { id: "tie", object: tieObj, pose: { position: [-4.5, 0, 3], rotation: [0, 0, 0] } },
    ],
    links: [
      {
        id: "link-1",
        type: "pin-through-hole",
        mobility: "revolute",
        from: { instanceId: "tie", port: "shaft" },
        to: { instanceId: "left", port: "coupler_mid" },
      },
    ],
    ground: { instanceId: "left", partId: "ground" },
  });

  assert.equal(linked.stats.rawParts, 17);
  assert.equal(linked.stats.condensedBodies, 13);
  assert.equal(linked.stats.boundaryLinks, 1);

  // Flattened document must pass LBL 0.1 validation!
  const validated = buildLanguage.validate(linked.flattenedDocument);
  assert.equal(validated.parts.length, 17);

  // Linker must reject unresolved exported symbol
  assert.throws(() => {
    compiler.linkModules({
      instances: [{ id: "left", object: objA, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } }],
      links: [{
        id: "bad-link",
        type: "pin-through-hole",
        mobility: "revolute",
        from: { instanceId: "left", port: "nonexistent" },
        to: { instanceId: "left", port: "coupler_mid" },
      }],
    });
  }, /Unresolved exported port/);
});

test("struct separation: transform/color/label invariant hashing and chirality protection", () => {
  const chiralMap = new Map([
    ...partMap.entries(),
    ["chiral-panel", { id: "chiral-panel", name: "Chiral Panel", kind: "beam", holes: 3, isChiral: true }],
  ]);
  const c2 = createMechanismCompiler({ THREE, connectors, partMap: chiralMap, pitch: PITCH });

  const base = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "a", name: "Base", coordinateUnit: "stud" },
    parts: [
      { id: "b1", part: "32316.dat", assemblyId: "a", step: 0, color: 0xff0000, label: "Left", pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
      { id: "p1", part: "2780.dat", assemblyId: "a", step: 1, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
    ],
    connections: [
      { id: "c1", type: "pin-through-hole", from: { partId: "p1", port: "shaft", offset: 0 }, to: { partId: "b1", port: "hole:3" }, mobility: "fixed" },
    ],
    exports: { mount: { partId: "b1", port: "hole:1" } },
  };

  // Translated by [10, 5, -3], rotated 90° around Y, recolored, relabeled
  const movedAndRecolored = {
    ...base,
    assembly: { id: "b", name: "Moved Copy", coordinateUnit: "stud" },
    parts: [
      { id: "b1", part: "32316.dat", assemblyId: "b", step: 4, color: 0x00ff00, label: "Right", pose: { position: [10, 5, -3], rotation: [0, Math.PI / 2, 0] } },
      { id: "p1", part: "2780.dat", assemblyId: "b", step: 5, pose: { position: [10, 5, -3], rotation: [0, Math.PI / 2, 0] } },
    ],
  };

  assert.equal(
    c2.canonicalSignature(base),
    c2.canonicalSignature(movedAndRecolored),
    "translated/rotated/recolored/relabeled modules must share the same canonical hash",
  );

  // Chiral part parity MUST change signature
  const leftChiral = {
    parts: [{ id: "cp", part: "chiral-panel", parity: 1, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } }],
    connections: [],
  };
  const rightChiral = {
    parts: [{ id: "cp", part: "chiral-panel", parity: -1, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } }],
    connections: [],
  };
  assert.notEqual(
    c2.canonicalSignature(leftChiral),
    c2.canonicalSignature(rightChiral),
    "chiral parts with opposite parity must NOT collide in the DP cache",
  );
});

test("make-style Build DAG: incremental rebuild, invalidation, and cycle detection", () => {
  const dag = compiler.createBuildGraph();
  const runs = { a: 0, b: 0, link: 0 };

  dag.rule("a.o", [], () => { runs.a++; return { val: 1 }; });
  dag.rule("b.o", [], () => { runs.b++; return { val: 2 }; });
  dag.rule("app", ["a.o", "b.o"], (deps) => { runs.link++; return deps["a.o"].val + deps["b.o"].val; });

  assert.equal(dag.build("app"), 3);
  assert.deepEqual(runs, { a: 1, b: 1, link: 1 });

  // Second build with no changes skips everything
  assert.equal(dag.build("app"), 3);
  assert.deepEqual(runs, { a: 1, b: 1, link: 1 });

  // Invalidate only a.o -> rebuilds a.o and downstream app, skips b.o!
  dag.invalidate("a.o");
  assert.equal(dag.build("app"), 3);
  assert.deepEqual(runs, { a: 2, b: 1, link: 2 });

  // Cycle detection
  const cyclic = compiler.createBuildGraph();
  cyclic.rule("x", ["y"], () => 1);
  cyclic.rule("y", ["x"], () => 2);
  assert.throws(() => cyclic.build("x"), /Cyclic dependency/);
});

test("multi-tier LOD pipeline: dead-hole elimination, full overhang envelope, and detail flags", () => {
  const lod = createLODPipeline({ THREE, connectors, partMap, pitch: PITCH });

  const sevenBarWithTwoPins = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "bar", name: "Overhanging Bar", coordinateUnit: "stud" },
    parts: [
      { id: "beam", part: "32524.dat", assemblyId: "bar", step: 0, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
      { id: "p1", part: "2780.dat", assemblyId: "bar", step: 1, pose: { position: [-1, 0, 0], rotation: [0, 0, 0] } },
      { id: "p2", part: "2780.dat", assemblyId: "bar", step: 1, pose: { position: [1, 0, 0], rotation: [0, 0, 0] } },
    ],
    connections: [
      { id: "c1", type: "pin-through-hole", from: { partId: "p1", port: "shaft", offset: 0 }, to: { partId: "beam", port: "hole:3" }, mobility: "fixed" },
      { id: "c2", type: "pin-through-hole", from: { partId: "p2", port: "shaft", offset: 0 }, to: { partId: "beam", port: "hole:5" }, mobility: "revolute" },
    ],
    exports: {},
  };

  const compiled = compiler.compileModule(sevenBarWithTwoPins);
  const report = lod.verifyCompiledModule(compiled);

  assert.equal(report.passed, true);
  assert.equal(report.stoppedAt, 3);
  assert.equal(report.summary.strippedPorts, 5, "7L beam with 2 used holes must strip 5 unused holes at LOD 0");
  assert.equal(report.summary.overhangCount, 1, "LOD 1 must keep unused overhanging end flagged for clearance");
  assert.equal(report.summary.needsFullMeshPass, true, "LOD 3 should flag overhanging beam for swept-volume check");
  const beamCapsule = report.stages[1].capsules.find((c) => c.partId === "beam");
  assert.ok(Math.abs(beamCapsule.endB[0] - beamCapsule.endA[0]) > 6 * PITCH, "physical capsule must span FULL 7L beam length");
});

test("Q4.1 canary: bindCompiledWorld drives N fused meshes from 1 condensed body with zero drift", () => {
  const engine = createEngine({ THREE, partMap, pitch: PITCH });
  const unit = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "rigid-bar", name: "Rigid Bar", coordinateUnit: "stud" },
    parts: [
      { id: "beam", part: "32524.dat", assemblyId: "rigid-bar", step: 0, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
      { id: "p-left", part: "2780.dat", assemblyId: "rigid-bar", step: 1, pose: { position: [-2, 0, 0], rotation: [0, 0, 0] } },
      { id: "p-right", part: "2780.dat", assemblyId: "rigid-bar", step: 1, pose: { position: [2, 0, 0], rotation: [0, 0, 0] } },
    ],
    connections: [
      { id: "c1", type: "pin-through-hole", from: { partId: "p-left", port: "shaft", offset: 0 }, to: { partId: "beam", port: "hole:2" }, mobility: "fixed" },
      { id: "c2", type: "pin-through-hole", from: { partId: "p-right", port: "shaft", offset: 0 }, to: { partId: "beam", port: "hole:6" }, mobility: "fixed" },
    ],
    exports: {},
  };

  const obj = compiler.compileModule(unit);
  const linked = compiler.linkModules({
    name: "Rigid Bar Test",
    instances: [{ id: "m1", object: obj, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } }],
    links: [],
  });

  // Create lightweight Three.js-compatible mesh objects
  const meshes = linked.flattenedDocument.parts.map((p) => ({
    userData: { id: p.id },
    position: new THREE.Vector3(p.pose.position[0] * PITCH, p.pose.position[1] * PITCH, p.pose.position[2] * PITCH),
    quaternion: new THREE.Quaternion().setFromEuler(new THREE.Euler(...p.pose.rotation, "XYZ")),
  }));

  const world = engine.bindCompiledWorld(linked.worldSpec, meshes);
  assert.equal(world.bodies.length, 1, "3 rigidly pinned parts should bind to 1 condensed body");

  // Translate and rotate the SINGLE condensed body by 90° around Y
  const body = world.bodies[0];
  body.pos.set(100, 0, 50);
  body.quat.setFromEuler(new THREE.Euler(0, Math.PI / 2, 0));

  const updated = engine.syncCompiledWorld(world);
  assert.equal(updated, 3, "syncCompiledWorld must update all 3 bound meshes");

  const pLeft = meshes.find((m) => m.userData.id === "m1/p-left").position;
  const pRight = meshes.find((m) => m.userData.id === "m1/p-right").position;
  // Rotating [-2*pitch, 0, 0] by +90° around Y maps it to [0, 0, +2*pitch] relative to body center
  assert.ok(Math.abs(pLeft.x - 100) < 1e-4 && Math.abs(pLeft.z - (50 + 2 * PITCH)) < 1e-4, "left pin must follow rigidly");
  assert.ok(Math.abs(pRight.x - 100) < 1e-4 && Math.abs(pRight.z - (50 - 2 * PITCH)) < 1e-4, "right pin must follow rigidly");
});

test("exact 1-DOF closed parallelogram 4-bar linkage: 8 parts -> 4 bodies, 4 revolute joints", () => {
  const layerY = 20 / PITCH;
  const half = 10 / PITCH;
  const closedFourBar = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "four-bar-closed", name: "Closed 4-Bar", coordinateUnit: "stud" },
    parts: [
      { id: "ground", part: "32524.dat", assemblyId: "four-bar-closed", step: 0, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
      { id: "coupler", part: "32316.dat", assemblyId: "four-bar-closed", step: 2, pose: { position: [0, 0, -2], rotation: [0, 0, 0] } },
      { id: "crank", part: "32523.dat", assemblyId: "four-bar-closed", step: 1, pose: { position: [-2, layerY, -1], rotation: [0, Math.PI / 2, 0] } },
      { id: "rocker", part: "32523.dat", assemblyId: "four-bar-closed", step: 1, pose: { position: [2, layerY, -1], rotation: [0, Math.PI / 2, 0] } },
      { id: "pin-o2", part: "2780.dat", assemblyId: "four-bar-closed", step: 1, pose: { position: [-2, half, 0], rotation: [0, 0, 0] } },
      { id: "pin-o4", part: "2780.dat", assemblyId: "four-bar-closed", step: 1, pose: { position: [2, half, 0], rotation: [0, 0, 0] } },
      { id: "pin-b", part: "2780.dat", assemblyId: "four-bar-closed", step: 2, pose: { position: [-2, half, -2], rotation: [0, 0, 0] } },
      { id: "pin-c", part: "2780.dat", assemblyId: "four-bar-closed", step: 2, pose: { position: [2, half, -2], rotation: [0, 0, 0] } },
    ],
    connections: [
      { id: "c1", type: "pin-through-hole", from: { partId: "pin-o2", port: "shaft", offset: -half }, to: { partId: "ground", port: "hole:2" }, mobility: "fixed" },
      { id: "c2", type: "pin-through-hole", from: { partId: "pin-o2", port: "shaft", offset: half }, to: { partId: "crank", port: "hole:1" }, mobility: "revolute" },
      { id: "c3", type: "pin-through-hole", from: { partId: "pin-o4", port: "shaft", offset: -half }, to: { partId: "ground", port: "hole:6" }, mobility: "fixed" },
      { id: "c4", type: "pin-through-hole", from: { partId: "pin-o4", port: "shaft", offset: half }, to: { partId: "rocker", port: "hole:1" }, mobility: "revolute" },
      { id: "c5", type: "pin-through-hole", from: { partId: "pin-b", port: "shaft", offset: half }, to: { partId: "crank", port: "hole:3" }, mobility: "fixed" },
      { id: "c6", type: "pin-through-hole", from: { partId: "pin-b", port: "shaft", offset: -half }, to: { partId: "coupler", port: "hole:1" }, mobility: "revolute" },
      { id: "c7", type: "pin-through-hole", from: { partId: "pin-c", port: "shaft", offset: half }, to: { partId: "rocker", port: "hole:3" }, mobility: "fixed" },
      { id: "c8", type: "pin-through-hole", from: { partId: "pin-c", port: "shaft", offset: -half }, to: { partId: "coupler", port: "hole:5" }, mobility: "revolute" },
    ],
    exports: {
      ground_left: { partId: "ground", port: "hole:1" },
      coupler_mid: { partId: "coupler", port: "hole:3" },
    },
  };

  const lod = createLODPipeline({ THREE, connectors, partMap, pitch: PITCH });
  const compiled = compiler.compileModule(closedFourBar);
  const report = lod.verifyCompiledModule(compiled);

  assert.equal(compiled.metrics.rawParts, 8);
  assert.equal(compiled.metrics.condensedBodies, 4);
  assert.equal(compiled.metrics.activeJoints, 4);
  assert.equal(compiled.metrics.isClosedLoop, true);
  assert.equal(report.summary.estimatedDOF, 1, "closed parallelogram 4-bar must have exactly 1 DOF");
});

test("bio-inspired landscapeSweep selectively flags singularities & violations without refining safe basins", () => {
  const lod = createLODPipeline({ THREE, connectors, partMap, pitch: PITCH });

  // Parallelogram 4-bar: touches dead-center singularities at 0 and pi, feasible everywhere else
  const para = lod.landscapeSweep({ linkLengths: { a: 2, b: 4, c: 2, d: 4 }, samples: 25 });
  assert.equal(para.infeasibleCount, 0);
  assert.equal(para.needsRefinement, true, "near-singularity dead centers should trigger selective refinement");
  assert.ok(para.refineFraction < 0.5, "only a small subset of windows should need expensive refinement");

  // Impossible linkage: crank=6, coupler=1, rocker=1, ground=4 -> infeasible violations!
  const broken = lod.landscapeSweep({ linkLengths: { a: 6, b: 1, c: 1, d: 4 }, samples: 12 });
  assert.ok(broken.infeasibleCount > 0, "impossible linkage must report loop-closure violations");
  assert.ok(broken.maxGradient > 0, "stability gradient should be positive across violation boundaries");
});

test("CEGAR lazyUnpackCheck: fattened broadphase guarantees zero false negatives & unpacks only dirty pairs", () => {
  const lod = createLODPipeline({ THREE, connectors, partMap, pitch: PITCH });

  // 4 beams:
  //   b-base at z=0, pinned to p-join (should be skipped as connected pair)
  //   b-close at z=1.0 stud (= 22 units): dist=22, between tight(18) and fat(30) -> speculative dirty flag, cleared on unpack!
  //   b-hit at z=0.3 stud (= 6.6 units): dist=6.6 < tight(18) -> speculative dirty flag, confirmed collision!
  //   b-far at z=10 studs (= 220 units): dist=220 >= fat(30) -> GUARANTEED SAFE, never unpacked!
  const scene = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "cegar-scene", name: "CEGAR Test", coordinateUnit: "stud" },
    parts: [
      { id: "b-base", part: "32316.dat", assemblyId: "cegar-scene", step: 0, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
      { id: "p-join", part: "2780.dat", assemblyId: "cegar-scene", step: 1, pose: { position: [0, 0, 0], rotation: [0, 0, 0] } },
      { id: "b-close", part: "32316.dat", assemblyId: "cegar-scene", step: 2, pose: { position: [0, 0, 1.0], rotation: [0, 0, 0] } },
      { id: "b-hit", part: "32316.dat", assemblyId: "cegar-scene", step: 3, pose: { position: [0, 0, 0.3], rotation: [0, 0, 0] } },
      { id: "b-far", part: "32316.dat", assemblyId: "cegar-scene", step: 4, pose: { position: [0, 0, 10], rotation: [0, 0, 0] } },
    ],
    connections: [
      { id: "c1", type: "pin-through-hole", from: { partId: "p-join", port: "shaft", offset: 0 }, to: { partId: "b-base", port: "hole:3" }, mobility: "fixed" },
    ],
    exports: {},
  };

  const compiled = compiler.compileModule(scene);
  const res = lod.lazyUnpackCheck(compiled, { inflation: 6, realRadius: 9, tolerance: 0 });

  assert.equal(res.skippedByJoint, 1, "connected pin+beam pair must not raise a false collision flag");
  assert.ok(res.guaranteedSafe >= 4, "b-far pairs must be guaranteed safe and never unpacked");
  assert.equal(res.passed, false, "b-base vs b-hit must be caught as confirmed collision");
  assert.ok(
    res.confirmedCollisions.some((c) => c.partA === "b-base" && c.partB === "b-hit"),
    "confirmedCollisions must include b-base <-> b-hit",
  );
  assert.ok(
    res.resolvedFalseAlarms.some((c) => c.partA === "b-base" && c.partB === "b-close"),
    "b-base <-> b-close must trigger speculative dirty flag and clear on lazy unpack",
  );
});

test("8x8 chassis archetypes: ball-socket/shock-mount compatibility and 8x DP corner reuse", () => {
  const chassisMap = new Map([
    ...partMap.entries(),
    ["frame5x7.proc", { id: "frame5x7.proc", name: "Frame 5x7", kind: "frame", width: 5, length: 7 }],
    ["balljoint.proc", { id: "balljoint.proc", name: "Ball Joint", kind: "balljoint" }],
    ["shock6l.proc", { id: "shock6l.proc", name: "Shock 6L", kind: "shock", length: 96 }],
    ["wheel_offroad.proc", { id: "wheel_offroad.proc", name: "Offroad Wheel", kind: "wheel", radius: 44, width: 38 }],
  ]);
  const conn = createConnectorSystem({ THREE, pitch: PITCH, partMap: chassisMap, instances: [], connections: [] });
  const comp = createMechanismCompiler({ THREE, connectors: conn, partMap: chassisMap, pitch: PITCH });

  const ball = conn.getPortDefinition(chassisMap.get("balljoint.proc"), "ball");
  const socket = conn.getPortDefinition(chassisMap.get("balljoint.proc"), "socket");
  const shockEnd = conn.getPortDefinition(chassisMap.get("shock6l.proc"), "top");
  const frameHole = conn.getPortDefinition(chassisMap.get("frame5x7.proc"), "hole:1");

  assert.equal(conn.arePortsCompatible(ball, socket, "ball-socket", "spherical"), true);
  assert.equal(conn.arePortsCompatible(shockEnd, frameHole, "shock-mount", "compliant-prismatic"), true);
  assert.equal(conn.arePortsCompatible(shockEnd, socket, "shock-mount", "compliant-prismatic"), false);

  const cornerUnit = {
    language: "frontier.lego.build",
    version: "0.1",
    assembly: { id: "corner", name: "Wishbone Corner", coordinateUnit: "stud" },
    parts: [
      { id: "upper", part: "32316.dat", assemblyId: "corner", step: 0, pose: { position: [2.5, 3, 0], rotation: [0, 0, 0] } },
      { id: "lower", part: "32316.dat", assemblyId: "corner", step: 0, pose: { position: [2.5, 1.4, 0], rotation: [0, 0, 0] } },
      { id: "knuckle", part: "balljoint.proc", assemblyId: "corner", step: 1, pose: { position: [4.9, 2.2, 0], rotation: [0, 0, 0] } },
      { id: "shock", part: "shock6l.proc", assemblyId: "corner", step: 1, pose: { position: [3.2, 3.4, 0], rotation: [0, 0, 0.48] } },
      { id: "wheel", part: "wheel_offroad.proc", assemblyId: "corner", step: 2, pose: { position: [6.2, 2, 0], rotation: [0, 0, 0] } },
    ],
    connections: [],
    exports: { mount: { partId: "lower", port: "hole:1" } },
  };

  comp.clearCache();
  for (let i = 0; i < 8; i++) comp.compileModule(cornerUnit);
  assert.equal(comp.getStats().cacheMisses, 1, "corner should compile only ONCE");
  assert.equal(comp.getStats().cacheHits, 7, "all 7 remaining corners should hit the DP cache");
});

test("Q3.3 sweptClearanceCheck: catches naive shock-through-wishbone clipping & proves Z-offset fix headlessly", () => {
  const engine = createEngine({ THREE, partMap, pitch: PITCH });
  const lod = createLODPipeline({ THREE, connectors, partMap, pitch: PITCH });

  const makePoseFn = (shockOffsetZ) => (t) => {
    const bump = -14 + t * 28; // full stroke [-14, +14]
    const k = engine.solveWishboneCorner({ side: 1, z: 0, bump, shockOffsetZ });
    return [
      { id: "upper-arm", endA: k.upperIn, endB: k.upperOut, radius: 9 },
      { id: "lower-arm", endA: k.lowerIn, endB: k.lowerOut, radius: 9 },
      { id: "shock", endA: k.shockBot, endB: k.shockTop, radius: 9 },
    ];
  };

  // Naive placement (shockOffsetZ = 0) MUST fail swept clearance!
  const naive = lod.sweptClearanceCheck({
    poseFn: makePoseFn(0),
    samples: 15,
    ignorePairs: [["shock", "lower-arm"]],
  });
  assert.equal(naive.passed, false, "shockOffsetZ=0 must be caught clipping the upper wishbone");
  assert.ok(naive.violationCount > 0);
  assert.deepEqual(naive.worstPair, ["upper-arm", "shock"]);

  // Fixed Z-offset placement (shockOffsetZ = 24) MUST pass across the ENTIRE stroke!
  const fixed = lod.sweptClearanceCheck({
    poseFn: makePoseFn(24),
    samples: 15,
    ignorePairs: [["shock", "lower-arm"]],
  });
  assert.equal(fixed.passed, true, "shockOffsetZ=24 must clear the upper wishbone throughout the entire sweep");
  assert.equal(fixed.violationCount, 0);
  assert.ok(fixed.minClearance > 0, "minimum clearance margin must stay strictly positive");
});

test("anti-whackamole generalization: one solveLinearConstraints handles gears, Willis planetary, open diff & conflicts", () => {
  const engine = createEngine({ THREE, partMap, pitch: PITCH });

  // 1. 3:1 gear train: 12*w1 + 36*w2 = 0
  const gears = engine.solveLinearConstraints({
    constraints: [{ id: "mesh-12-36", terms: { w1: 12, w2: 36 }, rhs: 0 }],
    pinned: { w1: 3 },
  });
  assert.equal(gears.converged, true);
  assert.ok(Math.abs(gears.values.w2 - (-1)) < 1e-4, "12T driving 36T at 3 must spin output at -1");

  // 2. Willis planetary (sun=12T, ring=36T held fixed -> carrier = sun / 4!)
  const planetary = engine.solveLinearConstraints({
    constraints: [{ id: "willis", terms: { wS: 12, wR: 36, wC: -48 }, rhs: 0 }],
    pinned: { wS: 4, wR: 0 },
  });
  assert.equal(planetary.converged, true);
  assert.ok(Math.abs(planetary.values.wC - 1) < 1e-4, "4:1 planetary must emerge from same equation");

  // 3. Open differential (carrier=5, left wheel stalled at 0 -> right wheel MUST double to 10!)
  const diff = engine.solveLinearConstraints({
    constraints: [{ id: "diff", terms: { wL: 1, wR: 1, wC: -2 }, rhs: 0 }],
    pinned: { wC: 5, wL: 0 },
  });
  assert.equal(diff.converged, true);
  assert.ok(Math.abs(diff.values.wR - 10) < 1e-4, "stalling left wheel must double right wheel speed");

  // 4. Over-constrained conflict MUST fail loudly and report unmetConstraints!
  const conflict = engine.solveLinearConstraints({
    constraints: [
      { id: "lock-a", terms: { w1: 1, w2: -1 }, rhs: 0 },
      { id: "lock-b", terms: { w1: 1, w2: -2 }, rhs: 0 },
    ],
    pinned: { w1: 4 },
  });
  assert.equal(conflict.converged, false, "contradictory constraints must NOT silently succeed");
  assert.ok(conflict.unmetConstraints.length > 0);
});

test("drivetrain ports (diff, ujoint, tierod) and Ackermann steering geometry", () => {
  const engine = createEngine({ THREE, partMap, pitch: PITCH });
  const dtMap = new Map([
    ...partMap.entries(),
    ["diff.proc", { id: "diff.proc", name: "Diff 28T", kind: "diff", teeth: 28 }],
    ["ujoint.proc", { id: "ujoint.proc", name: "U-Joint", kind: "ujoint" }],
    ["tierod.proc", { id: "tierod.proc", name: "Tie-Rod", kind: "tierod", length: 88 }],
    ["balljoint.proc", { id: "balljoint.proc", name: "Ball Joint", kind: "balljoint" }],
  ]);
  const conn = createConnectorSystem({ THREE, pitch: PITCH, partMap: dtMap, instances: [], connections: [] });

  assert.equal(
    conn.arePortsCompatible(
      conn.getPortDefinition(dtMap.get("diff.proc"), "out:left"),
      conn.getPortDefinition(dtMap.get("3705.dat"), "shaft"),
      "diff-output",
      "revolute",
    ),
    true,
  );
  assert.equal(
    conn.arePortsCompatible(
      conn.getPortDefinition(dtMap.get("tierod.proc"), "left"),
      conn.getPortDefinition(dtMap.get("balljoint.proc"), "ball"),
      "tie-rod-link",
      "spherical",
    ),
    true,
  );

  // Ackermann check: turning left -> inner (left) wheel turns sharper than outer (right) wheel
  const ack = engine.solveSteeringAckermann({ steerAngle: 0.35, wheelbase: 220, trackWidth: 316 });
  assert.ok(ack.leftAngle > ack.rightAngle, "inner wheel must turn sharper than outer wheel (Ackermann)");
  assert.ok(Number.isFinite(ack.turnRadius) && ack.turnRadius > 0);
});

test("Hydraulic Excavator class: turntable/actuator ports and closed-loop solveActuatorTriangle", () => {
  const engine = createEngine({ THREE, partMap, pitch: PITCH });
  const exMap = new Map([
    ...partMap.entries(),
    ["turntable.proc", { id: "turntable.proc", name: "Turntable 56T", kind: "turntable", teeth: 56 }],
    ["actuator.proc", { id: "actuator.proc", name: "Actuator 5L", kind: "actuator", length: 100 }],
    ["frame5x7.proc", { id: "frame5x7.proc", name: "Frame 5x7", kind: "frame", width: 5, length: 7 }],
  ]);
  const conn = createConnectorSystem({ THREE, pitch: PITCH, partMap: exMap, instances: [], connections: [] });

  assert.equal(
    conn.arePortsCompatible(
      conn.getPortDefinition(exMap.get("turntable.proc"), "base"),
      conn.getPortDefinition(exMap.get("frame5x7.proc"), "spine:front"),
      "turntable-slew",
      "revolute",
    ),
    true,
  );
  assert.equal(
    conn.arePortsCompatible(
      conn.getPortDefinition(exMap.get("actuator.proc"), "rod"),
      conn.getPortDefinition(exMap.get("32316.dat"), "hole:3"),
      "actuator-drive",
      "prismatic",
    ),
    true,
  );

  // Verify boom piston extends monotonically as boom lifts from 0.44 rad -> 1.00 rad
  const boomLow = engine.solveActuatorTriangle({
    anchorA: [42, 6, -6],
    anchorB: [20 + Math.cos(0.44) * 82, 22 + Math.sin(0.44) * 82, -6],
    restLength: 100,
  });
  const boomHigh = engine.solveActuatorTriangle({
    anchorA: [42, 6, -6],
    anchorB: [20 + Math.cos(1.00) * 82, 22 + Math.sin(1.00) * 82, -6],
    restLength: 100,
  });
  assert.ok(boomHigh.length > boomLow.length, "boom hydraulic piston must extend as boom lifts");
  assert.equal(boomLow.inRange, true);
  assert.equal(boomHigh.inRange, true);
});

test("Walking Leg class: universal solveDistanceConstraints solves 2-loop gait over 360° & catches impossible loops", () => {
  const engine = createEngine({ THREE, partMap, pitch: PITCH });
  const edges = [
    { a: "ground", b: "knee", length: 68 },
    { a: "crankPin", b: "knee", length: 66 },
    { a: "crankPin", b: "ankle", length: 92 },
    { a: "knee", b: "ankle", length: 58 },
  ];

  const state = { knee: [-8, 136], ankle: [-24, 84] };
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  let worstErr = 0;

  for (let s = 0; s < 36; s++) {
    const a = (s * Math.PI * 2) / 36;
    const crankPin = [56 + Math.cos(a) * 26, 120 + Math.sin(a) * 26];
    const sol = engine.solveDistanceConstraints({
      nodes: state,
      edges,
      pinned: { ground: [0, 118], crankPin },
      iterations: 64,
      tol: 0.15,
    });
    assert.equal(sol.converged, true, `step ${s} must converge (residual=${sol.maxResidual})`);
    state.knee = sol.nodes.knee;
    state.ankle = sol.nodes.ankle;
    if (sol.maxResidual > worstErr) worstErr = sol.maxResidual;

    const fx = sol.nodes.ankle[0] + (sol.nodes.ankle[0] - sol.nodes.knee[0]) * 0.9;
    const fy = sol.nodes.ankle[1] + (sol.nodes.ankle[1] - sol.nodes.knee[1]) * 0.9;
    minX = Math.min(minX, fx); maxX = Math.max(maxX, fx);
    minY = Math.min(minY, fy); maxY = Math.max(maxY, fy);
  }

  assert.ok(maxX - minX > 30, "walking foot must trace a real horizontal stride");
  assert.ok(maxY - minY > 15, "walking foot must trace a real vertical lift");
  assert.ok(worstErr < 0.15, "2-loop residual must stay tight across full 360° crank");

  // Impossible linkage MUST fail loudly!
  const impossible = engine.solveDistanceConstraints({
    nodes: { mid: [50, 0] },
    edges: [
      { a: "a", b: "mid", length: 10 },
      { a: "b", b: "mid", length: 10 },
    ],
    pinned: { a: [0, 0], b: [100, 0] },
    iterations: 32,
  });
  assert.equal(impossible.converged, false, "impossible distance loop must report converged=false");
  assert.ok(impossible.unmetEdges.length > 0);
});

test("SAP broadphase: zero false negatives vs brute force & prunes >95% of 100-part spread pairs", () => {
  const lod = createLODPipeline({ THREE, connectors, partMap, pitch: PITCH });
  const capsules = Array.from({ length: 100 }, (_, i) => ({
    id: "p" + i,
    endA: [i * 30, 0, 0],
    endB: [i * 30 + 20, 0, 0],
    radius: 9,
  }));
  // Inject one overlapping pair between distant index 5 and 95 (placed near p5)
  capsules[95] = { id: "p95", endA: [5 * 30 + 4, 2, 0], endB: [5 * 30 + 16, 2, 0], radius: 9 };

  const candidates = lod.sweepAndPrune(capsules, 4, 9);
  const totalPairs = (100 * 99) / 2;
  assert.ok(candidates.length < totalPairs * 0.05, "SAP must prune >95% of distant pairs");
  assert.ok(
    candidates.some(([a, b]) => (a === 5 && b === 95) || (a === 95 && b === 5)),
    "SAP must NEVER miss a true overlapping pair (zero false negatives)",
  );
});

test("FABRIK solver: converges 64-link serial chain where naive Gauss-Seidel stalled", () => {
  const engine = createEngine({ THREE, partMap, pitch: PITCH });
  const n = 64;
  const points = Array.from({ length: n + 1 }, (_, i) => [i * 10, 0]);
  const lengths = Array.from({ length: n }, () => 10);
  const sol = engine.solveChainFABRIK({
    points,
    lengths,
    start: [0, 0],
    end: [n * 8, n * 2],
    iterations: 24,
    tol: 0.05,
  });
  assert.equal(sol.reachable, true);
  assert.equal(sol.converged, true, `64-link chain must converge (residual=${sol.maxResidual})`);
  assert.ok(sol.maxResidual <= 0.05);
});
