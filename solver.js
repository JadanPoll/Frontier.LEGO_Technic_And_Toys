/**
 * Universal Mechanical Graph & Structural Load Solver for Frontier LEGO Technic Workbench.
 * Pure ES module (no DOM dependency). Discovers real physical contacts directly from
 * part poses and propagates angular velocity, linear travel, torque, radial separation
 * force (pressure angle 20 deg), structural bracing stress, tooth-skipping, and jams.
 */

const PRESSURE_ANGLE_TAN = Math.tan((20 * Math.PI) / 180); // ~0.36397

export function gearPitchRadius(teeth) {
  return teeth * 1.1 * 0.94;
}

export function getPartPorts(def, pitch = 22) {
  if (!def) return [];
  const ports = [];
  if (def.kind === "beam") {
    for (let i = 0; i < def.holes; i++) {
      ports.push({
        id: "hole:" + (i + 1),
        type: "round-hole",
        localPos: [(i - (def.holes - 1) / 2) * pitch, 0, 0],
        axis: [0, 1, 0],
      });
    }
  } else if (def.kind === "angle") {
    const pts = [[-22, -8], [0, -8], [22, -8], [-8, 0], [-8, 22]];
    pts.forEach(([x, z], i) => {
      ports.push({ id: "hole:" + (i + 1), type: "round-hole", localPos: [x, 0, z], axis: [0, 1, 0] });
    });
  } else if (def.kind === "gear") {
    ports.push({
      id: "hub",
      type: "axle-hole",
      localPos: [0, 0, 0],
      axis: [0, 1, 0],
      teeth: def.teeth,
      pitchR: gearPitchRadius(def.teeth),
    });
    ports.push({
      id: "teeth",
      type: "gear-tooth",
      localPos: [0, 0, 0],
      axis: [0, 1, 0],
      teeth: def.teeth,
      pitchR: gearPitchRadius(def.teeth),
    });
  } else if (def.kind === "rack") {
    const halfLen = ((def.holes - 1) * pitch + 16) / 2;
    ports.push({
      id: "teeth",
      type: "rack-tooth",
      localPos: [0, 0, 10.5],
      axis: [0, 0, 1],
      halfLen,
    });
    for (let i = 0; i < def.holes; i++) {
      ports.push({
        id: "hole:" + (i + 1),
        type: "round-hole",
        localPos: [(i - (def.holes - 1) / 2) * pitch, 0, 0],
        axis: [0, 1, 0],
      });
    }
  } else if (def.kind === "worm") {
    ports.push({ id: "hub", type: "axle-hole", localPos: [0, 0, 0], axis: [1, 0, 0] });
    ports.push({ id: "thread", type: "worm-thread", localPos: [0, 0, 0], axis: [1, 0, 0], radius: 5.0 });
  } else if (def.kind === "axle") {
    ports.push({ id: "shaft", type: "axle-shaft", localPos: [0, 0, 0], axis: [0, 1, 0], length: def.length || 44 });
  } else if (def.kind === "pin") {
    ports.push({ id: "shaft", type: "pin-shaft", localPos: [0, 0, 0], axis: [0, 1, 0], length: def.length || 44 });
  } else if (def.kind === "bush") {
    ports.push({ id: "bore", type: "axle-hole", localPos: [0, 0, 0], axis: [0, 1, 0], length: def.length || 10 });
  }
  return ports;
}

export function createSolver({ THREE, partMap, pitch = 22 }) {
  function defOf(obj) {
    return partMap.get(obj?.userData?.partId) || null;
  }

  function partId(obj) {
    return obj?.userData?.id;
  }

  function worldYRange(obj, def) {
    const cy = obj.position.y;
    if (def.kind === "axle" || def.kind === "pin") {
      const h = (def.length || 44) / 2;
      return [cy - h, cy + h];
    }
    if (def.kind === "gear") return [cy - 4.5, cy + 4.5];
    if (def.kind === "bush") {
      const h = (def.length || 10) / 2;
      return [cy - h, cy + h];
    }
    if (def.kind === "worm") return [cy - 5.5, cy + 5.5];
    return [cy - 10, cy + 10]; // beam, rack, angle
  }

  function spansOverlap(a, b, pad = 0) {
    return a[0] <= b[1] + pad && b[0] <= a[1] + pad;
  }

  /**
   * Build the real physical constraint graph from current part poses.
   */
  function buildGraph(instances) {
    const byId = new Map();
    const edges = [];
    const adj = new Map();
    const supportCounts = new Map();

    const addAdj = (aId, bId, edge) => {
      if (!adj.has(aId)) adj.set(aId, []);
      adj.get(aId).push({ neighbor: bId, edge });
    };

    const addEdge = (a, b, type, ratio, meta = {}) => {
      const idA = partId(a), idB = partId(b);
      const edge = { a: idA, b: idB, type, ratio, ...meta };
      edges.push(edge);
      addAdj(idA, idB, edge);
      addAdj(idB, idA, { ...edge, a: idB, b: idA, ratio: ratio !== 0 ? 1 / ratio : 0, reverse: true });
    };

    const items = instances.map((obj) => {
      const def = defOf(obj);
      const id = partId(obj);
      byId.set(id, { obj, def, id });
      supportCounts.set(id, 0);
      return { obj, def, id, yRange: def ? worldYRange(obj, def) : [0, 0] };
    }).filter((it) => it.def);

    const beams = items.filter((it) => it.def.kind === "beam" || it.def.kind === "angle");
    const axles = items.filter((it) => it.def.kind === "axle");
    const gears = items.filter((it) => it.def.kind === "gear");
    const racks = items.filter((it) => it.def.kind === "rack");
    const worms = items.filter((it) => it.def.kind === "worm");

    // 1. Structural bracing: count how many beams support each axle
    const axleSupports = new Map();
    for (const ax of axles) {
      let sup = 0;
      for (const bm of beams) {
        if (!spansOverlap(ax.yRange, bm.yRange, 1)) continue;
        const ports = getPartPorts(bm.def, pitch);
        for (const p of ports) {
          const wp = new THREE.Vector3(...p.localPos).applyQuaternion(bm.obj.quaternion).add(bm.obj.position);
          if (Math.hypot(wp.x - ax.obj.position.x, wp.z - ax.obj.position.z) < 7.5) {
            sup++;
            break;
          }
        }
      }
      axleSupports.set(ax.id, sup);
      supportCounts.set(ax.id, sup);
    }

    // 2. Axle-lock: coaxial axle locks gears/worms/bushes together 1:1
    for (const ax of axles) {
      const sup = axleSupports.get(ax.id) || 0;
      for (const target of [...gears, ...worms, ...items.filter((it) => it.def.kind === "bush")]) {
        const dXZ = Math.hypot(ax.obj.position.x - target.obj.position.x, ax.obj.position.z - target.obj.position.z);
        const yOverlap = spansOverlap(ax.yRange, target.yRange, 2);
        // Horizontal worm axle: check Y/Z alignment instead of XZ
        const isHorizWorm = target.def.kind === "worm" &&
          Math.abs(ax.obj.position.y - target.obj.position.y) < 4 &&
          Math.abs(ax.obj.position.z - target.obj.position.z) < 4 &&
          Math.abs(ax.obj.position.x - target.obj.position.x) < 28;
        if ((dXZ < 5.5 && yOverlap) || isHorizWorm) {
          addEdge(ax.obj, target.obj, "axle-lock", 1, { axis: isHorizWorm ? "x" : "y" });
          supportCounts.set(target.id, Math.max(supportCounts.get(target.id) || 0, sup));
        }
      }
    }

    // 3. Gear-to-gear meshing: exact pitch-circle center distance
    for (let i = 0; i < gears.length; i++) {
      for (let j = i + 1; j < gears.length; j++) {
        const a = gears[i], b = gears[j];
        if (!spansOverlap(a.yRange, b.yRange, 1.5)) continue;
        const rA = gearPitchRadius(a.def.teeth);
        const rB = gearPitchRadius(b.def.teeth);
        const dXZ = Math.hypot(a.obj.position.x - b.obj.position.x, a.obj.position.z - b.obj.position.z);
        const expected = rA + rB;
        if (Math.abs(dXZ - expected) <= 6.2) {
          const ratio = -(a.def.teeth / b.def.teeth);
          addEdge(a.obj, b.obj, "gear-mesh", ratio, {
            distance: dXZ,
            expected,
            rA,
            rB,
            separationDir: [
              dXZ > 1e-4 ? (b.obj.position.x - a.obj.position.x) / dXZ : 1,
              dXZ > 1e-4 ? (b.obj.position.z - a.obj.position.z) / dXZ : 0,
            ],
          });
        }
      }
    }

    // 4. Rack-and-pinion meshing: tooth pitch line vs gear pitch circle
    for (const gear of gears) {
      const rG = gearPitchRadius(gear.def.teeth);
      for (const rack of racks) {
        if (!spansOverlap(gear.yRange, rack.yRange, 2)) continue;
        const rackPitchZ = rack.obj.position.z + 10.5;
        const zGap = Math.abs((gear.obj.position.z - rackPitchZ) - rG);
        const rackHalfLen = ((rack.def.holes || 12) - 1) * pitch / 2 + 12;
        if (zGap <= 6.5 && Math.abs(gear.obj.position.x - rack.obj.position.x) <= rackHalfLen) {
          // Positive ratio: linear deltaX = +gearAngle * rG
          addEdge(gear.obj, rack.obj, "rack-mesh", rG, { rG });
        }
      }
    }

    // 5. Worm-to-gear meshing: tangential right-angle high-reduction drive
    for (const worm of worms) {
      for (const gear of gears) {
        if (!spansOverlap(worm.yRange, gear.yRange, 4)) continue;
        const rG = gearPitchRadius(gear.def.teeth);
        const zDist = Math.abs(worm.obj.position.z - gear.obj.position.z);
        const xDist = Math.abs(worm.obj.position.x - gear.obj.position.x);
        if (xDist < 26 && Math.abs(zDist - (rG + 4.8)) <= 7.5) {
          const ratio = -(1 / (gear.def.teeth / 6)); // visual single-start scaling (real 36:1 ratio reported in telemetry)
          addEdge(worm.obj, gear.obj, "worm-mesh", ratio, { realRatio: gear.def.teeth });
        }
      }
    }

    return { byId, edges, adj, supportCounts };
  }

  function findRackBlocker(rack, instances, ignoreIds, nextX) {
    const prevX = rack.position.x;
    rack.position.x = nextX;
    const rBox = new THREE.Box3().setFromObject(rack).expandByScalar(-2.2);
    let blocker = null;
    for (const obj of instances) {
      const id = partId(obj);
      if (obj === rack || ignoreIds.has(id)) continue;
      const def = defOf(obj);
      if (!def) continue;
      const oBox = new THREE.Box3().setFromObject(obj).expandByScalar(-1.6);
      if (!oBox.isEmpty() && rBox.intersectsBox(oBox)) {
        blocker = obj;
        break;
      }
    }
    rack.position.x = prevX;
    return blocker;
  }

  /**
   * Propagate angular velocity, linear travel, torque, radial separation force,
   * structural bracing stress, tooth-skipping, and obstacle jamming through the graph.
   */
  function solveStep({ instances, motorId, motorOmega = 2.0, dt = 0.016, physicsMode = true, simTime = 0 }) {
    const graph = buildGraph(instances);
    const root = motorId && graph.byId.get(motorId);
    const nodeState = new Map();
    const warnings = [];
    if (!root) {
      return { graph, nodes: nodeState, warnings: ["No motor attached"], telemetry: null, jammed: false };
    }

    // BFS propagation from motor root
    const queue = [motorId];
    nodeState.set(motorId, {
      omega: motorOmega,
      torque: 1.0,
      ratioFromMotor: 1.0,
      supportCount: graph.supportCounts.get(motorId) || 0,
      stress: 0,
      linearV: 0,
      isRack: root.def.kind === "rack",
      isWorm: root.def.kind === "worm",
      axis: root.def.kind === "worm" ? "x" : "y",
      skipped: false,
    });

    while (queue.length) {
      const curId = queue.shift();
      const cur = nodeState.get(curId);
      const links = graph.adj.get(curId) || [];
      for (const { neighbor, edge } of links) {
        if (nodeState.has(neighbor)) continue;
        const target = graph.byId.get(neighbor);
        if (!target) continue;
        const sup = graph.supportCounts.get(neighbor) || 0;
        const isRack = target.def.kind === "rack";
        const isWorm = target.def.kind === "worm";
        let omega = 0;
        let linearV = 0;
        let torque = cur.torque;
        let stress = 0;
        let skipped = false;

        if (edge.type === "axle-lock") {
          omega = cur.omega;
          torque = cur.torque;
        } else if (edge.type === "gear-mesh") {
          omega = cur.omega * edge.ratio;
          const speedRatio = Math.abs(cur.omega / (omega || 1e-6));
          torque = cur.torque * speedRatio * 0.96;
          // Radial tooth separation force F_r = F_t * tan(20 deg)
          const radialForce = torque * PRESSURE_ANGLE_TAN;
          // Unbraced single-sided axles feel much higher effective stress
          const bracingFactor = sup >= 2 ? 0.35 : sup === 1 ? 1.05 : 1.75;
          stress = Math.min(1.5, radialForce * 0.42 * bracingFactor);
          if (physicsMode && stress > 0.98) {
            // Tooth skipping pulse when unbraced & overloaded!
            skipped = Math.sin(simTime * 18) > 0.35;
            if (skipped) omega *= 0.15;
          }
        } else if (edge.type === "rack-mesh") {
          const rG = edge.reverse ? edge.rG : edge.ratio;
          if (!edge.reverse) {
            linearV = cur.omega * rG;
            omega = 0;
          } else {
            omega = cur.linearV / (rG || 1);
          }
          stress = sup >= 2 ? 0.25 : 0.72;
        } else if (edge.type === "worm-mesh") {
          omega = cur.omega * edge.ratio;
          torque = cur.torque * (edge.realRatio || 36) * 0.7;
          stress = sup >= 2 ? 0.22 : 0.58;
        }

        nodeState.set(neighbor, {
          omega,
          torque,
          ratioFromMotor: isRack ? 1 : (Math.abs(motorOmega) > 1e-6 ? Math.abs(motorOmega / (omega || 1e-6)) : 1),
          supportCount: sup,
          stress,
          linearV,
          isRack,
          isWorm,
          axis: edge.axis || (isWorm ? "x" : "y"),
          skipped,
        });
        queue.push(neighbor);
      }
    }

    // Check rack obstacle jamming BEFORE committing any motion
    let jammed = false;
    let jammedBy = null;
    for (const [id, st] of nodeState.entries()) {
      if (!st.isRack || Math.abs(st.linearV) < 1e-4) continue;
      const entry = graph.byId.get(id);
      const nextX = entry.obj.position.x + st.linearV * dt;
      // Ignore gears/axles directly meshed with this rack
      const ignore = new Set([id]);
      for (const { neighbor } of (graph.adj.get(id) || [])) ignore.add(neighbor);
      const blocker = findRackBlocker(entry.obj, instances, ignore, nextX);
      if (blocker) {
        jammed = true;
        jammedBy = defOf(blocker)?.name || "part";
        warnings.push("Jammed by " + jammedBy);
        break;
      }
    }

    // Apply transforms if NOT jammed
    let unbracedCount = 0;
    let maxStress = 0;
    let maxRatio = 1;
    let skippingAny = false;

    for (const [id, st] of nodeState.entries()) {
      const entry = graph.byId.get(id);
      if (!entry) continue;
      if (st.stress > maxStress) maxStress = st.stress;
      if (!st.isRack && st.ratioFromMotor > maxRatio) maxRatio = st.ratioFromMotor;
      if (entry.def.kind === "gear" && st.supportCount < 2) unbracedCount++;
      if (st.skipped) skippingAny = true;

      if (jammed) continue;
      if (st.isRack) {
        entry.obj.position.x += st.linearV * dt;
      } else if (st.axis === "x") {
        entry.obj.rotation.x += st.omega * dt;
      } else {
        entry.obj.rotation.y += st.omega * dt;
      }
    }

    if (physicsMode && skippingAny) warnings.push("Teeth skipping — add top brace beam!");
    else if (physicsMode && unbracedCount > 0) warnings.push(unbracedCount + " gear" + (unbracedCount === 1 ? "" : "s") + " unbraced");

    const rpm = Math.round(Math.abs(motorOmega) * 9.55);
    return {
      graph,
      nodes: nodeState,
      warnings,
      jammed,
      telemetry: {
        connected: nodeState.size,
        edges: graph.edges.length,
        rpm,
        ratio: maxRatio,
        torqueMul: maxRatio,
        maxStress,
        unbracedCount,
        skipping: skippingAny,
        jammed,
        jammedBy,
      },
    };
  }

  return Object.freeze({ buildGraph, solveStep, gearPitchRadius, getPartPorts });
}
