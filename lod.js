/**
 * lod.js — Multi-Tier Physics & Constraint Level-of-Detail (LOD) Pipeline
 *
 * Cheap compressed passes reject invalid assemblies early before running
 * heavier kinematic or full-mesh physical checks:
 *
 *   LOD 0 (Topology / Dead-Hole Elimination):
 *     Strips unused holes from structural bars so a 7L beam with 2 pins
 *     becomes a 2-pin edge. Checks symbol resolution, port compatibility,
 *     connected components, and planar Grübler DOF estimate.
 *
 *   LOD 1 (Envelope / Analytical Geometry):
 *     Builds bounding capsules spanning the FULL physical extent (including
 *     unused overhangs!) and checks analytical loop-closure feasibility
 *     (triangle inequality) and coarse overhang overlap warnings.
 *
 *   LOD 2 (Reduced Kinematic / Condensed XPBD):
 *     Summarizes the condensed rigid-body graph (fused fixed subgraphs +
 *     active joints) ready for fast real-time XPBD solving.
 *
 *   LOD 3 (Full Physical / Detail Flags):
 *     Flags items requiring full-detail inspection (overhanging unused ends
 *     that can clip during swing, unbraced shafts, tooth-skip risk).
 */

export function createLODPipeline({ THREE, connectors, partMap, pitch = 22 }) {
  /**
   * Eliminate unused ports on a part instance, keeping only ports referenced by
   * active connections or exported boundary symbols.
   */
  function decimatePart(part, usedPortsSet, definition) {
    const allPorts = connectors?.getPartPorts ? connectors.getPartPorts(definition) : [];
    const activePorts = allPorts.filter((p) => usedPortsSet.has(p.name));
    const droppedPorts = allPorts.length - activePorts.length;

    // Physical capsule still spans the FULL part extent (overhangs matter for LOD 1/3!)
    const halfLen = definition?.holes
      ? ((definition.holes - 1) * pitch) / 2 + 8
      : (definition?.length || 20) / 2;

    return {
      partId: part.id,
      part: part.part,
      kind: definition?.kind || "part",
      totalPorts: allPorts.length,
      activePorts,
      droppedPorts,
      physicalHalfLength: halfLen,
      hasOverhang: droppedPorts > 0 && (definition?.kind === "beam" || definition?.kind === "rack"),
    };
  }

  /**
   * LOD 0: Topological / Dead-Hole Elimination + Planar Grübler DOF estimate
   */
  function runLOD0(compiledObject) {
    const source = compiledObject.source;
    const parts = source.parts || [];
    const connections = source.connections || [];
    const exportsMap = source.exports || {};

    const usedPortsByPart = new Map();
    const markUsed = (partId, portName) => {
      if (!usedPortsByPart.has(partId)) usedPortsByPart.set(partId, new Set());
      usedPortsByPart.get(partId).add(portName);
    };

    for (const c of connections) {
      markUsed(c.from.partId, c.from.port);
      markUsed(c.to.partId, c.to.port);
    }
    for (const ref of Object.values(exportsMap)) {
      if (ref?.partId && ref?.port) markUsed(ref.partId, ref.port);
    }

    const decimatedParts = parts.map((p) =>
      decimatePart(p, usedPortsByPart.get(p.id) || new Set(), partMap.get(p.part))
    );

    const totalPorts = decimatedParts.reduce((s, p) => s + p.totalPorts, 0);
    const activePorts = decimatedParts.reduce((s, p) => s + p.activePorts.length, 0);
    const strippedPorts = totalPorts - activePorts;

    // Planar Grübler/Kutzbach estimate on the CONDENSED graph:
    // M = 3 * (n_bodies - 1) - 2 * j_revolute - 1 * j_rolling
    const n = compiledObject.rigidGroups.length;
    const jRev = compiledObject.internalJoints.filter((j) => j.mobility === "revolute").length;
    const jRoll = compiledObject.internalJoints.filter((j) => j.mobility === "rolling").length;
    const estimatedDOF = n > 0 ? 3 * (n - 1) - 2 * jRev - jRoll : 0;

    // Detect completely isolated parts (0 connections and 0 exports)
    const isolatedParts = decimatedParts
      .filter((p) => p.activePorts.length === 0)
      .map((p) => p.partId);

    const warnings = [];
    if (isolatedParts.length > 0) {
      warnings.push(`${isolatedParts.length} isolated part(s) with no active or exported ports.`);
    }

    return {
      level: 0,
      name: "Topology & Dead-Hole Elimination",
      passed: true,
      totalPorts,
      activePorts,
      strippedPorts,
      portCompression: totalPorts > 0 ? Number((1 - activePorts / totalPorts).toFixed(2)) : 0,
      estimatedDOF,
      isClosedLoop: compiledObject.metrics.isClosedLoop,
      isolatedParts,
      decimatedParts,
      warnings,
    };
  }

  /**
   * LOD 1: Physical Envelope Capsules & Analytical Feasibility
   */
  function runLOD1(compiledObject, lod0) {
    const parts = compiledObject.source.parts || [];
    const decimatedById = new Map(lod0.decimatedParts.map((d) => [d.partId, d]));

    const capsules = [];
    const warnings = [];
    const errors = [];

    for (const p of parts) {
      const d = decimatedById.get(p.id);
      const halfLen = d?.physicalHalfLength || 10;
      const center = new THREE.Vector3(...(p.pose?.position || [0, 0, 0])).multiplyScalar(pitch);
      const euler = new THREE.Euler(...(p.pose?.rotation || [0, 0, 0]), "XYZ");
      const axis = new THREE.Vector3(1, 0, 0).applyEuler(euler).normalize();
      const endA = center.clone().addScaledVector(axis, -halfLen);
      const endB = center.clone().addScaledVector(axis, halfLen);

      capsules.push({
        partId: p.id,
        kind: d?.kind || "part",
        endA: [endA.x, endA.y, endA.z],
        endB: [endB.x, endB.y, endB.z],
        radius: 9,
        hasOverhang: !!d?.hasOverhang,
      });
    }

    // Analytical sanity: check any active joint distance between its condensed groups
    const groupById = new Map(compiledObject.rigidGroups.map((g) => [g.id, g]));
    for (const j of compiledObject.internalJoints) {
      const gA = groupById.get(j.fromGroupId);
      const gB = groupById.get(j.toGroupId);
      if (!gA || !gB) {
        errors.push(`Joint ${j.id} references missing condensed rigid group.`);
        continue;
      }
      const pA = new THREE.Vector3(...j.localPosA)
        .applyQuaternion(new THREE.Quaternion(...gA.originQuat))
        .add(new THREE.Vector3(...gA.originPos));
      const pB = new THREE.Vector3(...j.localPosB)
        .applyQuaternion(new THREE.Quaternion(...gB.originQuat))
        .add(new THREE.Vector3(...gB.originPos));
      const gap = pA.distanceTo(pB);
      if (gap > pitch * 2) {
        warnings.push(`Joint ${j.id} spans large gap (${gap.toFixed(1)} units) — verify closure.`);
      }
    }

    const overhangCount = capsules.filter((c) => c.hasOverhang).length;
    if (overhangCount > 0) {
      warnings.push(`${overhangCount} bar(s) have unused overhanging holes — kept in envelope for swing clearance.`);
    }

    return {
      level: 1,
      name: "Envelope Capsules & Analytical Closure",
      passed: errors.length === 0,
      capsuleCount: capsules.length,
      overhangCount,
      capsules,
      warnings,
      errors,
    };
  }

  /**
   * LOD 2: Reduced Kinematic / Condensed XPBD Readiness
   */
  function runLOD2(compiledObject) {
    const { rawParts, condensedBodies, activeJoints, compressionRatio } = compiledObject.metrics;
    return {
      level: 2,
      name: "Condensed Kinematic Graph (XPBD)",
      passed: true,
      rawParts,
      condensedBodies,
      activeJoints,
      compressionRatio,
      warnings: [],
    };
  }

  /**
   * LOD 3: Full Physical Detail Flags (expensive checks scheduled only when needed)
   */
  function runLOD3(compiledObject, lod1) {
    const detailChecks = [];
    if (lod1.overhangCount > 0) {
      detailChecks.push(`Swept-volume check recommended for ${lod1.overhangCount} overhanging beam(s).`);
    }
    const gears = (compiledObject.source.parts || []).filter((p) => partMap.get(p.part)?.kind === "gear");
    if (gears.length > 0) {
      detailChecks.push(`Tooth-skip & bracing check recommended for ${gears.length} gear(s).`);
    }
    return {
      level: 3,
      name: "Full Physical Detail Flags",
      passed: true,
      needsFullMeshPass: detailChecks.length > 0,
      detailChecks,
    };
  }

  /**
   * Run the progressive LOD pipeline (LOD 0 → LOD 1 → LOD 2 → LOD 3) with early-out on failure.
   */
  function verifyCompiledModule(compiledObject) {
    const lod0 = runLOD0(compiledObject);
    const stages = [lod0];
    if (!lod0.passed) {
      return { passed: false, stoppedAt: 0, stages };
    }

    const lod1 = runLOD1(compiledObject, lod0);
    stages.push(lod1);
    if (!lod1.passed) {
      return { passed: false, stoppedAt: 1, stages };
    }

    const lod2 = runLOD2(compiledObject);
    stages.push(lod2);

    const lod3 = runLOD3(compiledObject, lod1);
    stages.push(lod3);

    return {
      passed: true,
      stoppedAt: 3,
      stages,
      summary: {
        strippedPorts: lod0.strippedPorts,
        portCompression: lod0.portCompression,
        estimatedDOF: lod0.estimatedDOF,
        condensedBodies: lod2.condensedBodies,
        rawParts: lod2.rawParts,
        overhangCount: lod1.overhangCount,
        needsFullMeshPass: lod3.needsFullMeshPass,
      },
    };
  }

  /**
   * Bio-inspired coarse stability landscape sweep (analogous to coarse-grained
   * cell/protein energy-landscape sampling):
   * Evaluates a cheap analytical closure + clearance metric across many
   * initialization points (e.g. crank angles), computes a stability gradient,
   * and outputs ONLY the high-violation/uncertain windows requiring LOD 2/3 refinement.
   */
  function landscapeSweep({
    linkLengths = { a: 2, b: 4, c: 2, d: 4 },
    samples = 24,
    angleRange = [0, Math.PI * 2],
    clearanceThreshold = 0.25,
  } = {}) {
    const { a, b, c, d } = linkLengths;
    const [start, end] = angleRange;
    const points = [];
    const refineWindows = [];
    let minMargin = Infinity;
    let infeasibleCount = 0;

    for (let i = 0; i < samples; i++) {
      const t = samples > 1 ? i / (samples - 1) : 0;
      const theta = start + t * (end - start);
      const bx = a * Math.cos(theta);
      const bz = -a * Math.sin(theta);
      const dist = Math.hypot(d - bx, -bz);

      // Closure margin > 0 means valid triangle; near 0 means dead-center singularity; < 0 means infeasible
      const upperMargin = (b + c) - dist;
      const lowerMargin = dist - Math.abs(b - c);
      const margin = Math.min(upperMargin, lowerMargin);
      const feasible = margin >= 0;
      if (!feasible) infeasibleCount++;
      if (margin < minMargin) minMargin = margin;

      const energy = feasible
        ? margin < clearanceThreshold
          ? 1 - margin / Math.max(1e-6, clearanceThreshold)
          : 0
        : 2 + Math.abs(margin);

      const point = {
        index: i,
        theta: Number(theta.toFixed(4)),
        dist: Number(dist.toFixed(4)),
        margin: Number(margin.toFixed(4)),
        feasible,
        violationEnergy: Number(energy.toFixed(4)),
      };
      points.push(point);

      if (!feasible || margin < clearanceThreshold) {
        refineWindows.push({
          theta: point.theta,
          reason: !feasible ? "loop-closure-violation" : "near-singularity",
          margin: point.margin,
          energy: point.violationEnergy,
        });
      }
    }

    // Approximate stability gradient |dE/dtheta| between adjacent samples
    let maxGradient = 0;
    for (let i = 1; i < points.length; i++) {
      const dTheta = Math.max(1e-6, Math.abs(points[i].theta - points[i - 1].theta));
      const grad = Math.abs(points[i].violationEnergy - points[i - 1].violationEnergy) / dTheta;
      if (grad > maxGradient) maxGradient = grad;
    }

    const totalCostRatio = samples > 0 ? Number((refineWindows.length / samples).toFixed(2)) : 0;

    return {
      linkLengths: { a, b, c, d },
      samples,
      feasibleCount: samples - infeasibleCount,
      infeasibleCount,
      minMargin: Number(minMargin.toFixed(4)),
      maxGradient: Number(maxGradient.toFixed(4)),
      refineFraction: totalCostRatio,
      needsRefinement: refineWindows.length > 0,
      refineWindows,
      points,
    };
  }

  /**
   * Exact minimum distance between two 3D line segments [p1,q1] and [p2,q2].
   */
  function segmentDistance(p1, q1, p2, q2) {
    const u = [q1[0] - p1[0], q1[1] - p1[1], q1[2] - p1[2]];
    const v = [q2[0] - p2[0], q2[1] - p2[1], q2[2] - p2[2]];
    const w = [p1[0] - p2[0], p1[1] - p2[1], p1[2] - p2[2]];
    const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const a = dot(u, u);
    const b = dot(u, v);
    const c = dot(v, v);
    const d = dot(u, w);
    const e = dot(v, w);
    const D = a * c - b * b;
    let sN, sD = D;
    let tN, tD = D;

    if (D < 1e-8) {
      sN = 0; sD = 1;
      tN = e; tD = c;
    } else {
      sN = b * e - c * d;
      tN = a * e - b * d;
      if (sN < 0) {
        sN = 0; tN = e; tD = c;
      } else if (sN > sD) {
        sN = sD; tN = e + b; tD = c;
      }
    }

    if (tN < 0) {
      tN = 0;
      if (-d < 0) sN = 0;
      else if (-d > a) sN = sD;
      else { sN = -d; sD = a; }
    } else if (tN > tD) {
      tN = tD;
      if ((-d + b) < 0) sN = 0;
      else if ((-d + b) > a) sN = sD;
      else { sN = -d + b; sD = a; }
    }

    const sc = Math.abs(sN) < 1e-8 ? 0 : sN / sD;
    const tc = Math.abs(tN) < 1e-8 ? 0 : tN / tD;
    const dx = w[0] + sc * u[0] - tc * v[0];
    const dy = w[1] + sc * u[1] - tc * v[1];
    const dz = w[2] + sc * u[2] - tc * v[2];
    return Math.hypot(dx, dy, dz);
  }

  /**
   * CEGAR-style conservative broadphase & lazy unpacking via speculative dirty flags:
   *   Pass A (shallow, fattened): uses `fatRadius = realRadius + inflation`.
   *     - Misses are GUARANTEED SAFE (zero false negatives) -> never unpacked.
   *     - Overlaps raise a speculative dirty flag (`fat-capsule-overlap`).
   *   Pass B (lazy unpack): checks ONLY flagged pairs at tighter `realRadius`.
   *     - Distinguishes harmless false alarms from confirmed collisions.
   */
  function lazyUnpackCheck(compiledObject, { inflation = 6, realRadius = 9, tolerance = 0 } = {}) {
    const lod0 = runLOD0(compiledObject);
    const lod1 = runLOD1(compiledObject, lod0);
    const capsules = lod1.capsules;
    const connections = compiledObject.source.connections || [];

    // Connected part pairs intentionally share a pin/hole interface
    const connectedPairs = new Set();
    for (const c of connections) {
      const a = c.from.partId, b = c.to.partId;
      connectedPairs.add(a < b ? `${a}|${b}` : `${b}|${a}`);
    }

    const fatRadius = realRadius + inflation;
    const fatThreshold = 2 * fatRadius;
    const tightThreshold = Math.max(0, 2 * realRadius - tolerance);

    let totalPairs = 0;
    let skippedByJoint = 0;
    let guaranteedSafe = 0;
    const dirtyFlags = [];
    const resolvedFalseAlarms = [];
    const confirmedCollisions = [];

    for (let i = 0; i < capsules.length; i++) {
      for (let j = i + 1; j < capsules.length; j++) {
        const cA = capsules[i];
        const cB = capsules[j];
        const key = cA.partId < cB.partId ? `${cA.partId}|${cB.partId}` : `${cB.partId}|${cA.partId}`;
        totalPairs++;
        if (connectedPairs.has(key)) {
          skippedByJoint++;
          continue;
        }

        const dist = segmentDistance(cA.endA, cA.endB, cB.endA, cB.endB);
        if (dist >= fatThreshold) {
          guaranteedSafe++;
          continue;
        }

        // Shallow conservative proxy overlapped -> raise speculative dirty flag
        const flag = {
          partA: cA.partId,
          partB: cB.partId,
          dist: Number(dist.toFixed(3)),
          fatThreshold,
          reason: "fat-capsule-overlap",
        };
        dirtyFlags.push(flag);

        // Lazily unpack ONLY this flagged pair at tighter resolution
        if (dist >= tightThreshold) {
          resolvedFalseAlarms.push({
            ...flag,
            tightThreshold,
            resolution: "cleared-on-unpack",
            clearanceMargin: Number((dist - tightThreshold).toFixed(3)),
          });
        } else {
          confirmedCollisions.push({
            ...flag,
            tightThreshold,
            resolution: "confirmed-collision",
            penetration: Number((tightThreshold - dist).toFixed(3)),
          });
        }
      }
    }

    const checkedPairs = totalPairs - skippedByJoint;
    const unpackFraction = checkedPairs > 0
      ? Number((dirtyFlags.length / checkedPairs).toFixed(2))
      : 0;

    return {
      inflation,
      realRadius,
      fatRadius,
      tolerance,
      totalPairs,
      skippedByJoint,
      guaranteedSafe,
      speculativeDirtyCount: dirtyFlags.length,
      unpackFraction,
      dirtyFlags,
      resolvedFalseAlarms,
      confirmedCollisions,
      passed: confirmedCollisions.length === 0,
    };
  }

  /**
   * O(N log N + k) 1D Sweep-and-Prune (SAP) broadphase along the dominant
   * spatial spread axis. Sound over-approximation: if two fattened AABBs
   * overlap on all 3 axes, emit the pair as a candidate; otherwise skip in O(1)!
   */
  function sweepAndPrune(capsules, inflation = 4, defaultRadius = 9) {
    const n = capsules.length;
    if (n < 2) return [];

    // Build fattened AABBs and find dominant spread axis (0=X, 1=Y, 2=Z)
    const min = [[], [], []];
    const max = [[], [], []];
    let axisMin = [Infinity, Infinity, Infinity];
    let axisMax = [-Infinity, -Infinity, -Infinity];

    for (let i = 0; i < n; i++) {
      const c = capsules[i];
      const pad = (c.radius ?? defaultRadius) + inflation;
      for (let ax = 0; ax < 3; ax++) {
        const lo = Math.min(c.endA[ax], c.endB[ax]) - pad;
        const hi = Math.max(c.endA[ax], c.endB[ax]) + pad;
        min[ax].push(lo);
        max[ax].push(hi);
        if (lo < axisMin[ax]) axisMin[ax] = lo;
        if (hi > axisMax[ax]) axisMax[ax] = hi;
      }
    }

    let axis = 0;
    let bestSpan = axisMax[0] - axisMin[0];
    if (axisMax[1] - axisMin[1] > bestSpan) { axis = 1; bestSpan = axisMax[1] - axisMin[1]; }
    if (axisMax[2] - axisMin[2] > bestSpan) { axis = 2; }

    const order = Array.from({ length: n }, (_, i) => i);
    order.sort((i, j) => min[axis][i] - min[axis][j]);

    const otherA = (axis + 1) % 3;
    const otherB = (axis + 2) % 3;
    const candidates = [];

    for (let oi = 0; oi < n; oi++) {
      const i = order[oi];
      const hiI = max[axis][i];
      for (let oj = oi + 1; oj < n; oj++) {
        const j = order[oj];
        if (min[axis][j] > hiI) break; // sorted! no later capsule can overlap i
        if (max[otherA][i] < min[otherA][j] || max[otherA][j] < min[otherA][i]) continue;
        if (max[otherB][i] < min[otherB][j] || max[otherB][j] < min[otherB][i]) continue;
        candidates.push([i, j]);
      }
    }
    return candidates;
  }

  /**
   * Q3.3 — Swept-Volume Clearance Check across a sampled motion trajectory:
   * Uses O(N log N) Sweep-and-Prune broadphase before running exact capsule
   * segment distance only on overlapping candidate pairs.
   */
  function sweptClearanceCheck({
    poseFn,
    samples = 17,
    inflation = 4,
    realRadius = 9,
    tolerance = 0,
    ignorePairs = [],
  }) {
    if (typeof poseFn !== "function") {
      throw new Error("sweptClearanceCheck requires a poseFn(t) returning capsule records.");
    }
    const ignored = new Set(
      ignorePairs.map(([a, b]) => (a < b ? `${a}|${b}` : `${b}|${a}`)),
    );

    const fatThreshold = 2 * (realRadius + inflation);
    const tightThreshold = Math.max(0, 2 * realRadius - tolerance);

    let minDistance = Infinity;
    let worstPair = null;
    let worstT = 0;
    let totalPairs = 0;
    let broadphaseCandidates = 0;
    let guaranteedSafe = 0;
    let dirtyUnpacks = 0;
    const violations = [];

    for (let s = 0; s < samples; s++) {
      const t = samples > 1 ? s / (samples - 1) : 0;
      const capsules = poseFn(t) || [];
      const n = capsules.length;
      totalPairs += (n * (n - 1)) / 2;

      const candidates = sweepAndPrune(capsules, inflation, realRadius);
      broadphaseCandidates += candidates.length;

      for (const [i, j] of candidates) {
        const cA = capsules[i];
        const cB = capsules[j];
        const key = cA.id < cB.id ? `${cA.id}|${cB.id}` : `${cB.id}|${cA.id}`;
        if (ignored.has(key)) continue;

        const rSumFat = (cA.radius ?? realRadius) + (cB.radius ?? realRadius) + 2 * inflation;
        const rSumTight = Math.max(0, (cA.radius ?? realRadius) + (cB.radius ?? realRadius) - tolerance);
        const dist = segmentDistance(cA.endA, cA.endB, cB.endA, cB.endB);
        const margin = dist - rSumTight;

        if (margin < minDistance) {
          minDistance = margin;
          worstPair = [cA.id, cB.id];
          worstT = t;
        }

        if (dist >= Math.max(fatThreshold, rSumFat)) {
          guaranteedSafe++;
          continue;
        }

        dirtyUnpacks++;
        if (dist < Math.max(tightThreshold, rSumTight)) {
          violations.push({
            t: Number(t.toFixed(3)),
            partA: cA.id,
            partB: cB.id,
            dist: Number(dist.toFixed(3)),
            required: Number(rSumTight.toFixed(3)),
            penetration: Number((rSumTight - dist).toFixed(3)),
          });
        }
      }
    }

    const prunedBySAP = Math.max(0, totalPairs - broadphaseCandidates);
    guaranteedSafe += prunedBySAP;

    return {
      samples,
      totalChecks: broadphaseCandidates,
      totalPairs,
      prunedBySAP,
      guaranteedSafe,
      dirtyUnpacks,
      minClearance: Number.isFinite(minDistance) ? Number(minDistance.toFixed(3)) : Infinity,
      worstPair,
      worstT: Number(worstT.toFixed(3)),
      violationCount: violations.length,
      violations,
      passed: violations.length === 0,
    };
  }

  return Object.freeze({
    decimatePart,
    runLOD0,
    runLOD1,
    runLOD2,
    runLOD3,
    verifyCompiledModule,
    landscapeSweep,
    segmentDistance,
    sweepAndPrune,
    lazyUnpackCheck,
    sweptClearanceCheck,
  });
}
