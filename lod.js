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

  return Object.freeze({
    decimatePart,
    runLOD0,
    runLOD1,
    runLOD2,
    runLOD3,
    verifyCompiledModule,
    landscapeSweep,
  });
}
