/**
 * compiler.js — C-style Submechanism Compiler & Dynamic Programming Linker
 *
 * Compiles reusable submechanisms (LBL source units with exported boundary ports)
 * into memoized CompiledObjects (`.o` equivalents) by condensing rigid (`fixed`)
 * subgraphs into single rigid bodies while preserving active DOF joints and
 * exported symbol tables.
 *
 * `linkModules` links multiple CompiledObject instances across their boundary
 * ports into a unified XPBD simulation spec + flattened LBL document.
 */

const COMPILER_VERSION = "0.1";

function hashString(str) {
  // Deterministic 32-bit FNV-1a hash for browser + Node without async crypto
  let h = 0x811c9dc5;
  for (let i = 0; i < str.length; i++) {
    h ^= str.charCodeAt(i);
    h = Math.imul(h, 0x01000193);
  }
  return (h >>> 0).toString(16).padStart(8, "0");
}

function roundVec(v, digits = 4) {
  const f = 10 ** digits;
  return v.map((n) => {
    const r = Math.round(n * f) / f;
    return r === 0 ? 0 : r;
  });
}

export function createMechanismCompiler({ THREE, connectors, partMap, pitch = 22 }) {
  const cache = new Map();
  const stats = {
    cacheHits: 0,
    cacheMisses: 0,
  };

  /**
   * Separate a part record into:
   *   - intrinsic: catalog ID, chirality flag, material class (HASHED)
   *   - instance:  world pose, color, label, step, UI metadata (EXCLUDED from hash)
   */
  function splitPartStruct(part) {
    const def = partMap.get(part.part);
    return {
      intrinsic: {
        part: part.part,
        kind: def?.kind || "part",
        isChiral: !!def?.isChiral,
        parity: part.parity ?? 1,
      },
      instance: {
        id: part.id,
        assemblyId: part.assemblyId,
        step: part.step ?? 0,
        color: part.color ?? def?.color ?? null,
        label: part.label ?? null,
        pose: part.pose || { position: [0, 0, 0], rotation: [0, 0, 0] },
      },
    };
  }

  /**
   * Transform-invariant canonical signature:
   * Hashes only IntrinsicSpec + relative poses in the anchor frame + topology + exports.
   * Translating, rotating, recoloring, or relabeling an identical module hits the same cache entry!
   */
  function canonicalSignature(sourceDoc) {
    const sortedParts = [...(sourceDoc.parts || [])]
      .sort((a, b) => a.id.localeCompare(b.id));

    const anchor = sortedParts[0];
    const anchorPos = anchor
      ? new THREE.Vector3(...(anchor.pose?.position || [0, 0, 0]))
      : new THREE.Vector3();
    const anchorQuat = anchor
      ? new THREE.Quaternion().setFromEuler(new THREE.Euler(...(anchor.pose?.rotation || [0, 0, 0]), "XYZ"))
      : new THREE.Quaternion();
    const invAnchorQuat = anchorQuat.clone().invert();

    const parts = sortedParts.map((p) => {
      const { intrinsic } = splitPartStruct(p);
      const pPos = new THREE.Vector3(...(p.pose?.position || [0, 0, 0]));
      const pQuat = new THREE.Quaternion().setFromEuler(
        new THREE.Euler(...(p.pose?.rotation || [0, 0, 0]), "XYZ"),
      );
      const relPos = pPos.sub(anchorPos).applyQuaternion(invAnchorQuat);
      const relQuat = invAnchorQuat.clone().multiply(pQuat);
      return {
        id: p.id,
        part: intrinsic.part,
        isChiral: intrinsic.isChiral,
        parity: intrinsic.isChiral ? intrinsic.parity : 1,
        relPos: roundVec([relPos.x, relPos.y, relPos.z]),
        relQuat: roundVec([relQuat.x, relQuat.y, relQuat.z, relQuat.w]),
      };
    });

    const connections = [...(sourceDoc.connections || [])]
      .map((c) => ({
        type: c.type,
        mobility: c.mobility,
        from: c.from,
        to: c.to,
      }))
      .sort((a, b) => JSON.stringify(a).localeCompare(JSON.stringify(b)));

    const exportsMap = {};
    for (const key of Object.keys(sourceDoc.exports || {}).sort()) {
      exportsMap[key] = sourceDoc.exports[key];
    }

    const payload = JSON.stringify({
      v: COMPILER_VERSION,
      parts,
      connections,
      exports: exportsMap,
    });
    return "obj-" + hashString(payload);
  }

  function partWorldPose(part) {
    const pos = new THREE.Vector3(...(part.pose?.position || [0, 0, 0])).multiplyScalar(pitch);
    const euler = new THREE.Euler(...(part.pose?.rotation || [0, 0, 0]), "XYZ");
    const quat = new THREE.Quaternion().setFromEuler(euler);
    return { pos, quat };
  }

  function compileModule(sourceDoc, options = {}) {
    if (!sourceDoc || !Array.isArray(sourceDoc.parts)) {
      throw new Error("compileModule requires a source document with a parts array.");
    }

    const signature = canonicalSignature(sourceDoc);
    if (!options.bypassCache && cache.has(signature)) {
      stats.cacheHits++;
      return cache.get(signature);
    }
    stats.cacheMisses++;

    const partsById = new Map();
    for (const part of sourceDoc.parts) {
      if (!part?.id || partsById.has(part.id)) {
        throw new Error("Submechanism part IDs must be unique and nonempty.");
      }
      if (!partMap.has(part.part)) {
        throw new Error("Unknown part in submechanism: " + String(part.part));
      }
      partsById.set(part.id, part);
    }

    const connections = sourceDoc.connections || [];
    if (connectors?.validateConnections) {
      connectors.validateConnections(connections, partsById);
    }

    // 1. Disjoint-set union over `mobility === "fixed"` connections
    const parent = new Map();
    for (const part of sourceDoc.parts) parent.set(part.id, part.id);
    const find = (id) => {
      let cur = id;
      while (parent.get(cur) !== cur) cur = parent.get(cur);
      let node = id;
      while (node !== cur) {
        const next = parent.get(node);
        parent.set(node, cur);
        node = next;
      }
      return cur;
    };
    const union = (a, b) => {
      const ra = find(a);
      const rb = find(b);
      if (ra !== rb) parent.set(rb, ra);
    };

    for (const link of connections) {
      if (link.mobility === "fixed") {
        union(link.from.partId, link.to.partId);
      }
    }

    // 2. Build condensed rigid groups
    const groupMembers = new Map();
    for (const part of sourceDoc.parts) {
      const root = find(part.id);
      if (!groupMembers.has(root)) groupMembers.set(root, []);
      groupMembers.get(root).push(part);
    }

    const partToGroup = new Map();
    const rigidGroups = [];
    let groupIdx = 0;

    for (const [, members] of groupMembers) {
      const groupId = "rg-" + groupIdx++;
      const anchor = members[0];
      const anchorPose = partWorldPose(anchor);
      const invAnchorQuat = anchorPose.quat.clone().invert();

      const memberEntries = members.map((m) => {
        partToGroup.set(m.id, groupId);
        const mPose = partWorldPose(m);
        const relPos = mPose.pos.clone().sub(anchorPose.pos).applyQuaternion(invAnchorQuat);
        const relQuat = invAnchorQuat.clone().multiply(mPose.quat);
        return {
          partId: m.id,
          part: m.part,
          relPos: [relPos.x, relPos.y, relPos.z],
          relQuat: [relQuat.x, relQuat.y, relQuat.z, relQuat.w],
        };
      });

      rigidGroups.push({
        id: groupId,
        anchorPartId: anchor.id,
        originPos: [anchorPose.pos.x, anchorPose.pos.y, anchorPose.pos.z],
        originQuat: [anchorPose.quat.x, anchorPose.quat.y, anchorPose.quat.z, anchorPose.quat.w],
        members: memberEntries,
        partIds: members.map((m) => m.id),
      });
    }

    const groupById = new Map(rigidGroups.map((g) => [g.id, g]));

    function portRelativeToGroup(partId, portName) {
      const part = partsById.get(partId);
      const def = partMap.get(part.part);
      const portDef = connectors.getPortDefinition(def, portName);
      if (!portDef) {
        throw new Error(`Unknown port ${portName} on part ${partId} (${part.part}).`);
      }
      const groupId = partToGroup.get(partId);
      const group = groupById.get(groupId);
      const pPose = partWorldPose(part);
      const gOrigin = new THREE.Vector3(...group.originPos);
      const gInvQuat = new THREE.Quaternion(...group.originQuat).invert();

      const worldPortPos = new THREE.Vector3(...portDef.localPos)
        .applyQuaternion(pPose.quat)
        .add(pPose.pos);
      const worldPortAxis = new THREE.Vector3(...portDef.localAxis)
        .applyQuaternion(pPose.quat)
        .normalize();

      const localPos = worldPortPos.sub(gOrigin).applyQuaternion(gInvQuat);
      const localAxis = worldPortAxis.applyQuaternion(gInvQuat).normalize();

      return {
        groupId,
        partId,
        portName,
        kind: portDef.kind,
        teeth: portDef.teeth || 0,
        localPos: [localPos.x, localPos.y, localPos.z],
        localAxis: [localAxis.x, localAxis.y, localAxis.z],
      };
    }

    // 3. Emit active (non-fixed) internal joints between condensed rigid groups
    const internalJoints = [];
    for (const link of connections) {
      if (link.mobility === "fixed") continue;
      const fromInfo = portRelativeToGroup(link.from.partId, link.from.port);
      const toInfo = portRelativeToGroup(link.to.partId, link.to.port);
      if (fromInfo.groupId === toInfo.groupId) continue;

      internalJoints.push({
        id: link.id,
        type: link.type,
        mobility: link.mobility,
        fromGroupId: fromInfo.groupId,
        toGroupId: toInfo.groupId,
        localPosA: fromInfo.localPos,
        localAxisA: fromInfo.localAxis,
        localPosB: toInfo.localPos,
        localAxisB: toInfo.localAxis,
      });
    }

    // 4. Build exported symbol table (boundary ports)
    const exportedPorts = {};
    for (const [symbol, ref] of Object.entries(sourceDoc.exports || {})) {
      if (!ref || !partsById.has(ref.partId)) {
        throw new Error(`Export symbol "${symbol}" refers to missing part "${ref?.partId}".`);
      }
      exportedPorts[symbol] = portRelativeToGroup(ref.partId, ref.port);
    }

    const rawParts = sourceDoc.parts.length;
    const condensedBodies = rigidGroups.length;
    const isClosedLoop = internalJoints.length >= condensedBodies && condensedBodies > 1;

    const compiledObject = Object.freeze({
      signature,
      compilerVersion: COMPILER_VERSION,
      name: sourceDoc.assembly?.name || sourceDoc.name || "Submechanism",
      source: structuredClone(sourceDoc),
      rigidGroups,
      internalJoints,
      exportedPorts,
      partToGroup: Object.fromEntries(partToGroup),
      metrics: {
        rawParts,
        condensedBodies,
        activeJoints: internalJoints.length,
        compressionRatio: condensedBodies > 0 ? Number((rawParts / condensedBodies).toFixed(2)) : 1,
        isClosedLoop,
      },
    });

    if (!options.bypassCache) {
      cache.set(signature, compiledObject);
    }
    return compiledObject;
  }

  function linkModules({ name = "Linked Assembly", instances = [], links = [], ground = null }) {
    if (!Array.isArray(instances) || instances.length === 0) {
      throw new Error("linkModules requires at least one compiled module instance.");
    }

    const instanceById = new Map();
    for (const inst of instances) {
      if (!inst?.id || instanceById.has(inst.id)) {
        throw new Error("Linked module instance IDs must be unique and nonempty.");
      }
      if (!inst.object?.rigidGroups || !inst.object?.exportedPorts) {
        throw new Error(`Instance "${inst.id}" does not contain a valid CompiledObject.`);
      }
      instanceById.set(inst.id, inst);
    }

    // Transform helper for placing each module instance in world space
    function instanceTransform(inst) {
      const pos = new THREE.Vector3(...(inst.pose?.position || [0, 0, 0])).multiplyScalar(pitch);
      const euler = new THREE.Euler(...(inst.pose?.rotation || [0, 0, 0]), "XYZ");
      const quat = new THREE.Quaternion().setFromEuler(euler);
      const mirror = inst.mirror || [1, 1, 1];
      return { pos, quat, mirror };
    }

    function applyMirror(vec, mirror) {
      return new THREE.Vector3(vec.x * mirror[0], vec.y * mirror[1], vec.z * mirror[2]);
    }

    // 1. Collect all bodies and internal joints from compiled modules
    const allBodies = [];
    const bodyMap = new Map();
    const allConstraints = [];
    const flattenedParts = [];
    const flattenedConnections = [];
    let stepOffset = 0;

    for (const inst of instances) {
      const obj = inst.object;
      const xf = instanceTransform(inst);

      for (const group of obj.rigidGroups) {
        const bodyId = `${inst.id}::${group.id}`;
        const localOrigin = applyMirror(new THREE.Vector3(...group.originPos), xf.mirror);
        const worldPos = localOrigin.applyQuaternion(xf.quat).add(xf.pos);
        const worldQuat = xf.quat.clone().multiply(new THREE.Quaternion(...group.originQuat));

        const bodySpec = {
          id: bodyId,
          instanceId: inst.id,
          groupId: group.id,
          partIds: group.partIds.map((pid) => `${inst.id}/${pid}`),
          pos: [worldPos.x, worldPos.y, worldPos.z],
          quat: [worldQuat.x, worldQuat.y, worldQuat.z, worldQuat.w],
          fixed: ground?.instanceId === inst.id &&
            (ground.groupId ? ground.groupId === group.id : group.partIds.includes(ground.partId)),
        };
        allBodies.push(bodySpec);
        bodyMap.set(bodyId, bodySpec);
      }

      for (const joint of obj.internalJoints) {
        const localPosA = applyMirror(new THREE.Vector3(...joint.localPosA), xf.mirror);
        const localPosB = applyMirror(new THREE.Vector3(...joint.localPosB), xf.mirror);
        allConstraints.push({
          id: `${inst.id}::${joint.id}`,
          type: joint.mobility === "revolute" ? "hinge" : "pin",
          mobility: joint.mobility,
          bodyA: `${inst.id}::${joint.fromGroupId}`,
          bodyB: `${inst.id}::${joint.toGroupId}`,
          localPosA: [localPosA.x, localPosA.y, localPosA.z],
          localAxisA: joint.localAxisA,
          localPosB: [localPosB.x, localPosB.y, localPosB.z],
          localAxisB: joint.localAxisB,
        });
      }

      // Flatten source parts & connections into LBL document for workbench rendering
      const maxStep = Math.max(0, ...(obj.source.parts || []).map((p) => p.step || 0));
      for (const p of obj.source.parts || []) {
        const pPos = applyMirror(
          new THREE.Vector3(...(p.pose?.position || [0, 0, 0])).multiplyScalar(pitch),
          xf.mirror,
        );
        const worldPartPos = pPos.applyQuaternion(xf.quat).add(xf.pos).divideScalar(pitch);
        const pQuat = xf.quat.clone().multiply(
          new THREE.Quaternion().setFromEuler(new THREE.Euler(...(p.pose?.rotation || [0, 0, 0]), "XYZ")),
        );
        const worldEuler = new THREE.Euler().setFromQuaternion(pQuat, "XYZ");
        flattenedParts.push({
          id: `${inst.id}/${p.id}`,
          part: p.part,
          assemblyId: "main",
          step: (p.step || 0) + stepOffset,
          pose: {
            position: [worldPartPos.x, worldPartPos.y, worldPartPos.z],
            rotation: [worldEuler.x, worldEuler.y, worldEuler.z],
          },
        });
      }
      for (const c of obj.source.connections || []) {
        flattenedConnections.push({
          ...structuredClone(c),
          id: `${inst.id}::${c.id}`,
          from: { ...c.from, partId: `${inst.id}/${c.from.partId}` },
          to: { ...c.to, partId: `${inst.id}/${c.to.partId}` },
        });
      }
      stepOffset += maxStep + 1;
    }

    // 2. Link boundary symbols across module instances
    for (const link of links) {
      const fromInst = instanceById.get(link?.from?.instanceId);
      const toInst = instanceById.get(link?.to?.instanceId);
      if (!fromInst || !toInst) {
        throw new Error(`Linker error: unknown module instance in link "${link?.id}".`);
      }

      const fromSym = fromInst.object.exportedPorts[link.from.port];
      const toSym = toInst.object.exportedPorts[link.to.port];
      if (!fromSym) {
        throw new Error(`Unresolved exported port "${link.from.port}" on module "${fromInst.id}".`);
      }
      if (!toSym) {
        throw new Error(`Unresolved exported port "${link.to.port}" on module "${toInst.id}".`);
      }

      if (connectors?.arePortsCompatible && !connectors.arePortsCompatible(fromSym, toSym, link.type, link.mobility)) {
        throw new Error(
          `Linker type mismatch on "${link.id}": cannot connect ${fromSym.kind} to ${toSym.kind} via ${link.type} (${link.mobility}).`,
        );
      }

      const fromXf = instanceTransform(fromInst);
      const toXf = instanceTransform(toInst);
      const localPosA = applyMirror(new THREE.Vector3(...fromSym.localPos), fromXf.mirror);
      const localPosB = applyMirror(new THREE.Vector3(...toSym.localPos), toXf.mirror);

      allConstraints.push({
        id: link.id,
        type: link.mobility === "fixed" ? "weld" : link.mobility === "rolling" ? "roll" : "hinge",
        mobility: link.mobility,
        bodyA: `${fromInst.id}::${fromSym.groupId}`,
        bodyB: `${toInst.id}::${toSym.groupId}`,
        localPosA: [localPosA.x, localPosA.y, localPosA.z],
        localAxisA: fromSym.localAxis,
        localPosB: [localPosB.x, localPosB.y, localPosB.z],
        localAxisB: toSym.localAxis,
      });

      flattenedConnections.push({
        id: link.id,
        type: link.type,
        from: { partId: `${fromInst.id}/${fromSym.partId}`, port: fromSym.portName },
        to: { partId: `${toInst.id}/${toSym.partId}`, port: toSym.portName },
        mobility: link.mobility,
      });
    }

    const stepIndices = [...new Set(flattenedParts.map((p) => p.step))].sort((a, b) => a - b);
    const flattenedDocument = {
      language: "frontier.lego.build",
      version: "0.1",
      assembly: { id: "main", name, coordinateUnit: "stud" },
      parts: flattenedParts,
      connections: flattenedConnections,
      steps: stepIndices.map((index) => ({
        id: "step-" + (index + 1),
        index,
        adds: flattenedParts.filter((p) => p.step === index).map((p) => p.id),
      })),
    };

    return Object.freeze({
      name,
      worldSpec: {
        bodies: allBodies,
        constraints: allConstraints,
      },
      flattenedDocument,
      stats: {
        moduleCount: instances.length,
        cacheHits: stats.cacheHits,
        cacheMisses: stats.cacheMisses,
        rawParts: flattenedParts.length,
        condensedBodies: allBodies.length,
        linkedConstraints: allConstraints.length,
        boundaryLinks: links.length,
      },
    });
  }

  /**
   * make-style incremental Build DAG:
   *   rule(target, prerequisites, recipe)
   *   build(target) -> rebuilds only dirty targets whose prerequisites changed
   *   invalidate(target) -> marks target and all downstream dependents dirty
   */
  function createBuildGraph() {
    const rules = new Map();
    const artifacts = new Map();
    const dirty = new Set();
    const buildStats = { rebuilt: 0, skipped: 0 };

    function rule(target, prerequisites = [], recipe) {
      if (typeof target !== "string" || !target) {
        throw new Error("Build target name must be a nonempty string.");
      }
      if (typeof recipe !== "function") {
        throw new Error(`Build rule "${target}" must provide a recipe function.`);
      }
      rules.set(target, { target, prerequisites: [...prerequisites], recipe });
      dirty.add(target);
      // Mark any existing downstream dependents dirty
      invalidate(target);
    }

    function invalidate(target) {
      const queue = [target];
      const visited = new Set();
      while (queue.length > 0) {
        const current = queue.shift();
        if (visited.has(current)) continue;
        visited.add(current);
        dirty.add(current);
        for (const [name, r] of rules.entries()) {
          if (r.prerequisites.includes(current)) {
            queue.push(name);
          }
        }
      }
    }

    function build(target, visiting = new Set()) {
      const r = rules.get(target);
      if (!r) {
        throw new Error(`No build rule defined for target "${target}".`);
      }
      if (visiting.has(target)) {
        throw new Error(`Cyclic dependency detected in build graph at target "${target}".`);
      }

      visiting.add(target);
      const depResults = {};
      for (const pre of r.prerequisites) {
        depResults[pre] = build(pre, visiting);
      }
      visiting.delete(target);

      if (!dirty.has(target) && artifacts.has(target)) {
        buildStats.skipped++;
        return artifacts.get(target);
      }

      const output = r.recipe(depResults, { target, prerequisites: r.prerequisites });
      artifacts.set(target, output);
      dirty.delete(target);
      buildStats.rebuilt++;
      return output;
    }

    function getBuildStats() {
      return {
        ...buildStats,
        targets: rules.size,
        dirtyCount: dirty.size,
      };
    }

    return Object.freeze({ rule, invalidate, build, getBuildStats });
  }

  function getStats() {
    return { ...stats, cachedObjects: cache.size };
  }

  function clearCache() {
    cache.clear();
    stats.cacheHits = 0;
    stats.cacheMisses = 0;
  }

  return Object.freeze({
    splitPartStruct,
    canonicalSignature,
    compileModule,
    linkModules,
    createBuildGraph,
    getStats,
    clearCache,
  });
}
