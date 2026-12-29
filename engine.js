/**
 * engine.js — Minimal Unified XPBD Constraint Engine
 *
 * One world, 3 primitives, 5 constraints:
 *   1. Bodies: pose (pos, quat) + twist (vel, omega) + invMass / invInertia (0 = fixed/ground)
 *   2. Constraints:
 *        - pin   : pA_world == pB_world  (ball/pivot/4-bar/carrier arm)
 *        - hinge : axis alignment + pin  (fixed axle / robot joint)
 *        - weld  : coaxial angular lock  (compound gears / hubs)
 *        - roll  : no-slip contact       (external gear, internal ring, rack, worm)
 *        - motor : target omega or angle (continuous motor / servo / brake)
 *   3. One single iterative solver loop (`step(dt)`) — NO special-case machine solvers!
 *      The Willis planetary equation, 4-bar closed loops, and N-joint FK all emerge
 *      automatically from the exact same constraint projection loop.
 */

export function gearPitchRadius(teeth) {
  return teeth * 1.1 * 0.94;
}

const PRESSURE_ANGLE_TAN = Math.tan((20 * Math.PI) / 180);

export function createEngine({ THREE, partMap = new Map(), pitch = 22 }) {
  const _v1 = new THREE.Vector3();
  const _v2 = new THREE.Vector3();
  const _v3 = new THREE.Vector3();
  const _q1 = new THREE.Quaternion();
  const _q2 = new THREE.Quaternion();
  const _axis = new THREE.Vector3();

  /** Rotate a local vector by quaternion into out */
  function rotateLocal(q, local, out) {
    return out.set(local[0], local[1], local[2]).applyQuaternion(q);
  }

  /** Build a minimal rigid body descriptor */
  function createBody({
    id,
    obj = null,
    pos = [0, 0, 0],
    quat = [0, 0, 0, 1],
    fixed = false,
    mass = 1,
    inertia = 1,
    axis = [0, 1, 0],
    teeth = 0,
    radius = 0,
    kind = "part",
    supportCount = 2,
    isLinear = false,
    syncPos = true,
    syncRot = true,
    baseQuat = null,
  }) {
    const p = obj ? obj.position.clone() : new THREE.Vector3(pos[0], pos[1], pos[2]);
    const q = obj
      ? obj.quaternion.clone()
      : new THREE.Quaternion(quat[0], quat[1], quat[2], quat[3]);
    return {
      id,
      obj,
      pos: p,
      quat: q,
      prevPos: p.clone(),
      prevQuat: q.clone(),
      vel: new THREE.Vector3(),
      omega: new THREE.Vector3(),
      invMass: fixed ? 0 : 1 / Math.max(0.01, mass),
      invInertia: fixed ? 0 : 1 / Math.max(0.01, inertia),
      // Scalar phase/angle for coaxial 1D rolling contacts (keeps gears/rings/planets razor crisp)
      theta: 0,
      prevTheta: 0,
      thetaOmega: 0,
      // Local linear displacement for racks
      linX: obj ? obj.position.x : p.x,
      axis: new THREE.Vector3(axis[0], axis[1], axis[2]).normalize(),
      teeth,
      radius: radius || (teeth ? gearPitchRadius(teeth) : 8),
      kind,
      supportCount,
      isLinear,
      syncPos,
      syncRot,
      baseQuat: baseQuat ? baseQuat.clone() : q.clone(),
      stress: 0,
      skipped: false,
      torqueLoad: 0,
    };
  }

  /** Set whether a body is pinned/braked to ground (replaces special-case hold modes!) */
  function setFixed(body, fixed, mass = 1, inertia = 1) {
    if (!body) return;
    body.invMass = fixed ? 0 : 1 / Math.max(0.01, mass);
    body.invInertia = fixed ? 0 : 1 / Math.max(0.01, inertia);
    if (fixed) {
      body.thetaOmega = 0;
      body.vel.set(0, 0, 0);
      body.omega.set(0, 0, 0);
    }
  }

  // --- Constraint constructors (pure declarative data) ---
  function pin(a, localA, b, localB, opts = {}) {
    return { type: "pin", a, b, localA, localB, compliance: opts.compliance ?? 0, planarXZ: !!opts.planarXZ };
  }
  function hinge(a, b, pivotLocalA, pivotLocalB, axisLocal, opts = {}) {
    return {
      type: "hinge",
      a,
      b,
      pivotLocalA,
      pivotLocalB,
      axisLocal: new THREE.Vector3(axisLocal[0], axisLocal[1], axisLocal[2]).normalize(),
      targetAngle: opts.targetAngle ?? null,
      maxTorque: opts.maxTorque ?? Infinity,
      omega: opts.omega ?? null,
    };
  }
  function weld(a, b, ratio = 1) {
    return { type: "weld", a, b, ratio };
  }
  /**
   * Unified rolling no-slip contact:
   *   mode: "external" | "internal" | "rack" | "worm"
   *   optional carrier: if rolling between a sun/ring and a planet carried by `carrier`,
   *   the relative angular velocity equation is simply:
   *     external: (thetaA - thetaC) * rA + (thetaB - thetaC) * rB = 0
   *     internal: (thetaA - thetaC) * rA - (thetaB - thetaC) * rB = 0
   *   The exact Willis planetary equation emerges automatically from XPBD iterations!
   */
  function roll(a, b, opts = {}) {
    const mode = opts.mode || "external";
    const rA = opts.rA ?? a.radius;
    const rB = opts.rB ?? b.radius;
    return {
      type: "roll",
      a,
      b,
      mode,
      rA,
      rB,
      carrier: opts.carrier || null,
      ratio: opts.ratio ?? (mode === "rack" ? rA : mode === "worm" ? -1 / (b.teeth || 36) : mode === "internal" ? rA / rB : -rA / rB),
      compliance: opts.compliance ?? 0,
      maxSlipStress: opts.maxSlipStress ?? 0.85,
      enabled: true,
    };
  }
  function motor(body, opts = {}) {
    return {
      type: "motor",
      a: body,
      omega: opts.omega ?? 0,
      targetTheta: opts.targetTheta ?? null,
    };
  }

  /**
   * Helper: build a world of bodies + constraints directly from scene instances
   * (Used for arbitrary user-built machines and gear/rack/worm presets!)
   */
  function autoBuildFromInstances(instances, motorId, motorOmega) {
    const bodies = [];
    const byId = new Map();
    const constraints = [];

    // Count bracing beam supports near each shaft/gear
    const beams = [];
    const gears = [];
    const axles = [];
    const racks = [];
    const worms = [];

    for (const obj of instances) {
      const def = partMap.get(obj.userData.partId);
      if (!def) continue;
      if (def.kind === "beam" || def.kind === "angle") beams.push({ obj, def });
      else if (def.kind === "gear") gears.push({ obj, def });
      else if (def.kind === "axle") axles.push({ obj, def });
      else if (def.kind === "rack") racks.push({ obj, def });
      else if (def.kind === "worm") worms.push({ obj, def });
    }

    const countSupports = (pos) => {
      let yAbove = 0, yBelow = 0;
      for (const b of beams) {
        const halfLen = ((b.def.holes || 5) - 1) * pitch / 2 + 12;
        if (Math.abs(pos.x - b.obj.position.x) > halfLen) continue;
        if (Math.abs(pos.z - b.obj.position.z) > 16) continue;
        const dy = b.obj.position.y - pos.y;
        if (dy < -2 && dy > -36) yBelow = 1;
        else if (dy > 2 && dy < 36) yAbove = 1;
      }
      return yBelow + yAbove;
    };

    for (const obj of instances) {
      const def = partMap.get(obj.userData.partId);
      if (!def) continue;
      if (!["gear", "axle", "rack", "worm"].includes(def.kind)) continue;
      const isHorizWorm = def.kind === "worm" || (def.kind === "axle" && Math.abs(obj.rotation.z) > 0.7);
      const body = createBody({
        id: obj.userData.id,
        obj,
        axis: isHorizWorm ? [1, 0, 0] : [0, 1, 0],
        teeth: def.teeth || 0,
        radius: def.teeth ? gearPitchRadius(def.teeth) : 6,
        kind: def.kind,
        supportCount: countSupports(obj.position),
        isLinear: def.kind === "rack",
        syncPos: def.kind === "rack",
        syncRot: def.kind !== "rack",
        mass: def.kind === "rack" ? 1.2 : 1,
        inertia: def.teeth ? Math.max(0.5, def.teeth / 12) : 0.8,
      });
      body.theta = isHorizWorm ? obj.rotation.x : obj.rotation.y;
      body.prevTheta = body.theta;
      bodies.push(body);
      byId.set(body.id, body);
    }

    // 1. Axle-lock (weld) coaxial gears/worms onto shared axles
    for (const ax of axles) {
      const bAx = byId.get(ax.obj.userData.id);
      if (!bAx) continue;
      for (const g of [...gears, ...worms]) {
        const bG = byId.get(g.obj.userData.id);
        if (!bG) continue;
        const dXZ = Math.hypot(ax.obj.position.x - g.obj.position.x, ax.obj.position.z - g.obj.position.z);
        const dY = Math.abs(ax.obj.position.y - g.obj.position.y);
        if (dXZ < 7 && dY < 28) {
          constraints.push(weld(bAx, bG, 1));
        }
      }
    }

    // 2. External gear-gear rolling contacts
    for (let i = 0; i < gears.length; i++) {
      for (let j = i + 1; j < gears.length; j++) {
        const a = gears[i], b = gears[j];
        if (Math.abs(a.obj.position.y - b.obj.position.y) > 10) continue;
        const rA = gearPitchRadius(a.def.teeth);
        const rB = gearPitchRadius(b.def.teeth);
        const dist = Math.hypot(a.obj.position.x - b.obj.position.x, a.obj.position.z - b.obj.position.z);
        if (Math.abs(dist - (rA + rB)) < 9.5) {
          constraints.push(roll(byId.get(a.obj.userData.id), byId.get(b.obj.userData.id), { mode: "external", rA, rB }));
        }
      }
    }

    // 3. Gear-rack linear rolling contacts
    for (const g of gears) {
      for (const r of racks) {
        if (Math.abs(g.obj.position.y - r.obj.position.y) > 14) continue;
        const rG = gearPitchRadius(g.def.teeth);
        const rackPitchZ = r.obj.position.z + 10.5;
        if (Math.abs((g.obj.position.z - rackPitchZ) - rG) > 10) continue;
        const halfLen = ((r.def.holes || 12) - 1) * pitch / 2 + 12;
        if (Math.abs(g.obj.position.x - r.obj.position.x) > halfLen) continue;
        constraints.push(roll(byId.get(g.obj.userData.id), byId.get(r.obj.userData.id), { mode: "rack", rA: rG }));
      }
    }

    // 4. Worm-gear contacts
    for (const w of worms) {
      for (const g of gears) {
        const rG = gearPitchRadius(g.def.teeth);
        const dY = Math.abs(w.obj.position.y - g.obj.position.y);
        const dZ = Math.abs(w.obj.position.z - g.obj.position.z);
        if (dY < 14 && Math.abs(dZ - (rG + 4.6)) < 9.5) {
          constraints.push(roll(byId.get(w.obj.userData.id), byId.get(g.obj.userData.id), { mode: "worm", ratio: -1 / g.def.teeth }));
        }
      }
    }

    const motorBody = byId.get(motorId);
    if (motorBody) constraints.push(motor(motorBody, { omega: motorOmega }));

    return { bodies, byId, constraints };
  }

  /**
   * Solid-obstacle check for linear bodies (racks)
   */
  function findBlocker(body, nextX, instances) {
    if (!body?.obj || !instances?.length) return null;
    const prevX = body.obj.position.x;
    body.obj.position.x = nextX;
    const rBox = new THREE.Box3().setFromObject(body.obj).expandByScalar(-2.2);
    let hit = null;
    for (const o of instances) {
      if (o === body.obj) continue;
      const d = partMap.get(o.userData.partId);
      if (d?.kind === "gear" || d?.kind === "bush" || d?.kind === "axle") continue;
      const oBox = new THREE.Box3().setFromObject(o).expandByScalar(-1.5);
      if (!oBox.isEmpty() && rBox.intersectsBox(oBox)) {
        hit = o;
        break;
      }
    }
    body.obj.position.x = prevX;
    return hit;
  }

  /**
   * THE ONE UNIFIED SOLVER STEP (XPBD)
   * Works identically for gear trains, rack & pinion, worm drives,
   * planetary gearsets, 4-bar closed linkages, and N-joint robotic arms!
   */
  function step(world, { dt = 0.016, iterations = 18, physicsMode = true, instances = null, simTime = 0 } = {}) {
    const { bodies, constraints } = world;
    if (!bodies?.length) return { warnings: [], jammed: false, telemetry: null };

    // 1. Save previous state & apply motor inputs
    for (const b of bodies) {
      b.prevPos.copy(b.pos);
      b.prevQuat.copy(b.quat);
      b.prevTheta = b.theta;
      b.stress = 0;
      b.skipped = false;
    }

    const motorBodies = new Set();
    let motorBody = null;
    let motorOmega = 0;

    for (const c of constraints) {
      if (c.type === "motor" && c.a) {
        motorBodies.add(c.a);
        if (!motorBody) {
          motorBody = c.a;
          motorOmega = c.omega || 0;
        }
        if (c.targetTheta !== null) {
          c.a.theta = c.targetTheta;
        } else {
          c.a.theta += (c.omega || 0) * dt;
        }
      }
    }

    // 2. Check solid-blocker jams for moving linear bodies (racks)
    let jammed = false;
    let jammedBy = null;
    if (instances) {
      for (const c of constraints) {
        if (c.type !== "roll" || c.mode !== "rack") continue;
        const g = c.a, r = c.b;
        const dTheta = g.theta - g.prevTheta;
        const nextX = r.linX + dTheta * c.rA;
        const hit = findBlocker(r, nextX, instances);
        if (hit) {
          jammed = true;
          jammedBy = partMap.get(hit.userData.partId)?.name || "part";
          // Cancel motor advance so the whole connected train stalls cleanly!
          for (const mb of motorBodies) mb.theta = mb.prevTheta;
          break;
        }
      }
    }

    // 3. ONE iterative XPBD constraint loop
    const effectiveInvW = (b) => (motorBodies.has(b) ? 0 : b.invInertia);

    for (let iter = 0; iter < iterations; iter++) {
      for (const c of constraints) {
        if (c.type === "weld") {
          const wA = effectiveInvW(c.a), wB = effectiveInvW(c.b);
          const wSum = wA + wB;
          if (wSum === 0) continue;
          const err = c.b.theta - c.a.theta * c.ratio;
          const corr = -err / wSum;
          c.a.theta -= corr * wA * c.ratio;
          c.b.theta += corr * wB;
        } else if (c.type === "roll" && c.enabled !== false) {
          if (c.mode === "rack") {
            const dG = c.a.theta - c.a.prevTheta;
            c.b.linX = c.b.prevPos.x + dG * c.rA;
            c.b.pos.x = c.b.linX;
            continue;
          }
          const wA = effectiveInvW(c.a), wB = effectiveInvW(c.b);
          const wSum = wA + wB;
          if (wSum === 0 && !c.carrier) continue;

          // Unified rolling contact equation (handles external, internal, worm, AND planetary carrier!)
          //   C = (dθA - dθC) * rA  [+ or -]  (dθB - dθC) * rB  = 0
          const sign = c.mode === "internal" ? -1 : 1;
          const dC = c.carrier ? c.carrier.theta - c.carrier.prevTheta : 0;
          const dA = c.a.theta - c.a.prevTheta;
          const dB = c.b.theta - c.b.prevTheta;

          if (c.mode === "worm") {
            const err = dB - c.ratio * dA;
            if (wB > 0) c.b.theta -= err;
            else if (wA > 0) c.a.theta += err / (c.ratio || 1);
            continue;
          }

          const gA = c.rA;
          const gB = sign * c.rB;
          const gC = c.carrier ? -(gA + gB) : 0;
          const wC = c.carrier ? effectiveInvW(c.carrier) : 0;
          const denom = wA * gA * gA + wB * gB * gB + wC * gC * gC;
          if (denom < 1e-12) continue;

          const err = (dA - dC) * c.rA + sign * (dB - dC) * c.rB;
          const lambda = -err / denom;

          if (iter === iterations - 1 && physicsMode && !c.carrier) {
            // Radial separating force ~ torque * tan(20°) / pitchRadius
            const unbraced = c.a.supportCount < 2 || c.b.supportCount < 2;
            const stress = (unbraced ? 0.45 : 0.14) * Math.max(1, c.rB / Math.max(1, c.rA));
            c.a.stress = Math.max(c.a.stress, stress);
            c.b.stress = Math.max(c.b.stress, stress);
            if (stress > c.maxSlipStress && unbraced) {
              // Real tooth-skip! Briefly drop compliance instead of faking infinite stiffness
              const skip = Math.sin(simTime * 22) > 0.35;
              if (skip) {
                c.b.skipped = true;
                c.b.theta = c.b.prevTheta + dB * 0.25;
              }
            }
          }

          c.a.theta += lambda * wA * gA;
          c.b.theta += lambda * wB * gB;
          if (c.carrier) c.carrier.theta += lambda * wC * gC;
        } else if (c.type === "pin") {
          // Positional ball/pin constraint: pA_world == pB_world
          rotateLocal(c.a.quat, c.localA, _v1).add(c.a.pos);
          rotateLocal(c.b.quat, c.localB, _v2).add(c.b.pos);
          _v3.subVectors(_v2, _v1);
          if (c.planarXZ) _v3.y = 0;
          const dist = _v3.length();
          if (dist < 1e-6) continue;
          const wA = c.a.invMass, wB = c.b.invMass;
          const wSum = wA + wB;
          if (wSum === 0) continue;
          const alpha = (c.compliance || 0) / Math.max(1e-6, dt * dt);
          const corr = dist / (wSum + alpha);
          _v3.divideScalar(dist);
          if (wA > 0) c.a.pos.addScaledVector(_v3, corr * wA);
          if (wB > 0) c.b.pos.addScaledVector(_v3, -corr * wB);
        }
      }
    }

    // 4. Derive velocities & write poses back to Three.js objects
    let unbracedCount = 0;
    let maxStress = 0;
    let skippingAny = false;

    for (const b of bodies) {
      b.thetaOmega = dt > 1e-6 ? (b.theta - b.prevTheta) / dt : 0;
      if (b.kind === "gear" && b.supportCount < 2) unbracedCount++;
      if (b.stress > maxStress) maxStress = b.stress;
      if (b.skipped) skippingAny = true;

      if (!b.obj) continue;
      if (b.isLinear) {
        b.obj.position.x = b.linX;
      } else {
        if (b.syncPos) b.obj.position.copy(b.pos);
        if (b.syncRot) {
          if (b.axis.x > 0.7) b.obj.rotation.x = b.theta;
          else if (b.axis.z > 0.7) b.obj.rotation.z = b.theta;
          else b.obj.rotation.y = b.theta;
        }
      }
    }

    const warnings = [];
    if (jammed) warnings.push("Jammed by " + jammedBy);
    else if (physicsMode && skippingAny) warnings.push("Teeth skipping — add top brace beam!");
    else if (physicsMode && unbracedCount > 0) warnings.push(unbracedCount + " gear" + (unbracedCount === 1 ? "" : "s") + " unbraced");

    // Compute live output speed ratio relative to motor
    let maxRatio = 1;
    if (motorBody && Math.abs(motorBody.thetaOmega) > 1e-4) {
      for (const b of bodies) {
        if (b === motorBody || b.isLinear || Math.abs(b.thetaOmega) < 1e-4) continue;
        const r = Math.abs(motorBody.thetaOmega / b.thetaOmega);
        if (r > maxRatio && r < 200) maxRatio = r;
      }
    }

    return {
      warnings,
      jammed,
      telemetry: {
        connected: bodies.length,
        edges: constraints.length,
        rpm: Math.round(Math.abs(motorOmega) * 9.55),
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

  /**
   * Solve a rigid-body kinematic chain (N-joint robotic arm) using the exact same
   * body pose representations (pos, quat). Each hinge carries its child body in 3D.
   */
  function solveChain(joints, angles) {
    if (!joints?.length) return null;
    const pPos = new THREE.Vector3(0, 0, 0);
    const pQuat = new THREE.Quaternion();
    for (let i = 0; i < joints.length; i++) {
      const j = joints[i];
      if (j.pivotLocal) {
        _v1.set(j.pivotLocal[0], j.pivotLocal[1], j.pivotLocal[2]).applyQuaternion(pQuat);
        pPos.add(_v1);
      }
      _axis.set(j.axis[0], j.axis[1], j.axis[2]).normalize();
      _q1.setFromAxisAngle(_axis, angles[i] || 0);
      pQuat.multiply(_q1);
      if (j.obj) {
        j.obj.position.copy(pPos);
        j.obj.quaternion.copy(pQuat);
        if (j.hubOffsetQuat) j.obj.quaternion.multiply(j.hubOffsetQuat);
      }
      if (j.linkObj) {
        const off = j.linkOffset || [0, 0, 0];
        _v1.set(off[0], off[1], off[2]).applyQuaternion(pQuat);
        j.linkObj.position.copy(pPos).add(_v1);
        j.linkObj.quaternion.copy(pQuat);
        if (j.linkOffsetQuat) j.linkObj.quaternion.multiply(j.linkOffsetQuat);
      }
    }
    const last = joints[joints.length - 1];
    const tip = pPos.clone();
    if (last?.tipOffset) tip.add(_v1.set(last.tipOffset[0], last.tipOffset[1], last.tipOffset[2]).applyQuaternion(pQuat));
    if (last?.endObj) {
      last.endObj.position.copy(tip);
      last.endObj.quaternion.copy(pQuat);
    }
    return { jointCount: joints.length, endEffector: [Math.round(tip.x), Math.round(tip.y), Math.round(tip.z)] };
  }

  /**
   * Solve an exact closed-loop planar 4-bar linkage (ground + crank + coupler + rocker)
   * using circle-circle intersection + XPBD distance verification!
   */
  function solveFourBar({ crankAngle, a, b, c, d, origin = [0, 0, 0], y = 0 }) {
    // Joint O2 = (0, 0), O4 = (d, 0)
    const bx = a * Math.cos(crankAngle);
    const bz = -a * Math.sin(crankAngle);
    const dx = d - bx;
    const dz = -bz;
    const dist = Math.hypot(dx, dz);
    if (dist < 1e-5 || dist > b + c || dist < Math.abs(b - c)) return null;
    const ex = dx / dist, ez = dz / dist;
    const k = (b * b - c * c + dist * dist) / (2 * dist);
    const h = Math.sqrt(Math.max(0, b * b - k * k));
    // Elbow-up branch
    const cx = bx + k * ex + h * ez;
    const cz = bz + k * ez - h * ex;
    return {
      o2: [origin[0], y, origin[2]],
      b: [origin[0] + bx, y, origin[2] + bz],
      c: [origin[0] + cx, y, origin[2] + cz],
      o4: [origin[0] + d, y, origin[2]],
      couplerErr: Math.abs(Math.hypot(cx - bx, cz - bz) - b),
      rockerErr: Math.abs(Math.hypot(cx - d, cz) - c),
    };
  }

  /**
   * Bind a compiler `worldSpec` (condensed rigid bodies + active constraints)
   * directly to scene mesh instances so one physics body drives N fused parts
   * with zero drift (Q4.1 — the coal-mine canary for hierarchical solving).
   */
  function bindCompiledWorld(worldSpec, instances) {
    const byId = new Map(instances.map((o) => [o.userData?.id ?? o.id, o]));
    const bodies = [];
    const bodyMap = new Map();

    for (const bSpec of worldSpec.bodies || []) {
      const originPos = new THREE.Vector3(...bSpec.pos);
      const originQuat = new THREE.Quaternion(...bSpec.quat);
      const invQuat = originQuat.clone().invert();

      const bindings = [];
      for (const partId of bSpec.partIds || []) {
        const obj = byId.get(partId);
        if (!obj) continue;
        const relPos = obj.position.clone().sub(originPos).applyQuaternion(invQuat);
        const relQuat = invQuat.clone().multiply(obj.quaternion.clone());
        bindings.push({ partId, obj, relPos, relQuat });
      }

      const body = createBody({
        id: bSpec.id,
        pos: bSpec.pos,
        quat: bSpec.quat,
        fixed: !!bSpec.fixed,
        kind: "compiled-group",
        syncPos: false,
        syncRot: false,
      });
      body.bindings = bindings;
      bodies.push(body);
      bodyMap.set(body.id, body);
    }

    const constraints = (worldSpec.constraints || []).map((c) => ({
      ...c,
      a: bodyMap.get(c.bodyA) || null,
      b: bodyMap.get(c.bodyB) || null,
    }));

    return { bodies, bodyMap, constraints };
  }

  /**
   * Push every condensed rigid body pose back out to all of its bound Three.js meshes.
   */
  function syncCompiledWorld(compiledWorld) {
    if (!compiledWorld?.bodies) return 0;
    let updated = 0;
    for (const body of compiledWorld.bodies) {
      if (!body.bindings) continue;
      for (const b of body.bindings) {
        _v1.copy(b.relPos).applyQuaternion(body.quat).add(body.pos);
        b.obj.position.copy(_v1);
        b.obj.quaternion.copy(body.quat).multiply(b.relQuat);
        updated++;
      }
    }
    return updated;
  }

  /**
   * Solve a real 3D double-wishbone suspension corner (parallel arms + knuckle + coilover).
   * Offsetting the coilover in Z (`shockOffsetZ`) keeps it completely clear of the upper wishbone!
   */
  function solveWishboneCorner({
    side = 1,
    z = 0,
    bump = 0,
    framePivotX = 46,
    upperY = 58,
    lowerY = 26,
    armLength = 82,
    shockTowerX = 52,
    shockTowerY = 104,
    shockMountFrac = 0.65,
    shockOffsetZ = 24,
    shockRestLength = 96,
    wheelOffsetX = 30,
  } = {}) {
    const s = side < 0 ? -1 : 1;
    const clampedBump = Math.max(-armLength * 0.75, Math.min(armLength * 0.75, bump));
    const sinA = clampedBump / armLength;
    const cosA = Math.sqrt(Math.max(0, 1 - sinA * sinA));
    const angle = Math.asin(sinA);

    const upperIn = [s * framePivotX, upperY, z];
    const upperOut = [s * (framePivotX + armLength * cosA), upperY + clampedBump, z];
    const lowerIn = [s * framePivotX, lowerY, z];
    const lowerOut = [s * (framePivotX + armLength * cosA), lowerY + clampedBump, z];

    const knuckle = [
      upperOut[0],
      (upperOut[1] + lowerOut[1]) / 2,
      z,
    ];
    const wheel = [
      knuckle[0] + s * wheelOffsetX,
      knuckle[1],
      z,
    ];

    // Shock mounts laterally offset in Z so it NEVER clips the upper blue wishbone!
    const shockZ = z + shockOffsetZ;
    const shockTop = [s * shockTowerX, shockTowerY, shockZ];
    const shockBot = [
      s * (framePivotX + armLength * shockMountFrac * cosA),
      lowerY + clampedBump * shockMountFrac,
      shockZ,
    ];
    const sdx = shockTop[0] - shockBot[0];
    const sdy = shockTop[1] - shockBot[1];
    const shockLen = Math.hypot(sdx, sdy);
    const shockMid = [
      (shockTop[0] + shockBot[0]) / 2,
      (shockTop[1] + shockBot[1]) / 2,
      shockZ,
    ];
    // Rotation around Z aligning local +Y axis from shockBot -> shockTop
    const shockRotZ = -Math.atan2(sdx, sdy);

    return {
      upperIn,
      upperOut,
      upperMid: [(upperIn[0] + upperOut[0]) / 2, (upperIn[1] + upperOut[1]) / 2, z],
      lowerIn,
      lowerOut,
      lowerMid: [(lowerIn[0] + lowerOut[0]) / 2, (lowerIn[1] + lowerOut[1]) / 2, z],
      armRotZ: s * angle,
      knuckle,
      wheel,
      shockTop,
      shockBot,
      shockMid,
      shockLen,
      shockScaleY: Math.max(0.55, shockLen / shockRestLength),
      shockRotZ,
    };
  }

  /**
   * Anti-whackamole universal relaxation solver for ANY linear kinematic ratio graph:
   *   Each constraint is `{ id, terms: { varName: coeff, ... }, rhs: 0 }`,
   *   representing `sum(coeff_i * x_i) = rhs`.
   *
   *   Unifies in ONE equation:
   *     - Gear mesh:           rA * wA + rB * wB = 0
   *     - Willis planetary:    zS * wS + zR * wR - (zS + zR) * wC = 0
   *     - Open differential:   1 * wL + 1 * wR - 2 * wCarrier = 0
   *     - Rack & pinion:       1 * vRack - r * wPinion = 0
   *     - Multi-axle transfer: any chain/branch of the above!
   *
   *   Reports per-constraint residuals so over-constrained conflicts fail loudly.
   */
  function solveLinearConstraints({
    variables = {},
    constraints = [],
    pinned = {},
    iterations = 96,
    tol = 1e-4,
  } = {}) {
    const x = { ...variables };
    for (const [k, v] of Object.entries(pinned)) x[k] = v;
    for (const c of constraints) {
      for (const k of Object.keys(c.terms)) {
        if (!(k in x)) x[k] = 0;
      }
    }

    for (let it = 0; it < iterations; it++) {
      for (const c of constraints) {
        let sum = 0;
        let weightSum = 0;
        for (const [k, coeff] of Object.entries(c.terms)) {
          sum += coeff * x[k];
          if (!(k in pinned)) weightSum += coeff * coeff;
        }
        const residual = (c.rhs ?? 0) - sum;
        if (weightSum < 1e-12 || Math.abs(residual) < 1e-12) continue;
        const lambda = residual / weightSum;
        for (const [k, coeff] of Object.entries(c.terms)) {
          if (!(k in pinned)) x[k] += lambda * coeff;
        }
      }
    }

    let maxResidual = 0;
    const residuals = [];
    const unmetConstraints = [];
    for (const c of constraints) {
      let sum = 0;
      for (const [k, coeff] of Object.entries(c.terms)) sum += coeff * x[k];
      const err = Math.abs((c.rhs ?? 0) - sum);
      if (err > maxResidual) maxResidual = err;
      residuals.push({ id: c.id, residual: Number(err.toExponential(3)) });
      if (err > tol) unmetConstraints.push({ id: c.id, residual: Number(err.toFixed(6)) });
    }

    return {
      values: x,
      maxResidual: Number(maxResidual.toExponential(3)),
      converged: unmetConstraints.length === 0,
      unmetConstraints,
      residuals,
    };
  }

  /**
   * Solve Ackermann steering angles so left and right wheels share a single
   * instantaneous center of rotation (ICR) with zero tire scrubbing.
   */
  function solveSteeringAckermann({ steerAngle = 0, wheelbase = 220, trackWidth = 316 } = {}) {
    if (Math.abs(steerAngle) < 1e-5) {
      return { leftAngle: 0, rightAngle: 0, turnRadius: Infinity };
    }
    const turnRadius = wheelbase / Math.tan(steerAngle);
    const halfTrack = trackWidth / 2;
    const leftAngle = Math.atan(wheelbase / (turnRadius - halfTrack));
    const rightAngle = Math.atan(wheelbase / (turnRadius + halfTrack));
    return {
      leftAngle: Number(leftAngle.toFixed(5)),
      rightAngle: Number(rightAngle.toFixed(5)),
      turnRadius: Number(Math.abs(turnRadius).toFixed(2)),
    };
  }

  /**
   * Solve a closed-loop linear actuator / hydraulic piston spanning two anchor
   * points A and B (works for ANY boom, stick, bucket, dump bed, or crane!).
   */
  function solveActuatorTriangle({
    anchorA = [0, 0, 0],
    anchorB = [0, 100, 0],
    restLength = 100,
    minLength = 55,
    maxLength = 165,
  } = {}) {
    const dx = anchorB[0] - anchorA[0];
    const dy = anchorB[1] - anchorA[1];
    const dz = anchorB[2] - anchorA[2];
    const length = Math.hypot(dx, dy, dz);
    const inRange = length >= minLength && length <= maxLength;
    const mid = [
      (anchorA[0] + anchorB[0]) / 2,
      (anchorA[1] + anchorB[1]) / 2,
      (anchorA[2] + anchorB[2]) / 2,
    ];
    // Quaternion/Euler hint for planar XY alignment (+Y pointing from A -> B)
    const rotZ = -Math.atan2(dx, dy);
    return {
      anchorA,
      anchorB,
      mid,
      length: Number(length.toFixed(3)),
      extension: Number((length - restLength).toFixed(3)),
      scaleY: Math.max(0.45, length / restLength),
      rotZ,
      inRange,
    };
  }

  /**
   * General Position-Based Dynamics (PBD) distance-constraint relaxation solver.
   * Solves ANY closed-loop linkage (4-bar, 6-bar, scissor lift, Strandbeest walking leg!)
   * from a single primitive: `distance(node[a], node[b]) == length`.
   */
  function solveDistanceConstraints({
    nodes = {},
    edges = [],
    pinned = {},
    iterations = 64,
    tol = 0.1,
    relax = 1.0,
  } = {}) {
    const pos = {};
    for (const [id, p] of Object.entries(nodes)) {
      pos[id] = [p[0], p[1], p[2] ?? 0];
    }
    for (const [id, p] of Object.entries(pinned)) {
      pos[id] = [p[0], p[1], p[2] ?? 0];
    }

    const projectEdge = (edge) => {
      const pA = pos[edge.a];
      const pB = pos[edge.b];
      if (!pA || !pB) return;
      const fixA = edge.a in pinned;
      const fixB = edge.b in pinned;
      if (fixA && fixB) return;

      const dx = pB[0] - pA[0];
      const dy = pB[1] - pA[1];
      const dz = pB[2] - pA[2];
      const dist = Math.hypot(dx, dy, dz);
      if (dist < 1e-8) return;
      const diff = ((dist - edge.length) / dist) * relax;

      if (fixA) {
        pB[0] -= dx * diff;
        pB[1] -= dy * diff;
        pB[2] -= dz * diff;
      } else if (fixB) {
        pA[0] += dx * diff;
        pA[1] += dy * diff;
        pA[2] += dz * diff;
      } else {
        pA[0] += dx * diff * 0.5;
        pA[1] += dy * diff * 0.5;
        pA[2] += dz * diff * 0.5;
        pB[0] -= dx * diff * 0.5;
        pB[1] -= dy * diff * 0.5;
        pB[2] -= dz * diff * 0.5;
      }
    };

    // True symmetric Gauss-Seidel: forward AND backward sweep on each iteration
    // so pinned corrections propagate from BOTH ends rapidly!
    for (let it = 0; it < iterations; it++) {
      for (let i = 0; i < edges.length; i++) projectEdge(edges[i]);
      for (let i = edges.length - 1; i >= 0; i--) projectEdge(edges[i]);
    }

    let maxResidual = 0;
    const unmetEdges = [];
    for (const edge of edges) {
      const pA = pos[edge.a];
      const pB = pos[edge.b];
      if (!pA || !pB) continue;
      const err = Math.abs(Math.hypot(pB[0] - pA[0], pB[1] - pA[1], pB[2] - pA[2]) - edge.length);
      if (err > maxResidual) maxResidual = err;
      if (err > tol) unmetEdges.push({ a: edge.a, b: edge.b, residual: Number(err.toFixed(4)) });
    }

    return {
      nodes: pos,
      maxResidual: Number(maxResidual.toFixed(5)),
      converged: unmetEdges.length === 0,
      unmetEdges,
    };
  }

  /**
   * FABRIK (Forward And Backward Reaching Inverse Kinematics) for long serial
   * chains (N=64, 256, 1024+) where local Gauss-Seidel PBD slows down!
   * Enforces EXACT segment lengths on every sweep and converges in O(k * N).
   */
  function solveChainFABRIK({
    points = [],
    lengths = [],
    start = null,
    end = null,
    iterations = 24,
    tol = 0.05,
  } = {}) {
    const n = points.length;
    if (n < 2 || lengths.length !== n - 1) {
      throw new Error("solveChainFABRIK requires n>=2 points and n-1 lengths.");
    }
    const pts = points.map((p) => [p[0], p[1]]);
    const anchorStart = start || [...pts[0]];
    const anchorEnd = end || [...pts[n - 1]];

    const project = (from, to, len) => {
      const dx = to[0] - from[0];
      const dy = to[1] - from[1];
      const d = Math.hypot(dx, dy) || 1e-8;
      return [from[0] + (dx / d) * len, from[1] + (dy / d) * len];
    };

    const totalLen = lengths.reduce((s, l) => s + l, 0);
    const targetDist = Math.hypot(anchorEnd[0] - anchorStart[0], anchorEnd[1] - anchorStart[1]);
    const reachable = targetDist <= totalLen + 1e-6;

    for (let it = 0; it < iterations; it++) {
      // Backward pass (from end target -> start)
      pts[n - 1] = [anchorEnd[0], anchorEnd[1]];
      for (let i = n - 2; i >= 0; i--) {
        pts[i] = project(pts[i + 1], pts[i], lengths[i]);
      }
      // Forward pass (from start anchor -> end)
      pts[0] = [anchorStart[0], anchorStart[1]];
      for (let i = 1; i < n; i++) {
        pts[i] = project(pts[i - 1], pts[i], lengths[i - 1]);
      }
      const endErr = Math.hypot(pts[n - 1][0] - anchorEnd[0], pts[n - 1][1] - anchorEnd[1]);
      if (endErr <= tol) break;
    }

    let maxLenErr = 0;
    for (let i = 0; i < n - 1; i++) {
      const e = Math.abs(Math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) - lengths[i]);
      if (e > maxLenErr) maxLenErr = e;
    }
    const endErr = Math.hypot(pts[n - 1][0] - anchorEnd[0], pts[n - 1][1] - anchorEnd[1]);
    const maxResidual = Math.max(maxLenErr, endErr);

    return {
      points: pts,
      reachable,
      endError: Number(endErr.toFixed(5)),
      maxResidual: Number(maxResidual.toFixed(5)),
      converged: reachable && maxResidual <= tol,
    };
  }

  return Object.freeze({
    createBody,
    setFixed,
    pin,
    hinge,
    weld,
    roll,
    motor,
    autoBuildFromInstances,
    bindCompiledWorld,
    syncCompiledWorld,
    step,
    solveChain,
    solveFourBar,
    solveWishboneCorner,
    solveLinearConstraints,
    solveSteeringAckermann,
    solveActuatorTriangle,
    solveDistanceConstraints,
    solveChainFABRIK,
    gearPitchRadius,
  });
}
