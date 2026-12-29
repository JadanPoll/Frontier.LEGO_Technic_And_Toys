export const BEAM_THICKNESS = 20;

const CONNECTION_TYPES = new Set([
  "pin-through-hole",
  "axle-through-hole",
  "axle-in-hub",
  "gear-mesh",
  "ball-socket",
  "shock-mount",
  "diff-output",
  "ujoint-drive",
  "tie-rod-link",
  "turntable-slew",
  "actuator-drive",
]);

const MOBILITY_BY_TYPE = {
  "pin-through-hole": new Set(["fixed", "revolute"]),
  "axle-through-hole": new Set(["revolute"]),
  "axle-in-hub": new Set(["fixed"]),
  "gear-mesh": new Set(["rolling"]),
  "ball-socket": new Set(["spherical"]),
  "shock-mount": new Set(["revolute", "compliant-prismatic"]),
  "diff-output": new Set(["rolling", "revolute"]),
  "ujoint-drive": new Set(["universal"]),
  "tie-rod-link": new Set(["spherical", "revolute"]),
  "turntable-slew": new Set(["revolute"]),
  "actuator-drive": new Set(["prismatic", "revolute"]),
};

export function createConnectorSystem({ THREE, pitch, partMap, instances, connections }) {
  function getPartPorts(definition) {
    if (!definition) return [];
    if (Array.isArray(definition.ports)) return definition.ports;

    const ports = [];
    if (definition.kind === "beam" || definition.kind === "rack") {
      const count = definition.holes || 0;
      for (let i = 0; i < count; i++) {
        ports.push({
          name: "hole:" + (i + 1),
          kind: "hole",
          localPos: [(i - (count - 1) / 2) * pitch, 0, 0],
          localAxis: [0, 1, 0],
        });
      }
      if (definition.kind === "rack") {
        ports.push({
          name: "teeth",
          kind: "rack-teeth",
          localPos: [0, 0, 0],
          localAxis: [0, 1, 0],
        });
      }
    } else if (definition.kind === "frame") {
      // 5x7 rectangular frame perimeter mounting holes
      const w = definition.width || 5;
      const l = definition.length || 7;
      let idx = 1;
      for (let z = 0; z < l; z += 2) {
        ports.push({
          name: "hole:" + idx++,
          kind: "hole",
          localPos: [-((w - 1) / 2) * pitch, 0, (z - (l - 1) / 2) * pitch],
          localAxis: [0, 1, 0],
        });
        ports.push({
          name: "hole:" + idx++,
          kind: "hole",
          localPos: [((w - 1) / 2) * pitch, 0, (z - (l - 1) / 2) * pitch],
          localAxis: [0, 1, 0],
        });
      }
      ports.push(
        { name: "spine:front", kind: "mount", localPos: [0, 0, -((l - 1) / 2) * pitch], localAxis: [0, 0, -1] },
        { name: "spine:rear", kind: "mount", localPos: [0, 0, ((l - 1) / 2) * pitch], localAxis: [0, 0, 1] },
      );
    } else if (definition.kind === "balljoint") {
      ports.push(
        { name: "ball", kind: "ball-head", localPos: [0, 0, 0], localAxis: [0, 1, 0] },
        { name: "socket", kind: "ball-socket", localPos: [0, 0, 0], localAxis: [0, 1, 0] },
      );
    } else if (definition.kind === "shock") {
      const halfLen = ((definition.length || 6 * pitch) / 2);
      ports.push(
        { name: "top", kind: "shock-end", localPos: [0, halfLen, 0], localAxis: [0, 1, 0] },
        { name: "bottom", kind: "shock-end", localPos: [0, -halfLen, 0], localAxis: [0, 1, 0] },
      );
    } else if (definition.kind === "wheel") {
      ports.push(
        { name: "hub", kind: "axle-bore", localPos: [0, 0, 0], localAxis: [1, 0, 0] },
      );
    } else if (definition.kind === "diff") {
      ports.push(
        { name: "ring", kind: "gear-teeth", localPos: [0, 0, 0], localAxis: [0, 0, 1], teeth: definition.teeth || 28 },
        { name: "out:left", kind: "diff-axle", localPos: [-22, 0, 0], localAxis: [-1, 0, 0] },
        { name: "out:right", kind: "diff-axle", localPos: [22, 0, 0], localAxis: [1, 0, 0] },
      );
    } else if (definition.kind === "ujoint") {
      ports.push(
        { name: "in", kind: "axle-bore", localPos: [-12, 0, 0], localAxis: [-1, 0, 0] },
        { name: "out", kind: "axle-bore", localPos: [12, 0, 0], localAxis: [1, 0, 0] },
        { name: "cardan", kind: "universal-joint", localPos: [0, 0, 0], localAxis: [0, 1, 0] },
      );
    } else if (definition.kind === "tierod") {
      const halfLen = ((definition.length || 4 * pitch) / 2);
      ports.push(
        { name: "left", kind: "ball-socket", localPos: [-halfLen, 0, 0], localAxis: [0, 1, 0] },
        { name: "right", kind: "ball-socket", localPos: [halfLen, 0, 0], localAxis: [0, 1, 0] },
      );
    } else if (definition.kind === "turntable") {
      ports.push(
        { name: "base", kind: "mount", localPos: [0, -8, 0], localAxis: [0, -1, 0] },
        { name: "top", kind: "mount", localPos: [0, 8, 0], localAxis: [0, 1, 0] },
        { name: "teeth", kind: "gear-teeth", localPos: [0, 0, 0], localAxis: [0, 1, 0], teeth: definition.teeth || 56 },
      );
    } else if (definition.kind === "actuator") {
      const halfLen = ((definition.length || 5 * pitch) / 2);
      ports.push(
        { name: "base", kind: "actuator-end", localPos: [0, -halfLen, 0], localAxis: [0, -1, 0] },
        { name: "rod", kind: "actuator-end", localPos: [0, halfLen, 0], localAxis: [0, 1, 0] },
      );
    } else if (definition.kind === "angle") {
      // 2x4 90-degree bent liftarm: 4 holes along X, 1 offset along Z
      for (let i = 0; i < 4; i++) {
        ports.push({
          name: "hole:" + (i + 1),
          kind: "hole",
          localPos: [(i - 1.5) * pitch, 0, 0],
          localAxis: [0, 1, 0],
        });
      }
      ports.push({
        name: "hole:5",
        kind: "hole",
        localPos: [-1.5 * pitch, 0, pitch],
        localAxis: [0, 1, 0],
      });
    } else if (definition.kind === "pin") {
      ports.push({
        name: "shaft",
        kind: "pin-shaft",
        localPos: [0, 0, 0],
        localAxis: [0, 1, 0],
        length: definition.length || BEAM_THICKNESS * 1.8,
      });
    } else if (definition.kind === "axle") {
      ports.push({
        name: "shaft",
        kind: "axle-shaft",
        localPos: [0, 0, 0],
        localAxis: [0, 1, 0],
        length: definition.length || 44,
      });
    } else if (definition.kind === "bush") {
      ports.push({
        name: "hub",
        kind: "axle-bore",
        localPos: [0, 0, 0],
        localAxis: [0, 1, 0],
      });
    } else if (definition.kind === "gear") {
      ports.push(
        {
          name: "hub",
          kind: "axle-bore",
          localPos: [0, 0, 0],
          localAxis: [0, 1, 0],
        },
        {
          name: "teeth",
          kind: "gear-teeth",
          localPos: [0, 0, 0],
          localAxis: [0, 1, 0],
          teeth: definition.teeth || 12,
        },
      );
    } else if (definition.kind === "ring") {
      ports.push(
        {
          name: "mount",
          kind: "mount",
          localPos: [0, 0, 0],
          localAxis: [0, 1, 0],
        },
        {
          name: "teeth",
          kind: "gear-teeth",
          localPos: [0, 0, 0],
          localAxis: [0, 1, 0],
          teeth: definition.teeth || 36,
          internal: true,
        },
      );
    } else if (definition.kind === "worm") {
      ports.push(
        {
          name: "hub",
          kind: "axle-bore",
          localPos: [0, 0, 0],
          localAxis: [1, 0, 0],
        },
        {
          name: "thread",
          kind: "worm-thread",
          localPos: [0, 0, 0],
          localAxis: [1, 0, 0],
        },
      );
    }
    return ports;
  }

  function getPortDefinition(definition, portName) {
    return getPartPorts(definition).find((p) => p.name === portName) || null;
  }

  function arePortsCompatible(portA, portB, connectionType, mobility) {
    if (!portA || !portB || !CONNECTION_TYPES.has(connectionType)) return false;
    const allowedMobilities = MOBILITY_BY_TYPE[connectionType];
    if (!allowedMobilities || !allowedMobilities.has(mobility)) return false;

    if (connectionType === "pin-through-hole") {
      return portA.kind === "pin-shaft" && portB.kind === "hole";
    }
    if (connectionType === "axle-through-hole") {
      return portA.kind === "axle-shaft" && portB.kind === "hole";
    }
    if (connectionType === "axle-in-hub") {
      return portA.kind === "axle-shaft" && portB.kind === "axle-bore";
    }
    if (connectionType === "gear-mesh") {
      const gearLike = new Set(["gear-teeth", "rack-teeth", "worm-thread"]);
      return gearLike.has(portA.kind) && gearLike.has(portB.kind);
    }
    if (connectionType === "ball-socket") {
      return (portA.kind === "ball-head" && portB.kind === "ball-socket") ||
        (portA.kind === "ball-socket" && portB.kind === "ball-head");
    }
    if (connectionType === "shock-mount") {
      return (portA.kind === "shock-end" && portB.kind === "hole") ||
        (portA.kind === "hole" && portB.kind === "shock-end");
    }
    if (connectionType === "diff-output") {
      return (portA.kind === "diff-axle" && (portB.kind === "axle-shaft" || portB.kind === "axle-bore")) ||
        ((portA.kind === "axle-shaft" || portA.kind === "axle-bore") && portB.kind === "diff-axle");
    }
    if (connectionType === "ujoint-drive") {
      return (portA.kind === "axle-shaft" && portB.kind === "axle-bore") ||
        (portA.kind === "axle-bore" && portB.kind === "axle-shaft") ||
        (portA.kind === "universal-joint" && portB.kind === "universal-joint");
    }
    if (connectionType === "tie-rod-link") {
      return (portA.kind === "ball-socket" && (portB.kind === "ball-head" || portB.kind === "hole")) ||
        ((portA.kind === "ball-head" || portA.kind === "hole") && portB.kind === "ball-socket");
    }
    if (connectionType === "turntable-slew") {
      return (portA.kind === "mount" && portB.kind === "mount") ||
        (portA.kind === "mount" && portB.kind === "hole") ||
        (portA.kind === "hole" && portB.kind === "mount");
    }
    if (connectionType === "actuator-drive") {
      return (portA.kind === "actuator-end" && portB.kind === "hole") ||
        (portA.kind === "hole" && portB.kind === "actuator-end");
    }
    return false;
  }

  function beamHolePosition(beam, holeIndex) {
    const definition = partMap.get(beam.userData.partId);
    const port = getPortDefinition(definition, "hole:" + (holeIndex + 1));
    const localX = port ? port.localPos[0] : (holeIndex - (definition.holes - 1) / 2) * pitch;
    const localY = port ? port.localPos[1] : 0;
    const localZ = port ? port.localPos[2] : 0;
    return new THREE.Vector3(localX, localY, localZ)
      .applyQuaternion(beam.quaternion)
      .add(beam.position);
  }

  function beamHoleAxis(beam) {
    return new THREE.Vector3(0, 1, 0)
      .applyQuaternion(beam.quaternion)
      .normalize();
  }

  function alignPinToHole(pin, hole) {
    const beam = instances.find((item) => item.userData.id === hole.partId);
    if (!beam) return;
    const axis = beamHoleAxis(beam);
    const alignment = new THREE.Quaternion().setFromUnitVectors(
      new THREE.Vector3(0, 1, 0),
      axis,
    );
    pin.rotation.order = "XYZ";
    pin.quaternion.copy(alignment);
    pin.userData.rot = pin.rotation.y;
    pin.userData.rotX = pin.rotation.x;
    pin.userData.rotZ = pin.rotation.z;
    pin.position.set(hole.x, hole.y, hole.z);
  }

  function nearestBeamHole(x, y, z) {
    const point = new THREE.Vector3(x, y, z);
    let best = null;
    let bestDistance = Infinity;

    for (const beam of instances) {
      const definition = partMap.get(beam.userData.partId);
      const holes = getPartPorts(definition).filter((p) => p.kind === "hole");
      if (!holes.length) continue;

      for (let holeIndex = 0; holeIndex < holes.length; holeIndex++) {
        const port = holes[holeIndex].name;
        const occupied = connections.some((link) =>
          link.to.partId === beam.userData.id && link.to.port === port
        );
        if (occupied) continue;

        const position = new THREE.Vector3(...holes[holeIndex].localPos)
          .applyQuaternion(beam.quaternion)
          .add(beam.position);
        const distance = point.distanceTo(position);
        if (distance < bestDistance) {
          bestDistance = distance;
          best = {
            x: position.x,
            y: position.y,
            z: position.z,
            distance,
            partId: beam.userData.id,
            holeIndex,
          };
        }
      }
    }

    return bestDistance < 9 ? best : null;
  }

  function freePinJoin(point) {
    let best = null;
    let bestDistance = Infinity;

    for (const link of connections) {
      const pin = instances.find((item) => item.userData.id === link.from.partId);
      const firstBeam = instances.find((item) => item.userData.id === link.to.partId);
      if (!pin || partMap.get(firstBeam?.userData.partId)?.kind !== "beam") continue;

      const pinLinks = connections.filter((item) => item.from.partId === pin.userData.id);
      if (pinLinks.length !== 1 || Math.abs(link.from.offset || 0) > 0.001) continue;

      const match = /^hole:(\d+)$/.exec(link.to.port);
      if (!match) continue;
      const holeIndex = Number(match[1]) - 1;
      const axis = beamHoleAxis(firstBeam);

      for (const sign of [-1, 1]) {
        const position = firstBeam.position.clone()
          .addScaledVector(axis, sign * BEAM_THICKNESS);
        const distance = point.distanceTo(position);
        if (distance < bestDistance) {
          bestDistance = distance;
          best = {
            pin,
            link,
            firstBeam,
            holeIndex,
            axis,
            sign,
            position,
            rotation: [
              firstBeam.userData.rotX,
              firstBeam.userData.rot,
              firstBeam.userData.rotZ,
            ],
          };
        }
      }
    }

    return bestDistance < 14 ? best : null;
  }

  function connectSecondBeam(beam, join, mobility = "fixed") {
    const offset = join.sign * BEAM_THICKNESS / (2 * pitch);
    const shift = join.axis.clone()
      .multiplyScalar(join.sign * BEAM_THICKNESS / 2);
    join.pin.position.add(shift);
    join.link.from.offset = -offset;

    const connection = {
      id: "connection-" + join.pin.userData.id + "-" + beam.userData.id,
      type: "pin-through-hole",
      from: { partId: join.pin.userData.id, port: "shaft", offset },
      to: {
        partId: beam.userData.id,
        port: "hole:" + (join.holeIndex + 1),
      },
      mobility,
    };
    connections.push(connection);
    return connection;
  }

  function validateConnections(links, partsById) {
    const occupiedHoles = new Set();
    const linksByPin = new Map();

    for (const link of links) {
      const fromPart = partsById.get(link?.from?.partId);
      const toPart = partsById.get(link?.to?.partId);
      if (
        !link ||
        !CONNECTION_TYPES.has(link.type) ||
        !fromPart ||
        !toPart ||
        fromPart.id === toPart.id ||
        typeof link.from?.port !== "string" ||
        typeof link.to?.port !== "string"
      ) {
        throw new Error("A connection has an unsupported type or endpoint.");
      }

      const fromDef = partMap.get(fromPart.part);
      const toDef = partMap.get(toPart.part);
      const fromPort = getPortDefinition(fromDef, link.from.port);
      const toPort = getPortDefinition(toDef, link.to.port);
      if (!arePortsCompatible(fromPort, toPort, link.type, link.mobility)) {
        throw new Error(
          `Incompatible connection ${link.type} (${link.mobility}) between ${link.from.port} and ${link.to.port}.`,
        );
      }

      if (link.type === "pin-through-hole") {
        const match = /^hole:(\d+)$/.exec(link.to.port);
        if (!match) {
          throw new Error("A pin connection refers to an incompatible part or beam hole.");
        }
        const holeIndex = Number(match[1]) - 1;
        const key = toPart.id + ":" + holeIndex;
        if (occupiedHoles.has(key)) {
          throw new Error("More than one pin is connected to the same beam hole.");
        }
        occupiedHoles.add(key);

        const offset = link.from.offset ?? 0;
        if (!Number.isFinite(offset) || Math.abs(offset) > 0.6) {
          throw new Error("A pin connection has an invalid shaft offset.");
        }
        const pinLinks = linksByPin.get(fromPart.id) || [];
        pinLinks.push(link);
        if (pinLinks.length > 2) {
          throw new Error("A pin cannot join more than two beam holes.");
        }
        linksByPin.set(fromPart.id, pinLinks);

        const beamRotation = new THREE.Euler(...toPart.pose.rotation, "XYZ");
        const pinRotation = new THREE.Euler(...fromPart.pose.rotation, "XYZ");
        const holeLocal = toPort.localPos;
        const holePosition = new THREE.Vector3(
          holeLocal[0] / pitch,
          holeLocal[1] / pitch,
          holeLocal[2] / pitch,
        )
          .applyEuler(beamRotation)
          .add(new THREE.Vector3(...toPart.pose.position));
        const pinAxis = new THREE.Vector3(...fromPort.localAxis).applyEuler(pinRotation);
        const holeAxis = new THREE.Vector3(...toPort.localAxis).applyEuler(beamRotation);
        const expectedPinPosition = holePosition
          .addScaledVector(pinAxis, -offset);
        const actualPinPosition = new THREE.Vector3(...fromPart.pose.position);

        if (
          actualPinPosition.distanceTo(expectedPinPosition) > 0.01 ||
          Math.abs(pinAxis.dot(holeAxis)) < 0.999
        ) {
          throw new Error("A pin connection does not align with its beam hole and axis.");
        }
      }
    }

    for (const pinLinks of linksByPin.values()) {
      if (pinLinks.length !== 2) continue;
      const firstOffset = pinLinks[0].from.offset || 0;
      const secondOffset = pinLinks[1].from.offset || 0;
      const separation = Math.abs(firstOffset - secondOffset) * pitch;
      if (Math.abs(separation - BEAM_THICKNESS) > 0.05) {
        throw new Error("Two beams joined by one pin must be one beam thickness apart.");
      }
    }
  }

  return Object.freeze({
    alignPinToHole,
    arePortsCompatible,
    beamHoleAxis,
    connectSecondBeam,
    freePinJoin,
    getPartPorts,
    getPortDefinition,
    nearestBeamHole,
    validateConnections,
  });
}
