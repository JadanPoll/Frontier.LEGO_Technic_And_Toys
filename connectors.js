export const BEAM_THICKNESS = 20;

export function createConnectorSystem({ THREE, pitch, partMap, instances, connections }) {
  function beamHolePosition(beam, holeIndex) {
    const definition = partMap.get(beam.userData.partId);
    const localX = (holeIndex - (definition.holes - 1) / 2) * pitch;
    return new THREE.Vector3(localX, 0, 0)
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
      if (definition?.kind !== "beam") continue;

      for (let holeIndex = 0; holeIndex < definition.holes; holeIndex++) {
        const port = "hole:" + (holeIndex + 1);
        const occupied = connections.some((link) =>
          link.to.partId === beam.userData.id && link.to.port === port
        );
        if (occupied) continue;

        const position = beamHolePosition(beam, holeIndex);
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

  function connectSecondBeam(beam, join) {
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
      mobility: "fixed",
    };
    connections.push(connection);
    return connection;
  }

  function validateConnections(links, partsById) {
    const occupiedHoles = new Set();
    const linksByPin = new Map();

    for (const link of links) {
      const pin = partsById.get(link?.from?.partId);
      const beam = partsById.get(link?.to?.partId);
      const match = /^hole:(\d+)$/.exec(link?.to?.port || "");
      if (
        link?.type !== "pin-through-hole" ||
        link?.mobility !== "fixed" ||
        !pin ||
        !beam ||
        pin.id === beam.id ||
        link.from.port !== "shaft" ||
        !match
      ) {
        throw new Error("A connection has an unsupported type or endpoint.");
      }

      const pinDefinition = partMap.get(pin.part);
      const beamDefinition = partMap.get(beam.part);
      const holeIndex = Number(match[1]) - 1;
      if (
        pinDefinition?.kind !== "pin" ||
        beamDefinition?.kind !== "beam" ||
        holeIndex < 0 ||
        holeIndex >= beamDefinition.holes
      ) {
        throw new Error("A pin connection refers to an incompatible part or beam hole.");
      }

      const key = beam.id + ":" + holeIndex;
      if (occupiedHoles.has(key)) {
        throw new Error("More than one pin is connected to the same beam hole.");
      }
      occupiedHoles.add(key);

      const offset = link.from.offset ?? 0;
      if (!Number.isFinite(offset) || Math.abs(offset) > 0.6) {
        throw new Error("A pin connection has an invalid shaft offset.");
      }
      const pinLinks = linksByPin.get(pin.id) || [];
      pinLinks.push(link);
      if (pinLinks.length > 2) {
        throw new Error("A pin cannot join more than two beam holes.");
      }
      linksByPin.set(pin.id, pinLinks);

      const beamRotation = new THREE.Euler(...beam.pose.rotation, "XYZ");
      const pinRotation = new THREE.Euler(...pin.pose.rotation, "XYZ");
      const localX = holeIndex - (beamDefinition.holes - 1) / 2;
      const holePosition = new THREE.Vector3(localX, 0, 0)
        .applyEuler(beamRotation)
        .add(new THREE.Vector3(...beam.pose.position));
      const pinAxis = new THREE.Vector3(0, 1, 0).applyEuler(pinRotation);
      const holeAxis = new THREE.Vector3(0, 1, 0).applyEuler(beamRotation);
      const expectedPinPosition = holePosition
        .addScaledVector(pinAxis, -offset * pitch);
      const actualPinPosition = new THREE.Vector3(...pin.pose.position);

      if (
        actualPinPosition.distanceTo(expectedPinPosition) > 0.01 ||
        Math.abs(pinAxis.dot(holeAxis)) < 0.999
      ) {
        throw new Error("A pin connection does not align with its beam hole and axis.");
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
    beamHoleAxis,
    connectSecondBeam,
    freePinJoin,
    nearestBeamHole,
    validateConnections,
  });
}
