export function createBuildLanguage({ partMap, connectors, pitch }) {
  function createDocument({ assemblyName, instances, connections }) {
    const stepIndices = [...new Set(instances.map((part) => part.userData.step))]
      .sort((a, b) => a - b);
    const document = {
      language: "frontier.lego.build",
      version: "0.1",
      assembly: { id: "main", name: assemblyName, coordinateUnit: "stud" },
      parts: instances.map((part) => ({
        id: part.userData.id,
        part: part.userData.partId,
        assemblyId: "main",
        step: part.userData.step,
        pose: {
          position: [
            part.position.x / pitch,
            part.position.y / pitch,
            part.position.z / pitch,
          ],
          rotation: [
            part.userData.rotX,
            part.userData.rot,
            part.userData.rotZ,
          ],
        },
      })),
      connections: connections.map((link) => structuredClone(link)),
      steps: stepIndices.map((index) => ({
        id: "step-" + (index + 1),
        index,
        adds: instances
          .filter((part) => part.userData.step === index)
          .map((part) => part.userData.id),
      })),
    };
    return document;
  }

  function validate(document) {
    if (
      !document ||
      document.language !== "frontier.lego.build" ||
      document.version !== "0.1"
    ) {
      throw new Error("Expected a LEGO Build Language 0.1 file");
    }
    if (
      !document.assembly ||
      typeof document.assembly.id !== "string" ||
      !document.assembly.id ||
      typeof document.assembly.name !== "string" ||
      document.assembly.coordinateUnit !== "stud"
    ) {
      throw new Error("Build assembly metadata is incomplete.");
    }
    if (
      !Array.isArray(document.parts) ||
      !Array.isArray(document.connections) ||
      !Array.isArray(document.steps)
    ) {
      throw new Error("Build must contain parts, connections, and steps arrays.");
    }

    const partsById = new Map();
    for (const part of document.parts) {
      if (!part || typeof part.id !== "string" || !part.id || partsById.has(part.id)) {
        throw new Error("Part IDs must be nonempty and unique.");
      }
      if (!partMap.has(part.part)) {
        throw new Error("This workbench does not have part " + String(part.part) + " in its catalog.");
      }
      if (part.assemblyId !== document.assembly.id) {
        throw new Error("Part " + part.id + " refers to an unsupported assembly.");
      }
      if (!Number.isInteger(part.step) || part.step < 0) {
        throw new Error("Part " + part.id + " has an invalid build step.");
      }

      const position = part.pose?.position;
      const rotation = part.pose?.rotation;
      if (
        !Array.isArray(position) ||
        position.length !== 3 ||
        !position.every(Number.isFinite) ||
        !Array.isArray(rotation) ||
        rotation.length !== 3 ||
        !rotation.every(Number.isFinite)
      ) {
        throw new Error("Part " + part.id + " has an invalid 3D pose.");
      }
      if (rotation.some((angle) =>
        Math.abs(angle / (Math.PI / 2) - Math.round(angle / (Math.PI / 2))) > 1e-5
      )) {
        throw new Error("Part " + part.id + " uses a rotation outside this workbench’s 90° turn increments.");
      }
      partsById.set(part.id, part);
    }

    const stepsByIndex = new Map();
    const addedParts = new Set();
    for (const step of document.steps) {
      if (
        !step ||
        typeof step.id !== "string" ||
        !step.id ||
        !Number.isInteger(step.index) ||
        step.index < 0 ||
        !Array.isArray(step.adds) ||
        stepsByIndex.has(step.index)
      ) {
        throw new Error("Build steps must have unique nonnegative indices and an adds list.");
      }
      stepsByIndex.set(step.index, step);
      for (const id of step.adds) {
        const part = partsById.get(id);
        if (!part || part.step !== step.index || addedParts.has(id)) {
          throw new Error("Build step membership is inconsistent for part " + String(id) + ".");
        }
        addedParts.add(id);
      }
    }
    if (addedParts.size !== partsById.size) {
      throw new Error("Every part must appear exactly once in its build step.");
    }

    connectors.validateConnections(document.connections, partsById);
    return document;
  }

  return Object.freeze({ createDocument, validate });
}
