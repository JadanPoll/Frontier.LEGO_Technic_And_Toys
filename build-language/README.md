# LEGO Build Language 0.1

LBL is the editable assembly description used by the LEGO Engineering workbench. It stores geometry and semantic construction facts in one human-readable JSON document. The workbench exports and imports files named .lbl.json.

## Coordinate convention

- Position values are measured in studs. The workbench's internal drawing scale is converted at import/export.
- Rotation values are radians in XYZ Euler order, matching the three-element rotation array.
- Part IDs identify entries in a catalog. A renderer maps those IDs to geometry; the language file does not embed part meshes.
- Step indices are zero-based. Parts with the same step index are added together.

## Root fields

- language: the stable identifier frontier.lego.build.
- version: schema version, currently 0.1.
- assembly: root assembly identity, name, and coordinate unit.
- parts: placed part instances with unique IDs, catalog IDs, assembly membership, step membership, and pose.
- connections: typed relations between named part ports.
- steps: ordered additions; each added instance ID must exist in parts.

## Connection semantics

A connection names both participating parts and their ports. For example, a pin's shaft can pass through a beam's third hole. A relation is evidence the author or importer asserted a connection; it is not, by itself, proof that the geometry is physically compatible. The renderer and later validator should distinguish authored, inferred, and verified connections.

A `pin-through-hole` connection is fixed in this workbench: moving or rotating either connected part transforms its entire connection group, preserving the recorded alignment. Deleting a part removes its attached connections. Other joint types and independent motion are not yet supported.

## AI authoring

An AI should propose an LBL document or a localized edit to one. The parser checks structure and references; geometry / connector validators check fit; the scene shows the proposal; the human can inspect and revise it. Natural-language relations such as “hinge the arm to the frame” should compile to explicit port references and constraints.

## Scope of 0.1

Version 0.1 supports one root assembly, part instances, poses, explicit typed connections, and ordered steps. It does not yet define reusable grammar rules, nested subassembly definitions, motion constraints, inventory limits, provenance, confidence, or solver results. Those belong in later versions without changing the meaning of existing 0.1 files.

The machine-readable shape is described by schema.json. examples/pinned-beam.lbl.json is a minimal file that the current workbench can load.
