# Frontier LEGO Technic and Toys

> **Project Thesis:** Be the **Scratch (`scratch.mit.edu`) of the world, but for engineers** — an effortlessly playful, visual, kid-friendly 3D workbench where anyone can snap real mechanisms together, blow them apart to see how they work, and watch them come alive without reading a manual.

A course explorer and engineering workbench for studying LEGO construction, mechanisms, and build sequences.

Why not have a QR code on lego technic boxes that takes you to workspace ids whre you can see the toy fully assembled, play with blowups, and see the decomposed engineering parts and structure of things.

## Current slice: Compose

Open [index.html](index.html) in a browser with network access. The workbench opens on a beam and a loose pin near its holes, so the connection can be discovered by moving the piece. Drag parts directly in the 3D canvas; a live ring marks an available beam hole when placing or moving a pin. Connected parts move together. Undo and redo cover edits and model loading, with keyboard shortcuts on desktop. Parts can be assigned to build steps; **Preview** reveals the assembly cumulatively through the sequence. Rotation, duplication, deletion, and save/open for LEGO Build Language (LBL) 0.1 JSON files are also available.

The initial catalog uses actual LDraw part geometry for four parts:

| Part | LDraw ID |
|---|---:|
| Technic beam, 3L | `32523.dat` |
| Technic beam, 5L | `32316.dat` |
| Technic friction pin | `2780.dat` |
| Technic axle, 4L | `3705.dat` |

Geometry is loaded from the pinned snapshot of [gkjohnson/ldraw-parts-library](https://github.com/gkjohnson/ldraw-parts-library/tree/1f24cac1821b9a86a5a84cd3a40291aad24679b3). The workbench displays its library state and keeps schematic fallback geometry available if network loading fails. LDraw supplies part geometry; it does not by itself provide verified connection compatibility. The current connector rule is deliberately narrow: a friction pin can snap to a beam hole, and that fixed connection moves and rotates with the connected assembly. This is an explicit prototype rule, not a general connector solver.

## Version and diagnostics

The header badge shows the app version and latest `main` commit when GitHub's API is reachable. On the `raw.githack.com` preview it redirects an outdated or unpinned page to the newest commit-pinned build, avoiding a mutable `main` URL and reducing stale-cache confusion. Clicking the badge opens the latest pinned build.

Use **Diagnostics** to refresh and copy a report containing the build and LDraw commit, library load state, model counts, viewport details, and recent browser errors. If the update check or library fetch cannot reach its source, the page reports that state and preserves the available workbench behavior. Opening an LBL file checks catalog support, poses, step membership, connector endpoints, and pin-to-hole alignment before replacing the current model. Unsupported 3D poses or parts are rejected with a status message instead of being silently flattened or dropped.

## Build language

LBL is the project's compact intermediate representation for parts, poses, steps, and typed connections. See [build-language/README.md](build-language/README.md), [build-language/schema.json](build-language/schema.json), and the pinned beam example.

## Direction

The project has three progressively harder capabilities:

1. **Compose:** build and inspect assemblies in a browser.
2. **Recover:** turn manuals into decomposable build objects in the parts browser.
3. **Synthesize:** infer a construction grammar from manuals and use it to decompose target geometry into LEGO assemblies and instructions.

See [Research.md](Research.md) for the course framing and research landscape.
