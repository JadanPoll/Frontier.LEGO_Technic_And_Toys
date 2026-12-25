# LEGO Engineering Course Explorer

## Core framing

Treat this project as the design of a college-level course called **LEGO Engineering**, with LEGO Technic as its main physical laboratory. The HTML tool should feel like a student's notebook and a course explorer: a way to navigate the subject, study examples, record observations, and connect ideas across builds. It is not primarily a replacement for LEGO Builder.

The organizing question is:

> If LEGO engineering were a college course, what would students learn, build, analyze, compare, and ultimately design?

Use manuals as source material for studying construction and mechanisms. The central educational move is to connect each build to the engineering concepts it makes visible, then move from following a design to explaining, modifying, and creating one.

## Course landscape to develop

A first course map could include:

1. **Parts, constraints, and assembly** — beams, pins, axles, connectors, frames; joints and degrees of freedom; subassemblies; build order, access, and disassembly.
2. **Statics and structures** — load paths, bracing, stiffness, leverage, stability, and failure.
3. **Mechanisms and kinematics** — gears, gear trains, differentials, linkages, cams, crank-slider systems, steering, suspension, and motion conversion.
4. **Power and dynamics** — torque, speed, friction, inertia, efficiency, and how real builds diverge from ideal models.
5. **Actuation and control** — motors, pneumatics, sensors, feedback, sequencing, and automation where the available parts support it.
6. **Design methods** — requirements, architecture, tradeoffs, prototyping, measurement, iteration, and design for assembly/service.
7. **Manufacturing and extensions** — LEGO as a rapid prototyping platform; interfaces to 3D-printed parts, electronics, and other fabrication methods.
8. **Case studies and final projects** — analyze a set or mechanism, reproduce and instrument it, modify it against a requirement, or design a new machine and defend its choices with evidence.

This is a landscape, not yet a fixed syllabus. Different tracks could emphasize mechanical design, mechatronics, manufacturing, or engineering education.

## Assembly animation as an engineering representation

One important digital representation is an **instruction-driven assembly animation**: parts or subassemblies visibly move into place in the sequence of a manual, like a LEGO game's build animation. It represents how the artifact is constructed, not how its finished mechanism moves.

Studying or creating such sequences can expose:

- dependencies between steps and subassemblies;
- orientation and spatial relationships;
- access constraints and why a build order matters;
- how the final structure emerges from local connections;
- opportunities to inspect, reverse, compare, or revise an assembly sequence.

Keep assembly animation distinct from mechanism animation. Assembly animation shows how parts become a machine; mechanism animation shows how that machine behaves under an input.

## HTML course explorer / student notebook

The tool can grow around course concepts and evidence rather than around a set list alone:

- **Course map:** topics, prerequisites, and links between ideas.
- **Manual and set records:** source links, set metadata, bookmarked steps, and personal notes.
- **Mechanism and concept cards:** function, parts, constraints, input/output, observations, and related examples.
- **Assembly sequence view:** step-by-step build states with orbit, zoom, pause, and step navigation when suitable 3D source data exists.
- **Notebook:** distinguish what the manual shows, what I infer, what I predict, and what I confirmed by building or measuring.
- **Case studies:** compare multiple designs that solve a similar problem.
- **Studio/projects:** prompts, requirements, sketches, prototypes, test results, and revisions.
- **Cross-domain links:** relate a LEGO example to a mechanism, manufacturing method, or engineering concept outside LEGO.

The distinctive value should be the course's connected, inspectable learning record: not merely rendering a manual, and not attempting to recreate a full CAD or physics simulator.

## Research and existing work to study

### Courses and papers

- [A Fun and Challenging Engineering Dynamics Project Using a LEGO Construction Set (ASEE, 2003)](https://peer.asee.org/a-fun-and-challenging-engineering-dynamics-project-using-a-lego-construction-set) — LEGO Technic four-bar linkage; students connect kinematics and kinetics models to a physical mechanism and verify assumptions.
- [LEGO Technic in the World of Mechanisms and Gear Technology (TU Ilmenau)](https://www.tu-ilmenau.de/en/university/departments/department-of-mechanical-engineering/profile/institutes-and-groups/mechanics-of-compliant-systems-group/research/lego-technic-in-the-world-of-mechanism-and-gear-technology) — analyze and rebuild sub-gears; study degrees of freedom and transmission behavior.
- [A Compilation of LEGO Technic Parts to Support Learning Experiments on Linkages (2017)](https://arxiv.org/abs/1712.00440) — Technic constructions for classical planar linkages and mathematical exploration.
- [Project Based Learning: from the Idea to a Finished LEGO Technic Artifact, Assembled by Using Smart Glasses (2017)](https://tugraz.elsevierpure.com/en/publications/project-based-learning-from-the-idea-to-a-finished-lego-technic-a/) — planetary gear, open-source tools, LEGO Technic, 3D printing, and assisted assembly.
- [LEGO Product Design and Manufacturing Simulations for Engineering Design and Systems Engineering Education](https://dspace.mit.edu/entities/publication/955c6c30-e4f0-43db-a2d5-2ed24a5113ad) — product platforms, commonality, production tradeoffs, and bottleneck improvement.
- [LEGO Factory: An Educational CIM Environment for Assembly (ASEE, 2005)](https://peer.asee.org/lego-factory-an-educational-cim-environment-for-assembly) — CAD, process/trajectory planning, robotic assembly, and a physical assembly cell.

### Software and maker projects

- [kinebrick-studio](https://github.com/fhareide/kinebrick-studio) — Technic-focused mechanism modeling and simulation.
- [SimStudio LEGO Technic Physics Simulator](https://github.com/WorketeWorks/SimStudio-LEGO-Technic-Physics-Simulator) — browser-based model building and physics simulation.
- [ldraw-mecha](https://github.com/anteloc/ldraw-mecha) — an experimental workflow for turning LDraw models into articulated, animated mechanisms.
- [Snapwright](https://github.com/geastham/snapwright) — a workflow from a model idea to a brick design and build instructions.

These projects suggest existing work across mechanism simulation, virtual building, model-to-animation, and instruction generation. The course explorer should learn from them and link out, while concentrating on the educational structure: how examples build toward engineering judgment and original design.

## Working principle

For every topic, connect four views:

1. **Artifact:** What was built?
2. **Model:** What mechanism or engineering idea explains it?
3. **Evidence:** What did building, measuring, or simulation show?
4. **Transfer:** What can be changed, recombined, or designed next?

Keep source material, personal observation, interpretation, prediction, and verified result distinguishable in the notebook.


## Three capability levels: build, recover, synthesize

The first three technical goals form an increasing capability ladder. They should share a model format where possible, but they are different problems with different evidence requirements.

### A. Compose a model from a parts browser

**Goal:** browse a parts catalog, place parts into a 3D workspace, connect them with LEGO-compatible constraints/snapping, inspect the assembly, and save or export a model. This is the foundational CAD capability.

Relevant foundations and precedents:

- **LDraw** is the common open CAD format and parts library used by many LEGO-compatible digital design tools.
- [Brick Lab Local](https://github.com/Pierson38/brick-lab-ldraw) is a local-first browser app for building from LDraw parts, snapping connections, and following a PDF alongside the model.
- [Chris Collins's LDraw viewer and brick builder](https://geekychris.github.io/tools/ldraw/) combines browser viewing, step navigation, parts lists, and basic stud-grid building.
- [LeoCAD](https://www.leocad.org/) and [BrickLink Studio](https://www.bricklink.com/v3/studio/download.page) are mature desktop reference points for virtual building.
- [LPub3D](https://github.com/trevorsandy/lpub3d) and [Web Lic](https://github.com/remig/web_lic) focus on authoring instruction books from existing digital models; they are useful downstream references once a model has explicit steps.

A should not begin with “support every LEGO part.” A thin vertical slice can use a small set of representative Technic parts and nail placement, rotation, connection validation, selection, undo, and save/export. The data model needs part identity plus rigid pose and explicit connection/step structure; a parts catalog alone does not make an assembly.

### B. Recover a decomposable build from a manual

**Goal:** turn the sequence of 2D manual pages into a machine-readable 3D assembly with steps and subassemblies, so the model can be explored and decomposed in a parts browser.

The most direct research precedent is [MEPNet: Translating a Visual LEGO Manual to a Machine-Executable Plan (ECCV 2022)](https://cs.stanford.edu/~rcwang/projects/lego_manual/). It predicts which components are added at each step and their 3D poses, joining manual-image interpretation to known 3D component geometry. Its [released code](https://github.com/Relento/lego_release) and datasets make this unusually concrete.

This is not simply OCR or PDF conversion. The hard part is resolving each 2D step against 3D parts and the evolving model, especially when a new item is itself a previously built subassembly. MEPNet demonstrates the research problem and a learned approach; its published setup is a research pipeline, not a finished general-purpose manual importer.

A practical product can separate:
- **manual view:** preserve the original source and page/step references;
- **recovered assembly:** structured parts, poses, submodels, and step membership;
- **confidence / correction:** let a human fix uncertain part identity, pose, or grouping;
- **build animation:** replay the recovered sequence in the CAD workspace.

This makes manual ingestion useful even before full automation: an authored or partially corrected assembly can still become an explorable model.

### C. Synthesize a LEGO build and manual from an arbitrary shape

**Goal:** start with a mesh, 2D drawing, or reconstructed object; choose a LEGO-compatible representation; create a connected and stable assembly; then determine buildable steps and generate instructions and a parts list.

This is a well-established research area, often called **LEGOization / legolization / brickification**:

- [Automatic Generation of Constructable Brick Sculptures (Eurographics 2013)](https://diglib.eg.org/items/82e2ee53-fa57-4929-ac81-85acd0d9f855) voxelizes a mesh, groups voxels into bricks, repairs structural problems, and generates instructions.
- [LEGO Builder: Automatic Generation of LEGO Assembly Manual from 3D Polygon Model (2013)](https://www.jstage.jst.go.jp/article/mta/1/4/1_354/_article) centers brick connectivity and introduces a “legograph” to avoid models that visually match but fall apart.
- [Outside-in Priority-based Approximation of 3D Models in LEGO Bricks (2022)](https://diglib.cgv.tugraz.at/items/bc1018bb-6728-42f7-8acb-6bab8e2201f9) studies aggregation strategies that maintain global connectivity.
- [Automatic generation of LEGO building instructions from multiple photographs (2015)](https://www.sciencedirect.com/science/article/abs/pii/S0010448515001037) reconstructs colored voxel shapes from multiple views, then balances brick count, hollowness, and strength.
- [legolization](https://github.com/hbmartin/legolization) is an open-source pipeline for turning a 3D model into an LDraw assembly, checking stability, repairing candidates, and outputting a bill of materials and instructions.
- [image-to-bricks](https://github.com/RinoReyns/image-to-bricks) and [brickalize](https://github.com/CreativeMindstorms/brickalize) are additional mesh-to-brick projects with parts/instruction outputs.

The asymptotic challenge is not just voxelization or making a silhouette. A useful result must satisfy several constraints at once: shape fidelity, legal part geometry, connectedness, stability, available colors/parts, useful construction order, and understandable instructions. For Technic, the gap grows further: beams, pins, axles, joints, and moving mechanisms are not interchangeable solid voxels. A “house” can be approximated as a brick sculpture; synthesizing a functional Technic machine requires choosing an architecture and preserving its kinematic constraints.

A 2D drawing is also not automatically a 3D build specification. It may describe an elevation, floor plan, silhouette, or assembly drawing; each implies different missing information. The system needs an explicit interpretation or user choices before generating a build.

### How the three levels compose

1. **A creates and edits the target assembly representation.**
2. **B converts a human-authored assembly sequence into that representation.**
3. **C invents a LEGO-compatible assembly from a target shape, then emits that representation and a proposed sequence.**

A is the best foundation because B and C need somewhere to inspect and correct their outputs. But A alone is a crowded space with established CAD tools. A distinctive course tool can differentiate through the learning notebook and course map, while the engineering ambition is to make A's model format serve as the common intermediate representation for all three levels.

### Research terms for continued searching

- LEGO CAD / LDraw / stud-grid snapping
- manual-to-executable assembly plan / MEPNet
- LEGOization / legolization / brickification
- voxel-to-brick aggregation
- structural stability / rigid block equilibrium
- assembly sequence planning / buildability
- instruction generation / subassembly decomposition
- Technic mechanism synthesis / linkage and gear design

For future notes and UI, preserve the distinction between **visual approximation**, **physically buildable assembly**, **stable assembly**, **constructible sequence**, and **functionally correct Technic mechanism**. They are increasingly demanding claims.


## Project thesis

**Build a LEGO Engineering course explorer whose digital workbench can author, inspect, and eventually generate LEGO assemblies.** The project advances through three capability levels:

1. **A — Compose:** browse a LEGO-compatible parts catalog and assemble parts in a 3D CAD workspace.
2. **B — Recover:** convert a visual manual into a structured, decomposable assembly and build sequence.
3. **C — Synthesize:** convert an external 2D/3D design into a buildable LEGO assembly and generated instructions.

These are not three disconnected apps. They should converge on a shared assembly representation, with source, part identity, pose, connections, grouping, and build-step information. A gives us the authoring and inspection surface needed to correct and understand B/C results.

### The LEGO Build Language

B should have a structured **LEGO Build Language (LBL)**: a compact, inspectable description of parts, subassemblies, transforms, connections, and ordered build steps. It should be readable and editable by a person, parseable by the app, and generatable by an AI. It is an intermediate representation between sources (manuals, natural-language design prompts, meshes) and outputs (the CAD scene, step animation, parts list, LDraw export, and eventually a build manual).

LBL should state constraints explicitly rather than asking an AI to emit opaque coordinates alone. Candidate concepts include:
- part identity and parameters;
- coordinate frame / pose;
- named connection features (stud, hole, axle, pin, hinge);
- connection pairs and orientation;
- named subassemblies;
- ordered steps, with newly added instances and references to prior subassemblies;
- requirements such as target dimensions, motion, stability, or allowed inventory;
- provenance and confidence for human-authored, imported, inferred, or AI-proposed elements.

This is a design direction, not yet a finalized syntax. Start by choosing a minimal schema that the CAD workspace can render and edit, then test whether the same representation can describe a manual step sequence. Keep source observations, inferred structure, and verified physical claims distinguishable.

### Starting development: A

For the first vertical slice, build the smallest useful **parts browser + 3D workbench**:
- a bounded starter catalog of representative Technic elements;
- part selection and placement in the scene;
- orbit / zoom, select, move, rotate, duplicate, and delete;
- snap-to-grid and initial connector-aware snapping;
- project save/load in a human-readable format;
- an export boundary that can later map the internal model to LDraw or LBL.

Existing projects are reference implementations, not a mandate to clone a full CAD suite. Learn from their LDraw model handling, parts data, snapping, step editing, persistence, and import/export. Respect each repository's license and the LDraw library's file-level attribution/license terms. Prefer a small, original vertical slice or a clearly licensed dependency over copying large bodies of code without understanding their architecture.

Success for A means a user can place a few real categories of part, make a simple connected Technic assembly, save it, reload it, and understand what the model representation says. Fancy rendering and a full catalog are later work.


### First prototype status

The A slice is committed directly to main in [index.html](index.html). It has a browser parts tray, a rotatable 3D workbench, placement, selection, movement, duplication, deletion, and save/open in LEGO Build Language (LBL) 0.1. The starter beam, pin, and axle shapes are schematic; pin placement can record a typed pin-through-hole relation, but the app does not yet validate every physical connector or preserve the relation through group transforms. It does not yet use the LDraw geometry library.

The first LBL schema and a pinned-beam example are in [build-language](build-language/README.md). The current format records part identity, pose in stud units, assembly membership, step membership, typed connection endpoints, and ordered steps. The current workbench supports a narrow fixed pin-through-hole relation: moving or rotating either endpoint transforms the whole connected group, while deleting a part removes its links. LBL import checks that supported parts, poses, steps, and connector alignment can be represented before replacing the open model. General connector compatibility, movable joints, reusable grammar rules, nested subassemblies, provenance, and confidence remain later versions.

This is a first interaction and data-model slice, not a decision to invent a new CAD ecosystem. [Brick Lab Local](https://github.com/Pierson38/brick-lab-ldraw) remains the closest browser-based reference and has an MIT code license, while the LDraw parts library and model files carry their own terms. Before copying or importing code, inspect the exact dependency boundaries and preserve their required notices.


## Ambition C refinement: learn a construction grammar from manuals

A promising route for C is to treat a large manual collection as a **corpus of construction traces**, not just as pictures of finished objects.

Each manual gives partial observations of a derivation:
- the current assembly state;
- the parts or subassemblies introduced at a step;
- their poses and connections;
- the resulting state;
- repeated motifs that appear in other builds.

The research question becomes: can we infer reusable construction units and rules from these traces, then use the learned rules to parse an existing assembly or synthesize a new one?

### Why “n-gram” is a useful analogy, but not the whole representation

An n-gram model learns likely short sequences of tokens, such as “after token A, B often occurs.” For LEGO builds it could learn recurring local sequences of operations or part motifs. That is useful for suggesting likely next steps, common patterns, or frequent subassembly transitions.

But a LEGO assembly is spatial and relational. A rotating arm can connect to a frame through a pivot several steps away from the most recently added part. The correctness of a join depends on connection features, axes, orientation, clearance, and mechanical intent. Pure sequence adjacency loses those facts.

So the stronger formulation is a **typed, attributed graph grammar with a sequence model alongside it**:

- Parts and subassemblies are graph nodes.
- Connections are typed edges such as pin-through-hole, axle-in-axle-hole, fixed join, or revolute joint.
- Ports/interfaces describe what a component exposes: hole positions, axes, spacing, allowed connection types, and possibly motion.
- Grammar rules replace a matched port or subgraph with a larger motif, such as a beam plus pin becoming a pinned joint, or a frame plus pivot plus arm becoming a rotating-arm assembly.
- Build order is a partial order or sequence over those graph rewrites, informed by the manual and by assembly accessibility.
- An n-gram or learned policy can rank plausible next rules from corpus frequency and context.

The n-gram can be the proposal mechanism; typed graph constraints are the validity gate.

### Inverse parse and forward composition

1. **Inverse parse:** begin with a known assembly graph or a manual-derived step trace. Find repeated structures, label their ports, and factor the larger assembly into reusable pieces. Preserve alternative parses when decomposition is ambiguous.
2. **Forward compose:** choose reusable pieces and connect compatible ports. Search over grammar rules and orientations while checking alignment, collision/access, stability, and motion requirements.
3. **Glue / adapt:** when ports do not match directly, introduce explicit adapters or edits: a pin/axle/connector, a spacer, a different beam length, a rotated frame, a changed pivot location, or a revised subassembly. Treat these as operations with costs and constraints, not unconstrained “make it fit.”
4. **Emit:** produce a structured build, a sequence of steps, an animation, a parts list, and an explanation of which learned rules and edits were used.

“Prepositions” can be a helpful interface for human/AI interaction—*through*, *parallel to*, *hinged at*, *offset from*, *supported by*, *drives*, *meshes with*. Internally they need typed geometric/mechanical relations, not ambiguous prose. An AI could translate a request into a candidate graph and constraints; a solver/compiler checks fit and reports conflicts before the renderer accepts it.

### Role of LDraw and the LEGO Build Language

**LDraw is a file format and parts/model library ecosystem, not one CAD application.** Its format can reference part files with 3D transforms, colors, subfiles, and build-step markers such as STEP. It is a strong geometry and interchange layer for rendering and exporting LEGO models.

LBL should sit above it. LDraw can say which part geometry is placed at what transform and where a step boundary occurs; LBL should additionally express semantic names, connection ports, subassembly roles, mechanical relations, requirements, provenance, and alternate parses. The compiler can lower an LBL build into LDraw for existing viewers and instruction tools. This avoids forcing semantic learning and AI planning into a geometry-only file format.

### Relevant adjacent research

- [MEPNet (ECCV 2022)](https://cs.stanford.edu/~rcwang/projects/lego_manual/) translates visual manuals into per-step machine-interpretable additions and poses. This is a strong precedent for the manual-to-assembly perception piece, but its stated task is not learning a reusable cross-manual construction grammar.
- [Learning to Build by Building Your Own Instructions (ECCV 2024)](https://www.ecva.net/papers/eccv_2024/papers_ECCV/html/12536_ECCV_2024_paper.php) studies an agent disassembling/reassembling LEGO assemblies and using generated instructions as explicit memory.
- Assembly-planning research represents assemblies with liaison/interface graphs and recursively identifies feasible subassemblies and precedence relations. This is relevant to port compatibility and build-order constraints beyond LEGO.

### A discriminating small experiment

Before trying to learn a grammar for arbitrary buildings or Technic mechanisms, choose a narrow corpus of manuals with repeated components (for example, vehicle frames or simple gearboxes). Manually annotate a modest sample with parts, connections, subassemblies, and steps. Then compare:

- frequent sequence chunks only;
- typed graph motifs with ports;
- typed graph motifs plus sequence context.

Ask whether each representation can (a) recover a known subassembly from a full build, (b) compose two compatible motifs, and (c) reject or explain a deliberately incompatible join. This tests whether “n-gram build language” captures useful reuse or whether spatial interface structure carries the decisive information.
