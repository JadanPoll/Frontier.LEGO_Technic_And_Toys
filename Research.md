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
