# Engineering Representation Taxonomy & RSM Research Tree

> **Purpose:** A living, certifiable reference mapping the fundamental problems of representing and verifying discrete-part engineering structures (using LEGO Technic as the model organism) to the **minimal representations, data structures, and verification tiers** actually required for each task—factored using [The Richer Scientific Method (`RSM-01`–`RSM-10`)](https://github.com/JadanPoll/Learning_Visualizations_Taxonomy/blob/main/Navigationals/The_Richer_Scientific_Method.md).

---

## 1. The Kernel (`RSM-01`: `(M, B, Q) → C`)

* **Root Question (`Q0`):** How can we represent, compose, verify, and synthesize discrete-part engineering structures (e.g., an 8×8 Technic chassis) so that simple visual edits, fast feasibility checks, and realistic physics all work together without forcing every pass to carry full geometry?
* **Parent Purpose (`P(Q0)`):** Build a Scratch-like engineering workbench where humans and AI can assemble mechanisms reliably, understand *why* they work or fail, and scale from 4-part toys to real multi-module machines.
* **Core Model (`M0`):** A canonical source assembly tuple split into two explicit structs:
  $$\mathcal{A} = (V,\; E_{\text{joint}},\; E_{\text{contact}},\; P_{\text{ext}},\; S_{\text{env}})$$
  where every part/module separates **`IntrinsicSpec`** (hashable, immutable, transform-invariant, chirality-aware) from **`InstanceState`** (extrinsic pose, color, label, build step, provenance). Each task reads a **lossy projection** $\pi_k(\mathcal{A})$ instead of mutating $\mathcal{A}$.
* **Key Beliefs & Assumptions (`B0`):**
  * *[Observed]* LDraw `.dat` meshes encode surface appearance only, not ports, mobilities, or load paths.
  * *[Derived]* General discrete geometric feasibility/synthesis is NP-/PSPACE-hard in the worst case, while real engineered machines stay tractable via **bounded-interface modularity (FPT)**, **discrete port quantization**, and **progressive early-out pruning (LOD 0→3)**.
  * *[Assumption — revisit if violated]* Unused holes on straight beams can be stripped for kinematics (`LOD 0`) as long as full physical extents are preserved in collision envelopes (`LOD 1`/`LOD 3`).
  * *[Open]* How to handle non-planar 3D redundant constraints (parallel wishbones) without false "over-constrained" rejections in Grübler counts.

---

## 2. Minimal Representation Taxonomy (`RSM-03.05`, `RSM-03.08`)

> Rule: *Never carry more resolution than can materially change the answer to the current question.*

| Problem / Situation | What is minimally needed | What is safely dropped | Best Data Structure | Complexity (worst-case) | LOD | Repo Status |
|---|---|---|---|---|---|---|
| **Rendering / Explode / UI** | Visual meshes, colors, world transforms, step IDs | Ports, inertia, friction, unused-hole semantics, joint math | **Scene Graph / Instanced Mesh Array** (LDraw/glTF) | $O(V)$ draw | — | ✅ Live ([`index.html`](index.html)) |
| **Inventory / BOM / Cost** | Multiset of `IntrinsicSpec` IDs (+ color if needed) | Poses, connections, geometry, kinematics | **Hash Map / Bag** (`partId → count`) | $O(V)$ | — | ✅ Live (`updateBom`) |
| **Port Typing & Compatibility** | Active/exported ports, connector types, mobilities, chirality | Unused holes, shapes, colors, masses, world coords | **Typed Bipartite Port Graph + DSU** (`fixed` fused) | $O(V + E)$ | **LOD 0** | ✅ Live ([`connectors.js`](connectors.js), [`compiler.js`](compiler.js)) |
| **Dead-Hole Elimination** | Only ports referenced by joints or module exports | Unconnected interior holes on beams/racks | **Decimated Bar Edges** (pin-to-pin) | $O(V + E)$ | **LOD 0** | ✅ Live ([`lod.js`](lod.js)) |
| **DOF / Mobility Analysis** | Condensed rigid bodies, joint types & screw axes | Meshes, unused holes, colors, friction, spring rates | **Quotient Graph + Screw Matrix (Jacobian)** | $O(V + E)$ count; $O(n^3)$ rank | **LOD 0–1** | 🟡 Planar count live; 3D rank open |
| **Static Loop Closure & Clearance** | Link lengths, joint axes, **full physical** capsules/OBBs | Holes, teeth profiles, colors, inertia, dynamics | **BVH / Capsule List + Kinematic Cycles** | $O(V \log V)$ broadphase | **LOD 1** | 🟡 Capsules + joint-gap live; loop sweep open |
| **Real-Time Motion / Animation** | Condensed bodies, joint frames, gear ratios, springs, limits | Visual details, internal fixed pins, non-contacting trim | **SOA Rigid Body Buffers + Sparse Constraints** (XPBD/MuJoCo) | $O(kE)$ per step | **LOD 2** | 🟡 [`engine.js`](engine.js) exists; `worldSpec` wiring open |
| **Swept-Volume Interference** | Joint trajectories + convex hulls / swept capsules | Colors, labels, static fused subgraphs (cached as 1 hull) | **Swept BVH / GJK-EPA Convex Decomposition** | PSPACE-hard general; sampled fast | **LOD 2–3** | ⬜ Open |
| **Load Paths / Bracing / Tooth-Skip** | Support/bracing graph, torque/force ports, material limits | Visual decals, colors, decorative trim | **Bond Graph / Factor Graph / Sparse Statics** | $O(n^3)$ sparse solve | **LOD 3** | 🟡 Unbraced gear flag in `engine.js`; general open |
| **DP Caching / Module Reuse** | `IntrinsicSpec`, relative poses, chirality parity, exports | World poses, colors, labels, build step numbers | **Content-Addressed Hash Table / Merkle DAG** | $O(1)$ lookup | — | ✅ Live ([`compiler.js`](compiler.js)) |
| **Incremental Rebuilds** | Target signatures, prerequisite edges, recipe functions | Unchanged sibling modules | **Incremental Build DAG (`make`-style)** | $O(\Delta \text{DAG})$ | — | ✅ Live (`createBuildGraph`) |
| **Assembly Order / Access** | Insertion vectors, full collision hulls, precedence DAG | Kinematics, springs, gear ratios, inertia | **Precedence DAG + Ray/Sweep Tests** | NP-/PSPACE-hard general | Post-link | ⬜ Deferred (`#5`) |
| **Photo / Intent Synthesis** | Priors + bounded-interface module library + LOD 0–2 oracle | Raw pixel noise once lifted to semantic calls | **Constrained Search / Program Synthesis** | NP-hard general; FPT modular | Inverse | ⬜ Future |

---

## 3. Question & Investigation Tree (`RSM-05.01`–`05.04`)

This separates **what we are investigating**, **what we have certified**, and **what would justify reopening a branch**.

```text
Q0: How do we represent, compose, verify, and synthesize discrete-part mechanisms?
├── Q1 [Representation Gap] Appearance ≠ Affordance (`RSM-03.04`, `RSM-03.05`)
│   ├── Q1.1 How to describe ports & multi-DOF joints declaratively? ──────────► [C1.1]
│   ├── Q1.2 How to separate hashable invariants from mutable instance state? ─► [C1.2]
│   └── Q1.3 How to encode 3D non-planar joints (bevel, ball/CV, spring)? ─────► [OPEN]
│
├── Q2 [Composition & Efficiency] Can we compile & link mechanisms like C? (`RSM-03.04`)
│   ├── Q2.1 Rigid-subgraph condensation + exported boundary symbols? ─────────► [C2.1]
│   ├── Q2.2 Transform/color/label-invariant DP cache with chirality guard? ───► [C2.2]
│   ├── Q2.3 Incremental target/prerequisites/recipe rebuild DAG? ──────────────► [C2.3]
│   └── Q2.4 Parameterized templates (e.g. suspension corner by trackWidth)? ──► [OPEN]
│
├── Q3 [Validity & LOD] What minimal check rejects bad designs fastest? (`RSM-03.08`)
│   ├── Q3.1 Can dead-hole elimination shrink beams without losing clearance? ─► [C3.1]
│   ├── Q3.2 Is this problem finite / what is its complexity class? ───────────► [C3.2]
│   ├── Q3.3 Does a linked closed loop move cleanly across its full sweep? ────► [OPEN]
│   └── Q3.4 How to distinguish true over-constraint from redundant 3D pins? ──► [OPEN]
│
├── Q4 [Execution Gap] How to run compiled objects directly in physics? (`RSM-03.07`)
│   └── Q4.1 Bind condensed `worldSpec` bodies ↔ N Three.js meshes in engine? ─► [OPEN — NEXT]
│
└── Q5 [Buildability & Recovery] (Deferred until Q1–Q4 hold)
    ├── Q5.1 Topological assembly order & physical insertion vectors? ─────────► [DEFERRED]
    └── Q5.2 Lift photo/manual/prompt → modular LBL program? ──────────────────► [DEFERRED]
```

### Cross-Branch Relationships (`RSM-05.03`)
* `Q2.2` *(DP chirality guard)* **depends on** `Q1.2` *(`IntrinsicSpec` / `InstanceState` split)*.
* `Q3.1` *(LOD 0 dead-hole elimination)* **refines** `Q1.1` *and* **constrains** `LOD 1` *(capsule must keep full physical length)*.
* `Q4.1` *(`worldSpec` → `engine.js`)* **blocks** `Q3.3` *(motion-sweep verification)* and the 8×8 suspension-corner milestone.
* `Q3.4` *(3D constraint rank)* **shares an underlying mechanism with** `Q1.3` *(screw/Plücker joint representation)*.

---

## 4. Certificates (`RSM-01.04`, `RSM-10.08`)

> A Certificate records *what was established*, *the evidence*, *assumptions/limits*, and *when to reopen the branch*.

| ID | Status | Claim Established | Evidence / First-Hand Source | Validity Envelope & Reopening Condition |
|---|---|---|---|---|
| **C1.1** | Certified (2D/basic) | Typed ports (`hole`, `pin-shaft`, `axle-shaft`, `axle-bore`, `gear-teeth`, `rack-teeth`, `worm-thread`, `mount`) validate `fixed`, `revolute`, and `rolling` joints cleanly. | [`connectors.js`](connectors.js), [`test/compiler.test.mjs`](test/compiler.test.mjs) (6/6 passing) | Valid for current catalog; **reopen** for ball/CV/universal/spring-damper 3D joints (`Q1.3`). |
| **C1.2** | Certified | Splitting `IntrinsicSpec` vs. `InstanceState` keeps DP hashes clean of pose/color/label noise while isolating chiral parity. | [`compiler.js`](compiler.js) `splitPartStruct`, `canonicalSignature` test | **Reopen** if material stiffness/friction classes or tolerances affect equivalence. |
| **C2.1** | Certified | DSU condensation over `fixed` joints fuses rigid subgraphs while preserving active DOF joints and exported boundary ports. | [`compiler.js`](compiler.js) `compileModule`/`linkModules`; live preset `17 parts → 13 bodies` | **Reopen** if articulated submechanisms need reduced-order transfer functions (beyond rigid condensation). |
| **C2.2** | Certified | Relative-frame hashing hits the DP cache across translations, rotations, recolors, and relabels; opposite chiral parity never collides. | [`test/compiler.test.mjs`](test/compiler.test.mjs) | Does not yet canonicalize arbitrary **part ID renaming** (graph isomorphism). **Reopen** if AI/human authors rename internal IDs frequently. |
| **C2.3** | Certified | `make`-style Build DAG rebuilds only invalidated targets and downstream dependents, and rejects cycles. | [`compiler.js`](compiler.js) `createBuildGraph`, unit tests | Assumes acyclic recipes; **reopen** for bidirectional load/equilibrium feedback loops across modules. |
| **C3.1** | Certified (LOD 0–3 scaffold) | Dead-hole elimination strips unused ports while keeping full physical capsules for swing clearance and flagging gears/overhangs for LOD 3. | [`lod.js`](lod.js), [`test/compiler.test.mjs`](test/compiler.test.mjs) | Valid for current catalog; **reopen** for 3D swept-volume checks (`Q3.3`). |
| **C3.2** | Derived (theoretical) | Forward LOD 0 checks are $O(V+E)$; general closed-loop continuous motion/clearance is PSPACE-complete; synthesis is NP-hard, made practical by quantized ports + bounded-interface FPT modularity + early-outs. | Standard complexity theory + project architecture | Re-evaluate empirical pruning ratios on an 8×8 suspension corner. |
| **C3.3** | Certified (2D analytical) | Coarse stability `landscapeSweep` samples initializations, computes violation energy & gradient $|dE/d\theta|$, and selectively flags only near-singularity/infeasible windows for LOD 2/3 refinement. | [`lod.js`](lod.js) `landscapeSweep`, unit tests | Analytical triangle closure only; **reopen** for 3D spatial loop sweeps. |
| **C3.4** | Certified (LOD 1→2 broadphase) | Conservative `lazyUnpackCheck` inflates shallow capsule radii (`realRadius + inflation`) for zero false negatives, emits speculative dirty flags only on overlaps, and lazily unpacks flagged pairs to resolve false alarms vs. confirmed collisions. | [`lod.js`](lod.js) `lazyUnpackCheck`, unit tests | Static segment-to-segment distance only; superseded for trajectories by `C3.5`. |
| **C3.5** | Certified (headless swept clearance) | `sweptClearanceCheck` runs conservative capsule broadphase across a full motion stroke (`t ∈ [0,1]`), catching `shockOffsetZ=0` clipping `upper-arm` in ~1.4 ms and proving `shockOffsetZ=24` clears throughout `[-14, +14]`. | [`lod.js`](lod.js), [`engine.js`](engine.js) `solveWishboneCorner`, unit tests (12/12 passing) | Sampled capsule sweep; **reopen** if exact continuous GJK or full tire/chassis envelope is needed. |
| **C4.1** | Certified (binding) | Closed 8-part parallelogram 4-bar compiles to **4 condensed bodies + 4 revolute joints = exact `1 DOF`**, binds to meshes with zero drift via `bindCompiledWorld`, and fixed a real stud-unit bug (`-offset * pitch` → `-offset`) in `connectors.js`. | [`engine.js`](engine.js), [`connectors.js`](connectors.js), unit tests | Next: step live constraints (`engine.step`) directly on bound compiled worlds. |
| **C5.1** | Certified (LBL 0.2 IR) | Homoiconic pure-data Machine IR (`ir.js`) runs **4-bar, 2-loop Walking Leg, and coupled Willis planetary + open differential** through **ONE `evaluateMachine()` loop** using 4 fixed primitives (`distance`, `ratio`, `actuator`, `weld`) with zero `eval` or per-machine JS. | [`ir.js`](ir.js), [`test/ir.test.mjs`](test/ir.test.mjs) | Promoted to full 3D `[x,y,z]` in `C5.2`. |
| **C5.2** | Certified (3D IR + Sliders) | `solveDistanceConstraints` & `ir.js` promoted to full **3D `[x,y,z]`** with radial-plane `azimuth` drivers, powering pure-data **`DELTA_ROBOT_SPEC`** at **`0.000u` residual** with auto-generated interactive sliders (`Arm A`/`B`/`C`/`Auto`). | [`engine.js`](engine.js), [`ir.js`](ir.js), [`index.html`](index.html), [`test/ir.test.mjs`](test/ir.test.mjs) | Extended with live IR remixing & CEGAR glow in `C5.3`. |
| **C5.3** | Certified (Live IR Remix + CEGAR Glow) | Added `λ Edit IR` modal (`mountIRMachine`) for live JSON spec validation & hot-reloading with plain-language error feedback, plus per-frame SAP/CEGAR clearance highlighting (`amber` tight / `red` clip / `✓ clear`). | [`index.html`](index.html) | Next natural research branch: **L4 coupled dynamics** (gravity, ground contact, torque limits). |
| **C6.1** | Certified (1-core benchmark) | **SAP broadphase** prunes **99.8%** of 1,000-part swept pairs (`4.995M → 9,990` checks in **19.6 ms**); **Walking Leg IR** runs **29,922 solves/sec**; **12-stage gears** exact to `3e-14`; **FABRIK** converges **64-link chain** (`2.60 → 0.049`, `4.19 ms`). | [`lod.js`](lod.js) `sweepAndPrune`, [`engine.js`](engine.js) `solveChainFABRIK`, unit tests (23/23 passing) | Bottleneck shifts from FLOPS to convergence on `N ≥ 256` chains and inverse search (`#4`, deferred). |

---

## 5. Borrowed Foundations & Analogies (`RSM-03.09`, `RSM-10.11`)

| Domain / Tool | What corresponds & what we borrow | What does NOT transfer |
|---|---|---|
| **Formal Verification (CEGAR) & Fat Broadphase** | Conservative over-approximation (fatter thickness, wider motion envelope) guarantees zero false negatives; speculative dirty flags lazily unpack *only* colliding subtrees | Direction of conservatism must flip per property (fatter for collision, looser for reach, weaker for load) |
| **Computational Biology (Protein / Cell Multi-Scale)** | Coarse-grained sweep over initializations (`landscapeSweep`) to map stability basins & energy gradients before selectively refining uncertain subparts/windows | Molecules obey stochastic thermal ensembles; LEGO mechanisms are deterministic rigid/compliant assemblies |
| **C Compiler / Linker + `make`** | `.c` submechanisms → `.o` condensed objects → symbol-checked linking → incremental Build DAG invalidation | Mechanical coupling can be bidirectional under load (unlike pure acyclic code builds) |
| **Game Physics LOD** | Cheap broadphase/capsule filters before expensive narrowphase/mesh checks | Overhanging "unused" beam holes still collide during swing |
| **URDF / SDF / MuJoCo / XPBD** | Explicit joint frames, welded link condensation, unified iterative constraint solving | LEGO has discrete quantized ports & snap grammars instead of arbitrary continuous CAD meshes |
| **Bond Graphs** | Power-port abstraction (effort/flow) for load/torque propagation | Bond graphs drop 3D geometry & collision completely |
| **LDraw / glTF** | Surface mesh rendering only | Zero semantic port, mobility, or load information |

---

## 6. Maintenance Rule (`RSM-10.08`, `RSM-10.13`)
* Keep this file updated as each `[OPEN]` branch produces a Certificate (`C`).
* Before adding a new universal solver or representation stage (`RSM-07`), name the **actual obstruction** it solves and verify that an existing projection/LOD stage cannot already handle it (`RSM-10.09`).
* Apply **`REM-01.01` ("What do we actually need?")**: rank new work by practical utility over failure cost × nuisance × realistic failure rate, and build the cheapest "coal mine canary" to measure real failure modes before generalizing.

---

## 7. REM Utility Matrix (`REM-01.01`, `REM-01.02`, `REM-04.02`)

Partially ranked by:
$$U \approx \frac{\text{benefit} \times \text{success rate}}{\text{failure cost} \times \text{nuisance/irritability} \times \text{realistic failure rate}}$$

| Capability | Realistic Failure Mode if Missing | Nuisance / Cost | 80–95% Stopping Point ("Good Enough") | Priority |
|---|---|---|---|---|
| **Live `worldSpec` → `engine.js` binding (`Q4.1`)** | Compiler looks clever on paper but nothing actually moves together in the 3D scene ("locally brilliant, globally stupid", `REM-01.05`) | **Very High** | One condensed multi-part rigid group drives *N* meshes together while revolute joints articulate in real time | **#1 — Canary** |
| **Visible, copyable LOD / Build report (`REM-04.02`)** | Button fails silently or shows opaque toast; user can't tell *what* stripped/failed or paste it to an LLM | **High** | Compact, plain-language failure/LOD report available in **Diagnostics** with one-click copy | **#2** |
| **3D spatial joints (bevel/ball/spring) (`Q1.3`)** | Planar 2D workbench cannot express a real suspension corner or steered axle | **High** | Add `ball` (3-DOF), `universal` (2-DOF), `spring` (compliant prismatic) ports + minimal testbed | **#3** |
| **Swept-volume clearance over motion (`Q3.3`)** | Legally connected links clip right through the chassis mid-swing | **Medium-High** | Sampled capsule-vs-capsule distance across joint sweep (no full exact continuous GJK required for 90% utility) | **#4** |
| **Parameterized module templates (`Q2.4`)** | Manual copy-paste for left/right/front/rear variants | **Medium** | Simple param object → Build DAG recipe | **#5** |
| **Assembly order / insertion DAG (`Q5.1`)** | Valid assembly traps an inner pin behind an outer beam | **Low (for now)** | Deferred until mechanisms actually build and move (`#5`) | **Deferred** |

---

## 8. Pairwise Abstraction Compatibility Matrix (`REM-07.02`)

Auditing whether a **cheaper projection (row)** can safely feed or stand in for a **downstream consumer (column)**:

| Source \ Consumer | Render / UI | LOD 0 Typing / DOF | LOD 1 Envelope / Gap | LOD 2 Live XPBD | LOD 3 Bracing / Stress |
|---|---|---|---|---|---|
| **LDraw Mesh** | **Admissible** (exact look) | **Inadmissible** (no ports) | **Conditional** (slow bbox only) | **Inadmissible** (no joints) | **Conditional** (visual check only) |
| **Active-Port Graph (dead holes stripped)** | **Inadmissible** (missing geometry) | **Admissible** (minimal!) | **Inadmissible** (loses overhangs!) | **Conditional** (needs rigid poses) | **Inadmissible** (loses support spans) |
| **Full-Extent Capsule List** | **Inadmissible** (coarse shapes) | **Inadmissible** (no port types) | **Admissible** (minimal!) | **Conditional** (collision proxy only) | **Unresolved** (needs force paths) |
| **Condensed `worldSpec` (DSU rigid groups)** | **Conditional** (needs mesh-binding table `Q4.1`) | **Admissible** (quotient graph) | **Conditional** (needs full member capsules) | **Admissible** (minimal!) | **Conditional** (needs uncondensed internal loads) |
| **Bond Graph / Power Ports** | **Inadmissible** (no 3D) | **Conditional** (DOF flow only) | **Inadmissible** (no geometry) | **Conditional** (1D drivetrain only) | **Admissible** (minimal!) |

> Key engineering takeaway (`REM-07.02` & `RSM-03.05`): **no single representation is Admissible everywhere.** Trying to force LDraw meshes to do typing/DOF or forcing stripped bar edges to do collision checks creates systemic friction (`REM-01.02`).

---

## 9. Anti-Whackamole Generalization Playbook (`RSM-03.04`, `REM-01.05`)

Instead of writing a bespoke solver every time we add a cool part (differential, planetary, rack, worm, steering), collapse them into **4 universal primitives**:

| Universal Primitive | Equation / Rule | Mechanisms It Replaces (zero special cases!) | Solver in Repo |
|---|---|---|---|
| **1. Rigid Weld (Quotient)** | DSU equivalence class over `fixed` joints | Stacked beams, pinned subframes, gears locked on axles | [`compiler.js`](compiler.js) `compileModule` |
| **2. Joint Frame (Kinematics)** | Point/axis/ball alignment (`pin`, `hinge`, `ball`, `ujoint`) | 4-bar linkages, double wishbones, knuckles, N-joint arms | [`connectors.js`](connectors.js), [`engine.js`](engine.js) |
| **3. Linear Ratio (`Σ cᵢ xᵢ = b`)** | Iterative Gauss–Seidel relaxation + per-constraint residual | **Gear trains, Willis planetary, open differentials, rack-and-pinion, worm drives, multi-axle transfer cases** | [`engine.js`](engine.js) `solveLinearConstraints` |
| **4. Conservative Envelope (CEGAR)** | Fattening margin $\epsilon$ + lazy unpack + trajectory sweep | Static collisions, overhanging beam clearance, shock-through-arm clipping | [`lod.js`](lod.js) `lazyUnpackCheck`, `sweptClearanceCheck` |

> **Why this kills whackamole:** Adding a **new drivetrain part** (e.g., a 2-speed gearbox or Torsen diff) only requires declaring its **ports** and its **linear ratio row** `Σ cᵢ xᵢ = b`. Over-constrained loops automatically fail loudly with `converged: false` and the exact offending `unmetConstraints`.


