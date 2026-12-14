# Research notes

What existing engines and papers do, what we took from them, and where FluidDynamics differs.

Deep dives, each ending in a recommended design, acceptance tests and references:

* [Hands and grips](hands.md) — grasp types, pose libraries, finger contact, reaching
* [Feet and terrain](feet_and_terrain.md) — foot locking, contact curves, stride warping, stairs, balance
* [Physical animation](physical_animation.md) — joint limits, PD motors, stumbling, falling, get-up
* [Authoring and the quality bar](authoring_and_quality.md) — inertialization, clip data, tuning, record and replay

The measured gap and the resulting plan are in [QUALITY.md](../QUALITY.md).
The goal is not to copy any implementation but to understand the trade-offs and leave room for
the next step.

## The idea we are following

Large open-world games are moving from "one authored animation per situation" to a foundation
where a smaller set of authored motion is continuously adapted at runtime: feet find the ground,
hands find handles, bodies lean, react to hits and recover. Public discussion of recent
Rockstar titles (and the GTA VI trailers) centres on exactly this kind of interconnected,
context-aware movement. No technical details of those systems are public; FluidDynamics takes
the philosophy — one shared foundation that every system plugs into — not an implementation.

## Engines

### Unreal Engine 5
* **Animation Blueprint / AnimGraph** — node graph evaluating state machines, blend spaces,
  "layered blend per bone" (bone-mask layering), cached poses and linked layers. Very flexible,
  but logic lives in editor graphs per character.
* **Control Rig, IK Rig, IK Retargeter** — in-engine rigging with solvers (including a
  position-based full-body IK solver) and retargeting between rigs through chain mapping.
* **Animation Warping** — orientation warping, stride warping and slope warping adapt locomotion
  to direction, speed and terrain without new clips.
* **Inertialization** — transitions that start the new pose immediately and decay the offset
  from the old one, instead of evaluating both clips during a cross-fade.
* **Pose Search (motion matching)** — database search over pose + trajectory features, shown in
  the Game Animation Sample project.
* **Physical Animation Component** — drives simulated bodies towards the animated pose with
  per-body strength profiles (partial ragdolls, hit reactions).

*Taken:* layered blending with masks, orientation warping, the separation between "what the
animation says" and "how physics drives towards it". *Different:* we keep the evaluation core a
plain C++ pipeline with fixed guarantees (order, weights, rollback) rather than per-character
graphs; graphs can be built on top.

### Unity
* **Mecanim** — Animator Controller state machines, blend trees, layers with Avatar Masks,
  humanoid retargeting through a canonical "Avatar".
* **Animation Rigging package** — runtime constraints (Two Bone IK, Chain IK based on FABRIK,
  Multi-Aim, Damped Transform...) evaluated through Animation C# Jobs.
* **Kinematica** — an experimental motion-matching package, later discontinued.

*Taken:* constraints as small composable units with a weight each. *Different:* we do not force
a canonical humanoid; retargeting maps bones by name and works on any rig shape, including
creatures.

## Techniques

### Inverse kinematics
* **Analytic two-bone** (law of cosines) is exact and cheap; the hard parts are the bend plane
  (pole vectors, straight limbs) and the snap at full extension — handled here with a pole roll
  about the root–target axis, a fallback bend hint and a soft-reach curve.
* **CCD** — Wang & Chen, *A combined optimization method for solving the inverse kinematics
  problem of mechanical manipulators*, IEEE Trans. Robotics and Automation, 1991; popularised
  for characters by C. Welman, *Inverse Kinematics and Geometric Constraints for Articulated
  Figure Manipulation*, MSc thesis, Simon Fraser University, 1993. Rotational, so joint limits
  fit naturally; converges slowly near full extension (see benchmarks).
* **FABRIK** — A. Aristidou and J. Lasenby, *FABRIK: A fast, iterative solver for the Inverse
  Kinematics problem*, Graphical Models 73(5), 2011. Positional, converges in a few iterations;
  rotation limits need extra work (we finish limited solves with limit-aware CCD sweeps).
* **Jacobian methods** — S. R. Buss, *Introduction to Inverse Kinematics with Jacobian Transpose,
  Pseudoinverse and Damped Least Squares methods*, 2004. The basis for full-body solvers;
  planned.

### Blending and transitions
* Quaternion nlerp vs slerp: nlerp is commutative-friendly for N-way blends and cheap; slerp
  gives constant angular velocity. We blend with nlerp and accumulate N-way blends in one
  hemisphere.
* **Inertialization** — D. Bollo, *Inertialization: High-Performance Animation Transitions in
  Gears of War*, GDC 2018. Planned as an alternative to cross-fades.

### Springs
* Critically damped springs with closed-form integration parameterised by half-life, as
  collected in D. Holden, *Spring-It-On: The Game Developer's Spring-Roll-Call* (2021). Used for
  every kind of smoothing here and for trajectory prediction.

### Motion matching
* M. Büttner and S. Clavet, *Motion Matching — The Road to Next Gen Animation*, Nucl.ai 2015;
  S. Clavet, *Motion Matching and The Road to Next-Gen Animation*, GDC 2016.
* D. Holden, M. Kanoun, M. Perepichka, T. Popa, *Learned Motion Matching*, SIGGRAPH 2020 — shows
  how to shrink the database with networks; useful later for memory.
* D. Holden, T. Komura, J. Saito, *Phase-Functioned Neural Networks for Character Control*,
  SIGGRAPH 2017 — the neural alternative.

What we implemented: per-group normalised features (trajectory positions/directions, foot
positions/velocities, hip velocity), brute-force SIMD search with early-out, and a matcher that
cross-fades on switches. Measured: 0.6 µs to search 144 frames, 236 µs for 57,600 frames. A
k-d tree or the AABB acceleration described in the learned-motion-matching work becomes
worthwhile beyond ~10^5 frames. Lesson from our tests: with little transition data, pose terms
can trap the matcher in the current clip; trajectory weights must dominate for responsiveness.

### Physics-based animation
* M. Müller, B. Heidelberger, M. Hennix, J. Ratcliff, *Position Based Dynamics*, 2007, and
  M. Macklin, M. Müller, N. Chentanez, *XPBD: Position-Based Simulation of Compliant Constrained
  Dynamics*, MIG 2016 — the solver behind our ragdoll.
* NaturalMotion's *euphoria* — behaviour-driven active ragdolls used in several Rockstar titles:
  the reference for "physically believable reactions that recover".
* X. B. Peng, P. Abbeel, S. Levine, M. van de Panne, *DeepMimic*, SIGGRAPH 2018 — learned
  controllers that track motion capture in simulation; a long-term direction, not a near-term
  dependency.

## Open-source libraries reviewed

| Library | What it is | Decision |
| --- | --- | --- |
| ozz-animation | Runtime skeletal animation with SoA SIMD sampling/blending (MIT) | Reference for data layout; not a dependency (we need tighter integration with modifiers) |
| ACL (Animation Compression Library) | High-quality clip compression (MIT) | Candidate for the planned compression work |
| cgltf | Single-header glTF 2.0 parser (MIT) | Planned for the optional glTF importer |
| Jolt Physics | Rigid-body physics (MIT) | Candidate rigid-body back end behind the ragdoll interface |
| GLFW, Dear ImGui | Window/input, immediate-mode UI (zlib / MIT) | Used by the demo only |
| doctest / Catch2 | Test frameworks | Not needed: a 100-line harness covers our use |

## Where FluidDynamics goes further

* **One pipeline for every procedural system** with built-in conflict handling (priority, weight,
  rotation caps, automatic rollback of non-finite results).
* **Rig-agnostic by test**: every system is tested on two bind conventions and on a quadruped.
* **Zero allocations per frame**, checked by a test rather than promised.
* **Determinism** across thread counts, checked on every benchmark run.
