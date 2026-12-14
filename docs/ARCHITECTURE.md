# Architecture

FluidDynamics is a set of small static libraries with a strict dependency direction. Each
module only knows about the modules below it, and the linker enforces it (every target lists
its dependencies explicitly in `CMakeLists.txt`).

```mermaid
graph BT
  core["core<br/>math · SIMD · Status/Result · JobSystem"]
  skeleton["skeleton<br/>Skeleton · Pose · BoneMask · ModifierPipeline"]
  anim["anim<br/>clips · blending · additive · layers · state machine"]
  attach["attach<br/>sockets · attachment hierarchy"]
  ik["ik<br/>two-bone · FABRIK · CCD · limits · IKRig"]
  procedural["procedural<br/>springs · ground · feet · balance · lean · warp · aim"]
  physics["physics<br/>XPBD ragdoll · physical animation"]
  interaction["interaction<br/>grips · fingers · two-handed"]
  retarget["retarget"]
  motion["motion<br/>motion matching"]
  io["io<br/>built-in rigs and clips"]
  skeleton --> core
  anim --> skeleton
  attach --> skeleton
  ik --> skeleton
  procedural --> ik
  physics --> procedural
  interaction --> ik
  interaction --> attach
  retarget --> anim
  motion --> anim
  motion --> procedural
  io --> anim
```

The demo (`demo/`) and benchmarks (`bench/`) sit on top and are the only places that know about
windows, OpenGL or timing. The framework has no third-party dependencies.

## One frame for one character

```mermaid
flowchart LR
  A["Input / AI"] --> B["LocomotionController<br/>(springs, trajectory)"]
  B --> C["LayerStack.evaluate<br/>state machine, blend spaces,<br/>masked + additive layers"]
  C --> D["local_to_model"]
  D --> E["ModifierPipeline.run<br/>warp → lean → balance → feet<br/>→ IK rig → aim → grips → physics"]
  E --> F["AttachmentSystem.update<br/>weapons, props, hierarchies"]
  F --> G["Render / skinning"]
```

* **Authored motion first.** Clips, blend spaces and state machines produce a *local* pose (each
  bone relative to its parent).
* **Procedural systems second.** Everything that adapts the pose to the world is a
  `PoseModifier` run by one `ModifierPipeline`, in priority order, on a `PoseContext` that holds
  the local pose, the matching model-space pose and the character's world transform.
* **Attachments last.** Sockets are read from the final pose, so a rifle in the hand can never
  lag an IK correction or a physics reaction by a frame.

## Key design decisions

| Decision | Why | Where |
| --- | --- | --- |
| Bones stored parents-first | One forward pass computes model space; no recursion; subtrees are contiguous ranges after the root | `skeleton.hpp` |
| Every procedural system is a `PoseModifier` | One integration point; ordering, weights, rotation caps and NaN-rollback are handled once, not per system | `modifier.hpp` |
| Pipeline guards | Modifiers can be enabled/weighted/reordered at runtime; a modifier producing non-finite output is reverted and counted; per-bone rotation change can be capped | `ModifierPipeline::run` |
| IK solvers work in model space and write both local and model poses | Solvers compose with each other and with the pipeline without hidden state | `ik/` |
| No assumption of identity bind rotations | Real rigs from DCC tools have arbitrary bone axes; every test runs on two bind styles | `io/test_rigs.hpp` |
| Springs with exact integration, parameterised by half-life | Frame-rate independent, unconditionally stable, deterministic, easy to tune | `procedural/spring.hpp` |
| Particle (XPBD) ragdoll rather than rigid bodies | Dependency-free, deterministic, cheap; partial weights give powered-ragdoll behaviour | `physics/` and [decisions](DECISIONS.md) |
| Per-frame code never allocates | Validated by `alloc/` test and the benchmark (0 allocations over 480/600 frames) | `tests/test_alloc.cpp` |
| Errors as values | `Status`/`Result<T>` from set-up code; per-frame code reports through result structs | `core/status.hpp` |

More detail and the alternatives considered are in [DECISIONS.md](DECISIONS.md).

## Conventions

* Right-handed, **+Y up**, characters face **+Z**, left side at **+X**, metres, radians.
* `Quat` is (x, y, z, w); `a * b` applies `b` first. `Transform` composes rotation and scale
  independently (no shear), like most engines. `Mat4` is column-major and used only at the
  boundaries.
* Joint limits are expressed relative to the bone's bind local rotation, in the bone's bind
  frame.

## Threading

Characters are independent, so the unit of parallel work is a character (or a batch of them).
`JobSystem::parallel_for` splits an index range into fixed chunks; each character only writes
its own state, so results are bit-identical whatever the thread count (the benchmark checks
this on every run: up to 7.7x faster at 1024 characters on 12 threads). Shared data (skeletons,
clips, motion databases, ground) is read-only during the frame.

## Determinism

* No fast-math; `-ffp-contract=off` so the compiler cannot fuse multiply-adds differently
  between builds.
* Fixed internal physics step and iteration counts; time beyond `max_steps_per_update` is
  dropped rather than spiralling.
* No unordered containers on the frame path; stable ordering everywhere (insertion sort by
  priority).
* Results are deterministic for a given build. SIMD and scalar paths agree to ~1e-6 but are not
  bit-identical to each other (different summation order); a build uses one path consistently.

## Memory

* A pose is `bones x 40 bytes` (50-bone humanoid: 2000 B). Clips, skeletons and motion
  databases are shared, read-only data.
* A fully equipped character instance (state machine, layers, every modifier, ragdoll) is about
  32 KiB after warm-up, and then performs **zero** heap allocations per frame.

## Error handling

Set-up functions validate input and return `Status` or `Result<T>` with a code and message
(duplicate bone names, cycles, bad chains, mismatched sizes, non-finite data...). Per-frame
functions never throw; they report through `SolveResult`, `ModifierReport` and debug structs.
`validate_pose` / `sanitize_pose` are available for defensive checks at system boundaries.
