# Roadmap

Status meanings, strictest last:

| Status | Meaning |
| --- | --- |
| Planned | Designed or listed, no code yet |
| In Progress | Code exists but is incomplete |
| Implemented | Complete code, compiles, not yet covered by automated tests |
| Tested | Automated tests pass on GCC, Clang and MSVC, and under ASan + UBSan |
| Validated | Tested, **and** measured or checked against an independent reference: benchmark accuracy/stability numbers, the zero-allocation check, the mutation check, or visual review in the debugger |

Nothing is marked Tested because it compiles; nothing is marked Validated without a number or a
picture behind it. Evidence is linked where it exists.

## Phase 1 — Foundation

| Feature | Status | Evidence |
| --- | --- | --- |
| CMake project, per-module static libraries, strict warnings | Validated | GCC 16 / MSVC 2026 / Clang 21 warning-free with warnings as errors |
| Vec3 / Quat / Transform / Mat4, swing-twist, slerp/nlerp | Validated | `core/` tests (~9k checks); quaternion-product mutation caught |
| SIMD (SSE2) kernels with scalar reference | Validated | equality tests; [benchmarks](BENCHMARKS.md): 1.5x blend, 2–3x search |
| Skeleton (validated build, parents-first), local/model evaluation | Validated | `skeleton/` tests on two bind styles |
| Status / Result error handling | Tested | `core/status` tests |
| JobSystem (deterministic parallel_for) | Validated | tests + benchmark: bit-identical results, 7.7x at 1024 characters |

## Phase 2 — Core animation

| Feature | Status | Evidence |
| --- | --- | --- |
| Keyframed clips (per-channel, step/linear, looping) | Tested | `anim/clip` tests |
| Weighted blending, N-way accumulation | Validated | SIMD vs scalar equality; hemisphere mutation caught |
| Additive animation | Tested | round-trip and transfer tests |
| Per-bone masks (subtree, ramped) | Tested | `skeleton/bone masks`, layer tests |
| Layer stack (override/additive, timed weight blends) | Tested | `anim/layer stack` |
| Upper/lower body separation | Tested | masked override test |
| State machine with cross-fades, phase sync, pop-free interruption | Tested | `anim/state machine` |
| Phase-synchronised 1D blend space | Tested | `anim/blend space 1D` |
| Sockets and attachments (hierarchies, grips, inheritance flags, generational handles) | Validated | `attach/` tests; grip-inversion mutation caught |
| Attachment stability through blending + IK | Validated | 200 random blended/IK'd poses, grip frames exact to 1e-4 |
| Inertialization blending | Planned | — |
| Root motion extraction | Planned | — |
| Animation compression | Planned | — |

## Phase 3 — Inverse kinematics

| Feature | Status | Evidence |
| --- | --- | --- |
| Two-bone IK (pole, soft reach, bend hint, tip rotation, weight) | Validated | max error 9.5e-6 m over 20k targets; knee-bend mutation caught |
| FABRIK (pole) | Validated | 100% convergence, mean 5 iterations on an 8-segment chain |
| CCD (damping) | Validated | 98.4% within 200 iterations |
| Joint limits (hinge, cone + twist) | Validated | limits hold for every solve in tests; FABRIK+limits 82.5%, CCD+limits 85.9% converged ([why not 100%](BENCHMARKS.md#ik)) |
| IKRig: multiple goals, priorities, passes, world/model space | Tested | `ik/rig` test |
| Visual debugging of chains/targets | Validated | debugger IK scene: identical error/iteration readouts from GCC and MSVC builds ([screenshot](images/demo_ik.png)) |
| Full-body (Jacobian / position-based) solver | Planned | — |

## Phase 4 — Procedural movement

| Feature | Status | Evidence |
| --- | --- | --- |
| Critically damped springs | Validated | frame-rate independence test; spring mutation caught |
| Locomotion controller with exact trajectory prediction | Tested | prediction vs stepping test |
| Foot placement (ground rays, pelvis drop, slope alignment, easing) | Validated | ledge/hole/slope tests; pelvis mutation caught; 20k-frame stability run |
| Terrain adaptation (heightfield, stairs, slopes, bumps) | Tested | ground query tests |
| Balance (COM vs support polygon, planted re-solve) | Tested | balance test |
| Lean into acceleration, orientation warping | Tested | `procedural/lean and orientation warp` |
| Procedural aim (spread over spine, limited) | Tested | aim test |
| Stride warping / speed-matched playback | Planned | — |

## Phase 5 — Physical animation

| Feature | Status | Evidence |
| --- | --- | --- |
| XPBD particle ragdoll (ground, spheres, capsules, friction) | Validated | settles to 0.01 m/s, 0.08 mm bone-length error; XPBD-sign mutation caught |
| Partial ragdoll (per-bone weights, powered drive) | Tested | loose-arm test |
| Impact reactions with recovery | Validated | hit/recover test; stability runs (0 invalid poses in 20k frames) |
| Physics/animation blending | Tested | zero-weight identity test, recovery test |
| Determinism | Tested | bit-identical repeat runs, frame spikes, huge impulses |
| Rigid-body back end (Jolt or similar) | Planned | — |
| Two-way character ↔ dynamic object interaction | Planned | — |

## Phase 6 — Advanced systems

| Feature | Status | Evidence |
| --- | --- | --- |
| Grips on cylinder handles, finger curl to contact | Tested | `interaction/` tests (0.00 mm contact error) |
| Grip controller (grab/release blends, two-handed, zero-lag bone targets) | Tested | `interaction/` tests |
| Retargeting (proportions, bind styles, missing bones, clip resampling) | Tested | `retarget/` test |
| Retargeting between different bind poses (A-pose ↔ T-pose) | Planned | — |
| Motion matching (features, normalisation, SIMD search, cross-fading matcher) | Tested | `motion/` tests on a synthetic database; search mutation caught |
| Motion matching on real motion-capture data | Planned | needs a licensed dataset |
| Motion matching and retargeting scenes in the debugger | Planned | — |
| Quadruped test rig with more bent legs | Planned | today's rig is almost straight-legged; the creature scene lowers the body to keep feet in reach |
| glTF skeleton / clip import (cgltf) | Planned | — |
| Zero per-frame allocation | Validated | `alloc/` test and benchmark (0 allocations in steady state) |

## Tooling

| Item | Status | Evidence |
| --- | --- | --- |
| Unit, regression and edge-case tests (11 suites, 60 cases, ~22k checks) | Validated | mutation check: 8/8 injected defects caught |
| ASan + UBSan | Validated | GCC 15 and Clang 21 on Linux: clean |
| cppcheck | Validated | clean (warning, performance, portability) |
| clang-tidy | In Progress | configured (`.clang-tidy`) and in CI; the Windows clang-tidy builds on the dev machine crash at start-up, so it has not run locally |
| Benchmarks (accuracy, convergence, cost, scaling, memory, stability) | Validated | [BENCHMARKS.md](BENCHMARKS.md) |
| CI (GitHub Actions) | Implemented | workflow written; not yet run because the repository has no remote |
| Visual debugger (4 scenes, tuning panels, deterministic capture mode) | Validated | GCC and MSVC builds warning-free; captures reproduce run metrics (rifle-hand IK 0.0 mm, creature legs ≤ 2 mm, 0 pipeline faults); mouse/keyboard interaction only smoke-tested |
