# Decision records

Short records of the choices that shape the framework: what was decided, what else was
considered, and what would make us revisit it.

## 001 — One modifier pipeline for every procedural system

**Decision.** IK, foot placement, balance, lean, orientation warping, aim, grips and physical
animation all implement `PoseModifier` and run in one `ModifierPipeline`.

**Alternatives.** Hard-wired call order per game (fast to start, impossible to reuse); a full
node graph like an engine AnimGraph (flexible, but a large editor-driven system).

**Why.** Conflicts between procedural systems are the main source of unstable results. Handling
order, weight blending, rotation caps and non-finite rollback once, in one place, means every new
system gets those guarantees for free. A node graph can be layered on top later; the pipeline is
the evaluation core either way.

**Revisit if** systems need to run on partial poses in parallel (a graph scheduler would then
own the order).

## 002 — No third-party dependencies in the framework

**Decision.** The framework uses only the C++20 standard library. Tests use a 100-line in-house
harness; the demo is the only target that fetches libraries (GLFW and Dear ImGui).

**Alternatives considered.** doctest/Catch2 for tests; ozz-animation for sampling/blending;
Jolt Physics for ragdolls; cgltf for glTF import.

**Why.** The framework is meant to drop into any engine and toolchain, including consoles and
embedded targets where every dependency is a porting cost. The pieces we need are small. The
libraries above remain good options at the edges: cgltf for a glTF importer (planned, in an
optional `io` target), Jolt as an alternative physics back end behind the ragdoll interface.

## 003 — Model-space IK solvers that write local and model poses

**Decision.** Every solver takes model-space targets and edits the local pose and the cached
model pose together.

**Why.** Solvers can be chained (balance re-solves legs after moving the hips; grips solve arms
after aim turned the spine) without recomputing whole skeletons between them, and nothing
depends on bind orientations.

**Known limit.** Overlapping goals are solved sequentially (with optional extra passes), not by
a single full-body optimiser. A Jacobian / position-based full-body solver is on the roadmap.

## 004 — XPBD particle ragdoll rather than a rigid-body engine

**Decision.** Physical animation uses one particle per joint, rigid bone-length constraints,
soft bend constraints and ground/sphere/capsule collisions, solved with XPBD at a fixed step.
Each particle has a physics weight; partially weighted particles are driven towards their
animated offset from their simulated parent (a powered ragdoll).

**Alternatives.** Rigid bodies with joint motors (PhysX / Jolt / Unreal's Physical Animation
Component style).

**Why.** No dependency, deterministic, a few microseconds per character, and easy to blend per
bone. Driving towards the animated offset from the *simulated parent* (not the world position)
was chosen after measuring the world-space version: when the chest was shoved, the neck and head
springs fought towards world targets across a 10 cm link and the neck flipped up to 1.3 rad per
frame. With relative drive it follows the chest smoothly.

**Known limits.** Joint limits are approximate (bend constraints), there is no bone volume or
self-collision, and contact with other dynamic bodies is one-way. A rigid-body back end is the
path to full physical interaction.

## 005 — Exact springs parameterised by half-life

**Decision.** All smoothing (foot offsets, pelvis drop, lean, warp angle, aim, root motion) uses
closed-form critically damped springs.

**Why.** Stable for any time step, frame-rate independent (tested: one 0.5 s step equals fifty
0.01 s steps), and the same closed form predicts the future trajectory for motion matching.

## 006 — Demo on GLFW + Dear ImGui + fixed-function OpenGL

**Decision.** The debugger uses GLFW for the window, Dear ImGui for tuning panels and OpenGL's
legacy immediate mode for debug drawing.

**Alternatives.** SDL3 (equally good; larger), a custom Win32 + WGL window (no Linux), a modern
GL 3.3 renderer (needs a loader and shaders for no benefit in a debug view).

**Why.** Smallest stack that runs on Windows and Linux, needs no GL loader, and keeps the
renderer entirely out of the framework.
