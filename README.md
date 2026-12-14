# FluidDynamics

A reusable C++20 foundation for procedural animation and movement: authored animation is
combined at runtime with inverse kinematics, ground adaptation, balance, aiming, object grips
and physics, so a character can adapt to its surroundings without an authored clip for every
situation. It is engine-agnostic, has no third-party dependencies, and works on any skeleton —
humanoids, creatures, props.

| Locomotion on terrain | IK playground |
| --- | --- |
| ![locomotion](docs/images/demo_locomotion.png) | ![ik](docs/images/demo_ik.png) |
| **Hit reactions (physical animation)** | **Creature on uneven ground** |
| ![physics](docs/images/demo_physics.png) | ![creature](docs/images/demo_creature.png) |

*Screenshots from the visual debugger (`demo/`), captured with its deterministic capture mode.*

## What it does

| Area | Systems |
| --- | --- |
| Foundation | Vec3/Quat/Transform maths with SSE2 kernels, validated skeletons, local/model evaluation, deterministic job system |
| Animation | Keyframed clips, weighted and N-way blending, additive layers, per-bone masks (upper/lower body), layer stack with timed weight blends, state machine with pop-free interruptible cross-fades, phase-synchronised blend spaces |
| Attachments | Sockets on any bone, per-object grip frames (one hand animation fits every weapon), attachment hierarchies, partial inheritance, generational handles |
| IK | Analytic two-bone (pole vectors, soft reach), FABRIK, CCD, hinge/cone joint limits, multi-goal IK rig |
| Procedural movement | Foot placement and slope alignment, pelvis adaptation, centre-of-mass balance, lean into acceleration, orientation warping, procedural aim, spring-based locomotion controller with trajectory prediction |
| Physical animation | XPBD particle ragdoll, partial (powered) ragdolls, impact reactions with recovery, ground/sphere/capsule collisions |
| Interaction | Grip frames from handle geometry, finger curl to contact, grab/release blending, two-handed grips with zero lag |
| Advanced | Retargeting across proportions and bone conventions, motion matching with SIMD search |

Everything procedural plugs into one `ModifierPipeline` that fixes the order, blends each
system by weight, caps per-bone rotation changes and rolls back any system that produces
invalid values — so systems can be combined without destabilising each other.

## Performance and quality, measured

![frame cost](docs/images/bench_frame_cost.svg)

![crowd scaling](docs/images/bench_crowd.svg)

* **30 µs** per character per frame with every system on, **0** heap allocations per frame.
* **7.7x** faster on 12 threads at 1,024 characters, with bit-identical results.
* Two-bone IK max error **9.5 µm** over 20,000 targets; FABRIK converges in ~5 iterations.
* **0** invalid poses over 20,000 frames of terrain, turns and repeated physical impacts.
* **60** test cases / **22,000** checks, clean under ASan + UBSan (GCC and Clang) and MSVC
  `/W4 /WX`; a mutation check confirms the tests catch 8/8 injected defects.

Details: [benchmarks](docs/BENCHMARKS.md) · [roadmap with statuses](docs/ROADMAP.md).

## Not AAA yet

Fast and stable is not the same as looking right. A quality audit (`bench/fd_quality`)
measures what players see, and every measure misses its target:

![distance from target](docs/images/quality_gap.svg)

The [quality review](docs/QUALITY.md) explains each cause and lays out the milestones that fix
them:
* feet that lock to the ground;
* rigid-body ragdolls with real joints and motors;
* stumbling, protective falls and get-ups;
* grasp-aware hands;
* data-driven authoring.

It draws on four research reports in [docs/research](docs/research/README.md).

## Quick start

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build
build/bench/fd_bench
```

The debugger fetches GLFW and Dear ImGui at configure time:

```
cmake -S . -B build/demo -G Ninja -DCMAKE_BUILD_TYPE=Release -DFD_BUILD_DEMO=ON
cmake --build build/demo --target fd_demo
build/demo/demo/fd_demo
```

Scenes: `locomotion` (WASD / arrows, Shift runs; terrain selector), `ik`, `physics`, `creature`.
Right-drag orbits, middle-drag pans, the wheel zooms. The capture mode renders a fixed number
of 1/60 s frames and writes a PNG, which is how the screenshots above were made:

```
fd_demo --scene locomotion --terrain stairs --frames 550 --camera 150,14,4.4 --capture shot.png
python tools/png_compress.py shot.png docs/images/demo_locomotion.png
```

### A character in a few lines

```cpp
#include "fd/anim/layer_stack.hpp"
#include "fd/ik/ik_rig.hpp"
#include "fd/procedural/foot_placement.hpp"

// Shared, read-only data.
fd::Skeleton skeleton = /* your rig, or */ fd::rigs::humanoid();
fd::anim::AnimationClip walk = fd::rigs::locomotion_clip(skeleton, fd::rigs::walk_params());

// Per-character state.
fd::anim::ClipPlayer player(&walk);
fd::anim::LayerStack layers(skeleton);
layers.add_layer({"base", &player, fd::anim::LayerMode::Override, {}, 1.0f, {}});

auto b = [&](const char* n) { return skeleton.find(n); };
fd::proc::FootPlacement feet(b("pelvis"), {{b("thigh_l"), b("calf_l"), b("foot_l")},
                                           {b("thigh_r"), b("calf_r"), b("foot_r")}}, &ground);
fd::ModifierPipeline pipeline;
pipeline.add(&feet);

// Every frame.
std::vector<fd::Transform> local(skeleton.bone_count()), model(skeleton.bone_count());
layers.advance(dt);
layers.evaluate(local);
fd::local_to_model(skeleton, local, model);
fd::PoseContext ctx{&skeleton, local, model, character_world_transform, dt};
pipeline.run(ctx);  // model now holds the adapted pose
```

`tests/test_alloc.cpp` assembles a complete character with every system; it is the best
end-to-end example.

## Layout

```
include/fd/<module>/   public headers (documented)
src/<module>/          implementation
tests/                 test suites (one per module) and the zero-allocation check
bench/                 benchmark scenarios
demo/                  visual debugger (GLFW + Dear ImGui), the only part with dependencies
tools/                 sanitizer script, mutation check, benchmark charts (workstation tools)
docs/                  architecture, decisions, research notes, roadmap, benchmarks
```

The framework and anything that would ship in a game is C++. The Python under `tools/` only
runs on a development machine (charts, mutation testing) and never ships.

## Documentation

* [Architecture](docs/ARCHITECTURE.md) — layering, frame flow, conventions, threading, determinism, memory
* [Decisions](docs/DECISIONS.md) — why things are the way they are, and what was considered
* [Research notes](docs/research/README.md) — Unreal, Unity, IK, motion matching, physics-based animation
* [Quality review](docs/QUALITY.md) — measured distance from AAA and the plan to close it
* [Roadmap](docs/ROADMAP.md) — every feature with an honest status and its evidence
* [Benchmarks](docs/BENCHMARKS.md) · [Coding standards](docs/CODING_STANDARDS.md)
