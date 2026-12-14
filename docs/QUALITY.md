# Quality review: how far FluidDynamics is from AAA, and the plan to close it

**Verdict: not AAA yet.** The foundation is sound: architecture, determinism, performance, IK
accuracy, zero allocations, and no instability over 20,000 frames. But the things players
actually *see* fall short: feet on the ground, hands on objects, bodies that fall and recover.
Every one of those misses its target by a measured factor of 2× to 71×.

![distance from target](images/quality_gap.svg)

How these numbers were produced:

* `bench/fd_quality` measures every bar above. It runs deterministic scenarios with the
  built-in humanoid and writes the raw values to [`quality_baseline.json`](quality_baseline.json).
* Its joint-angle measures are checked against known rotations every run (+30° reads +30°,
  −30° reads −30°) and against the walk clip (knees bend forwards only).
* Targets are the proposed acceptance values from the four research reports:
  [hands](research/hands.md), [feet and terrain](research/feet_and_terrain.md),
  [physical animation](research/physical_animation.md) and
  [authoring and quality](research/authoring_and_quality.md).
* Studios publish no tolerance numbers, so the targets are ours. They are meant to be
  strict enough that nothing wrong is visible.

Reproduce:

```
cmake --build build/gcc --target fd_quality
build/gcc/bench/fd_quality --json docs/quality_baseline.json
python tools/quality_chart.py
```

## Feet: sliding, hovering, sinking

| Measured (walk 1.4 m/s unless noted) | Value | Target |
| --- | ---: | ---: |
| Planted foot slides, flat (mean / p95) | 53 / 71 cm/s | p95 ≤ 1 cm/s |
| …at 1.0 m/s / 2.0 m/s / running 3.5 m/s (mean) | 91 / 77 / 243 cm/s | p95 ≤ 1 cm/s |
| Planted sole above the ground, flat (mean / max) | 2.8 / 3.5 cm (running: 5.8) | ≤ 0.5 cm |
| Stairs up: planted foot floating / sunk into a step (max) | 16 / 12 cm | ≤ 1 cm |
| Stairs up: frames with a swinging toe inside a step | 152 (86 with foot IK turned **off**) | 0 |
| Stairs: vertical jolt of the pelvis (max) | 566 m/s² (flat: 10) | ≤ 3× flat |
| 15° slope up: frames with toes inside the slope | 46 | 0 |
| Flat: frames with a fully straight knee | 24% of foot-frames | rare, never popping |

Causes found while measuring:

1. **Nothing holds a planted foot still.** The built-in walk clip sweeps its planted foot
   backwards at 1.8–2.1 m/s, because its legs swing sinusoidally, while the body moves at a
   steady 1.4 m/s. Nothing locks the foot to the ground, and nothing matches stride length or
   playback speed to the body's speed, so every mismatch shows up as sliding.
2. **Nothing puts the sole on the ground.** Foot placement keeps whatever height the animation
   gives the foot above the floor. This clip holds its planted ankle about 2.6 cm high, so the
   feet hover.
3. **One ray per foot.** The ray is cast straight down under the ankle, so the toes cannot
   see a step edge. On stairs the IK lands the foot on the lower tread while the toes are
   already over the next riser. That is why toes go through steps *more* often with foot IK
   on than with it off.
4. **The body's height comes straight from the ground below it.** On stairs that height
   jumps 15 cm within one frame at every riser, and nothing smooths it. The jolt is the same
   with foot IK off, which pins the cause on the root height, not on the IK.
5. **The test animation itself is not AAA material.** These are procedurally generated
   cycles: sinusoidal legs and hovering contacts. Clips like these can show that the systems
   work, but not that the result looks right. Real motion capture is needed (see the plan).

## Hands: grips that miss, sink and twist

| Measured (idle, right hand grabs a handle, 0.3 s reach) | 30 mm bar | 60 mm bar | 40 mm rail | Target |
| --- | ---: | ---: | ---: | ---: |
| Grip point beyond the arm's reach | 31 mm | 21 mm | 71 mm | 0 |
| Palm misses its grip point | 31 mm | 21 mm | 71 mm | ≤ 2 mm |
| Fingers sunk into the handle (max) | 9 mm | 13.5 mm | 8 mm | ≤ 2 mm |
| Fingers touching | 3/3 | 3/3 | 1/3 | all required fingers |
| Thumb position around the handle, relative to the index | 38° | 43° | 89° | > 90° (opposed) |
| Wrist bend (excluding forearm twist) | 89° | 89° | 167° | ≤ ~75° |

Causes:

1. **The grip ignores the arm.** The grip frame on a handle is chosen from the hand's
   position alone, and its roll is fixed by the handle. The hand is then forced into that
   frame whatever the forearm is doing. The wrist bends up to 167° (a real wrist manages about
   70–80° forwards and 20–35° sideways), and the wrist lands 2–7 cm beyond the arm's reach, so
   the palm never arrives.
2. **Fingers have no thickness.** The curl stops when a finger's centre line touches the
   surface, so real fingers (about 18 mm thick) sink in by roughly their radius.
3. **The thumb is curled like a finger.** It ends up on the same side of the handle as the
   fingers instead of wrapping around the other side.
4. **The hand model is thin.** There are no grasp types (power, pistol, hook, pinch), no
   authored hand poses, and every joint in a finger curls by the same amount. The hand does
   not pre-shape during the reach, reach time does not depend on distance, and there are no
   grab/release events. The rig has no ring or little finger.
5. **The debugger never curls fingers.** Its two-handed rifle grip sets no fingers at all,
   so the hands hold the rifle with the fingers the walk clip gives them.

## Physical animation: falls, pushes, recovery

| Measured | Value | Target |
| --- | ---: | ---: |
| Going limp: knee bends backwards / sideways (max) | 59° / 55° | within anatomical limits (≈5°) |
| Going limp: elbow bends sideways / trunk folds (max) | 72° / 116° | within limits |
| Pop on the frame the ragdoll takes over | 72°/frame (left ball of foot) | ≤ 15°/frame |
| Head speed at impact; arms put out to break the fall | 6.2 m/s; never | hands land before the chest in ≥ 80% of forward falls |
| Physics off while lying down | pelvis jumps 0.89 m upright in 0.52 s, bones spin up to 5,360°/s | a get-up animation, ≤ 720°/s |
| Hard shove (60 N·s) to the chest while standing | upper body bends 32°, centre of mass leaves the feet, **0 steps** | 1–3 protective steps |
| Settling after a fall / jitter at rest | 1.1 s / 14 mm/s | ≤ 3 s / imperceptible |

Causes:

1. **No joints, only points.** The ragdoll is one particle per joint joined by fixed
   distances. Nothing limits twist or bend direction, so knees and elbows fold whichever way
   the fall pushes them.
2. **One collision size for every body part.** Every particle is a 6 cm sphere, but the toe
   joints sit 2 cm above the floor, so on the first physics step the floor shoves the toes up.
   Checked with `fd_quality --ragdoll-radius 0.02`: the pop drops to 1.6°/frame, but the
   resting body then jitters 30× more and the trunk folds to 146°. Each bone needs its own
   shape; a single size cannot work.
3. **No behaviour above the ragdoll.** There is no balance monitor, no stepping, no
   protective arms or head tuck, no fall detection, and no get-up. "Recovery" just fades the
   physics weight back to the animation, wherever the body happens to be lying.

What is already fine: it is deterministic, settles in about a second, keeps bone lengths
within 0.1 mm, and the arms did not pass through the torso in this test.

## Animation and authoring (from research; not yet measured)

* Transitions are cross-fades. AAA engines use inertialization (Bollo, GDC 2018), which
  evaluates one animation and decays the difference, avoiding doubled motion and foot slide.
* Clips carry no curves or events: no foot-contact curves, grab moments, hit frames or warp
  windows. Contact quality depends on this data far more than on IK strength.
* There is no root motion or motion warping, and no stride or distance matching.
* Everything is configured in C++. There are no data files, no hot reload, and no
  record-and-scrub debugger, so a designer cannot tune anything without a programmer.

## What is already at the right level

The research confirmed the core design. Engines expose procedural adjustments as an ordered,
weighted list: Unity's constraint stack and Unreal's IK solver stack. That is exactly
`ModifierPipeline`, and the plan keeps it.

| Property | Result |
| --- | --- |
| Determinism | Bit-identical across thread counts |
| Performance | 30 µs per character leaves room for rigid bodies, ground probes and finger casts |
| Memory | Zero allocations per frame |
| IK accuracy | 9.5 µm on reachable two-bone targets |
| Robustness | Rollback of failing modifiers; no invalid poses over 20,000 frames |

## The plan

Build in this order; each milestone ends when its numbers pass in `fd_quality`, which then
becomes a CI gate.

**0. Real motion data (enables everything else).** A BVH importer (text, no dependency) and a
small licensed motion-capture set for locomotion, falls and get-ups, so quality is judged on
real movement and not on generated test cycles. Candidates must be checked for licence terms
before use.
* CMU's database allows use in products.
* Ubisoft's LaFAN1 is non-commercial.

**1. Feet on the ground.**
* Foot-contact curves on clips, derived offline from foot height and speed, with
  hysteresis.
* Foot locking: plant, lock, and release around the ball of the foot, with hysteresis and
  Kovar-style reach handling.
* Playback-rate and stride matching to the body's speed.
* Snap planted soles to the surface.
* Heel, ball and toe probes with a fitted foot plane and toe bend.
* Smooth the root height over steps; make the pelvis aware of how far each leg can reach.
* Predictive landing with swing clearance, and stair handling.
* Inertialization as the default transition.
* *Passes when:* skate p95 ≤ 1 cm/s; float ≤ 0.5 cm; penetration ≤ 1 cm; no toe through a
  step; pelvis jolt ≤ 3× flat; contact timing within 2 frames.

**2. Bodies with real joints.**
* Rigid capsule bodies per bone, sized per bone.
* Swing and twist joint limits; self-collision between non-neighbouring bones.
* A PD motor per joint, with per-bone strength and torque limits, scaled by the existing
  physics weight.
* Sleep at rest.
* Keep the particle ragdoll as a cheap level of detail.
* *Passes when:* no joint more than 2° past its limit; no pop above 15°/frame; settles within
  3 s with jitter below 0.1°/frame; bone-length error under 1%.

**3. Stumbling, falling, dying, getting up.** A behaviour state machine:
`Animated → Hit → Stagger → Falling → Ragdoll → Settle → GetUp`, plus `Dying`.
* A capture-point balance monitor (x_cp = com + v·√(h/g)) decides between recovering in
  place, stepping, and falling.
* SIMBICON-style protective steps.
* Arms put out and head tucked in the direction of the fall.
* Get-up: classify face-up or face-down, pick a clip by pose matching, align the root and
  facing, and blend from the captured ragdoll pose.
* Directional additive hit reactions with seeded variety.
* *Passes when:*
  * shoves below the capture limit produce 1–3 steps landing within 15 cm of the capture point;
  * hands land before the chest in ≥ 80% of forward falls;
  * get-up never spins a bone faster than 720°/s;
  * at the start of a get-up, the facing is off by less than 10°;
  * the same hit, repeated, does not produce identical reactions.

**4. Hands that hold.**
* Finger capsules with real thickness and joint limits (the quick win).
* A hand-pose asset with a small grasp library (power, pistol, hook, pinch, flat), each an
  open/closed pair with per-finger roles.
* A separate thumb solve for opposition.
* Grip choice that respects the arm: score candidate frames around the handle, wrist and
  twist limits, an elbow pole, and avoiding the torso.
* Minimum-jerk reach whose duration depends on distance, with the hand opening before contact.
* Release with the fingers first; grab and release events.
* Box, sphere, capsule and ring handles.
* The debugger's rifle grip uses all of this.
* *Passes when:* palm ≤ 2 mm from its grip point; finger penetration ≤ 2 mm; thumb opposed
  (> 90°); wrist inside limits; no hand pops.

**5. Designing and editing animation without code.**
* Typed parameter descriptors shared by saving, validation and the debugger's panels.
* JSON tuning profiles per character, with hot reload and save from the debugger. JSON needs
  either a small in-house reader or one header-only parser; that is a decision record to write
  first, because the framework has no dependencies today.
* Curve and event sidecar files for clips.
* State machines and layer stacks in data, with a small condition language instead of C++
  lambdas.
* Recording with a scrub timeline, a headless `validate` command, and golden recordings
  checked in CI.
* Then: root motion and motion warping, look-at chains, and secondary-motion springs.

Milestones 1–3 cover what players notice most and what was asked about directly. Milestone 1
comes first because contact curves are also what milestones 3 and 4 need for their timing.
