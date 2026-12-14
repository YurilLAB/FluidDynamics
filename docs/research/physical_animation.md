# Physical character animation: falls, hits, stumbles, deaths, get-ups

Scope: ragdolls, hit reactions, staggering, losing balance, falling, dying, getting back up. Items marked "(unverified)" were not confirmed in a primary source during this research; proprietary internals are never assumed.

## 1. What good looks like (measurable criteria)

Qualities viewers read as AAA:

| Quality | Measurable criterion (proposed targets) |
|---|---|
| Reaction is causal | Peak response direction within 20 deg of impulse direction; displacement scales monotonically with impulse (test 3 magnitudes). |
| Reactions vary | Same hit, 20 runs with small randomised state (phase, weights, +-10% impulse): pairwise pose distance at t=0.5 s above a threshold; no two identical clips played back to back. |
| Body is not rubbery | Joint angles never exceed anatomical limits (zero violations beyond 2 deg); elbows/knees never hyper-extend; bone length error under 1% (existing `constraint_error()`). |
| No limb penetration | Zero bone-capsule vs ground penetration over 1 cm for more than 2 frames; no self-intersection of limb capsules over 2 cm after settle. |
| Settles cleanly | After going limp, kinetic energy under a small epsilon within 3 s, and joint angular jitter (RMS of frame-to-frame delta at rest) under 0.1 deg per frame; no micro-vibration. |
| Transitions have no pops | Max per-bone rotation delta between consecutive frames during any blend under a continuity bound (e.g. 15 deg at 60 Hz); root position delta under 5 cm unless a hit impulse is in flight. |
| Stumble is believable | Character takes 1 to 3 protective steps in the push direction; step length scales with push; centre of mass (CoM) returns inside the base of support; falls only when the push exceeds a capture limit. |
| Fall reads as human | Arms extend toward the ground before impact in at least 80% of forward falls; head leads away from the ground contact (chin tuck); impact is not a rigid plank. |
| Get-up is coherent | Correct clip chosen by orientation (face up or down) 100% of the time; root and facing yaw match at blend start; no foot slide above 5 cm during the first blend second; feet planted at the end. |
| Deterministic | Same inputs and seed give bit-identical output (already a property of the system). |
| Budget | Per character under about 0.15 ms (hit/active) at 240 Hz fixed step with 3 substeps per 60 Hz frame (proposed target). |

## 2. How shipped games and engines do it

**euphoria (NaturalMotion).** Public facts only: NaturalMotion describes "Dynamic Motion Synthesis" as generating motion at runtime by simulating motor control, muscles and biomechanics instead of playing canned clips; it was used by Rockstar in GTA IV, Red Dead Redemption, GTA V and RDR2, integrated into RAGE, and licensing ended in 2017 (Wikipedia; Game Developer GTA IV page; a 2011 CEDEC report describes giving characters instructions such as staying upright, with the runtime synthesising balance and recovery movements). Behaviour internals, solver details and performance numbers are not public in the sources I could access. Do not assume a specific architecture. What is generally understood (unverified) is that behaviours are layered with authored animation per-limb and run as a neural-network-like motor graph on a rigid-body character with torque-driven joints.

**Unreal Engine.** The Physical Animation Component applies a physics simulation on top of a skeletal mesh animation for specific groups of bones, driven by Physical Animation Profiles on the Physics Asset (Epic docs). The newer Physics Control Component manages "Controls" (spring/damper drives of one body relative to another or the world) and "Body Modifiers" (simulated vs kinematic, gravity); 5.3 notes added Physics Blend Weight support with it (Epic API docs, forum). The takeaway: per-body PD drives plus a per-body blend weight is the industry-standard primitive.

**Unity PuppetMaster / BehaviourPuppet (RootMotion).** A commercial layer over Unity rigid bodies: per-muscle pin weight (0 = free, 1 = fully pinned to animation), muscle spring and damper (PD gains), and behaviours including BehaviourPuppet (the puppet becomes unpinned on strong collisions, then regains pin weight and gets up via the Puppet/Unpinned/GetUp states) and BehaviourBipedStagger, which can re-balance the puppet ("Can Regain Balance", version 1.2 notes). Switching behaviour is done via `SetState` and "On Lose" events (forum). I could not reach the official manual, so parameter names beyond pin weight, muscle spring, damper and states are (unverified). This is the closest public design to what FluidDynamics already has, plus a state machine.

**Naughty Dog.** The GDC 2017 Uncharted 4 talk abstract says a physics layer on top of gameplay animation initially gave uncontrollable, unrealistic motion until their physics programmer found a way to drive physics objects with animation predictably, with minimal distortion and strong artistic control. The Last of Us Part II uses motion matching (GDC 2021). Reports that it selects hit-reaction animations from force direction come from secondary sources (unverified). Lesson: tight tracking of authored animation first, physics as a controlled perturbation.

**Overgrowth (Wolfire).** Capsule-based physics skeleton with tuned joint limits; GDC talk "An Indie Approach to Procedural Animation" describes responsive procedural animation with very few keyframes; Wolfire has a blog post on why they chose not to use euphoria (not retrievable here). Ragdoll started as Lugaru-style particles with stick constraints, later capsule rigid bodies (ModDB/Wolfire posts).

**Half-Life 2 / Source, Exanima, Last-of-Us death anims.** Not verified with a primary source; Source ragdolls are widely known to be rigid-body ragdolls with constraint limits (unverified). Exanima is a fully physics-driven combat game; no technical documentation found.

Common studio pattern: (1) authored animation is the baseline; (2) per-bone PD motors track it with per-bone strength; (3) strong hits lower strength and apply impulses; (4) a state machine handles stagger, fall, ragdoll, get-up; (5) authored additive reactions or directional clips provide readable art direction.

## 3. Research state of the art

**Practical without ML (real-time C++):**
- **Zordan et al. 2005, Dynamic Response for Motion Capture Animation.** Actuated dynamic model generates a physical reaction between mocap segments; afterwards the system searches the database for the best-matching clip to rejoin and servos toward it. The database search was about 70% of compute in that work (cited by a later paper), so use a small tagged set of get-up/recovery clips, not full-database search.
- **SIMBICON (Yin, Loken, van de Panne 2007).** Finite state machine of target poses, PD control, plus a linear feedback law for swing-foot placement using CoM position and velocity (hip midpoint as proxy). It is cheap and robust and is the right template for a stumble and walk controller.
- **Capture point (Pratt, Carff, Drakunov 2006; Koolen et al.).** The instantaneous capture point (x_cp = x_com + v_com * sqrt(h/g)) is where the swing foot should land to stop. If it lies inside the base of support, no step is needed; otherwise step toward it or fall. This is a closed-form, ML-free balance test and stepping target.
- **PD servoing with pose-match get-up and blending**: standard practice, described in engine docs above and many tutorials (Unity/Unreal forum and cookbook recipes: choose face-up or face-down clip, capture the ragdoll pose, blend per bone to the clip start, match root yaw).

**Needs ML or heavy offline work:**
- **DReCon (Bergamin et al. 2019).** Motion matching as the kinematic planner, RL-trained policy tracks it on a simulated character; robust to pushes. Needs a trained network.
- **SuperTrack (Fussell, Bergamin, Holden 2021).** Supervised world model plus policy optimised by back-propagation; stronger tracking than PPO baselines; prediction drifts after about 1 s. Needs training infrastructure.
- **DeepMimic / AMP (Peng et al. 2018, 2021).** RL imitation of specific clips (DeepMimic) or of a style prior from unstructured clips (AMP); can learn recovery and get-up. Policy inference is cheap at runtime but training, per-character tuning and determinism across platforms are the cost.

Conclusion: SIMBICON-style balance + capture-point stepping + PD tracking + state machine is shippable now. ML tracking (DReCon/SuperTrack-style) is the upgrade path for fully general recovery and is out of scope for a dependency-free C++ core, but the data layout below leaves a slot for a policy.

## 4. Recommended design for FluidDynamics

### 4.1 Diagnosis of the current system
The particle XPBD ragdoll has no bone orientation or volumes, so (a) twist and swing limits do not exist (the grandparent bend constraint is only a fold limiter), (b) there are no torques, so PD motors, protective limbs, and balance control have nothing to act on, (c) there is no self-collision, and (d) rotations are reconstructed afterwards, which loses roll and makes "snap" at blend points likely. The weight-based blend is a good primitive and should be kept.

### 4.2 Architecture: three layers

**Layer A: articulated body.** Replace the per-joint particle with a per-bone rigid body (capsule or box volume, mass, inertia) connected by joints with swing cone + twist range, solved with XPBD (small-step XPBD already fits the framework and stays deterministic) or a sequential-impulse solver. Keep the existing particle path for LOD/background characters. Data per bone: `shape{capsule radius/length}`, `mass`, `swing_limit_1/2`, `twist_min/max`, `limit_compliance`, `friction`, `collision_group` (adjacent bones excluded, others self-collide).

**Layer B: motors.** Each joint gets a PD drive toward the animated local rotation: `tau = kp * q_err + kd * (w_target - w)` (use the shortest-arc quaternion error and clamp |tau| to a per-bone max). Stiffness per bone group (spine/pelvis high, limbs medium, hands/head low), damping near critical: `kd = 2*sqrt(kp*I)` as a starting point. `kp` is scaled by the existing physics weight w: `kp_eff = kp * (1 - w)^2`, with `kd` scaled the same way so reducing stiffness does not turn into jelly. Under XPBD the equivalent is a joint-target constraint with compliance `alpha = 1/(kp*h^2)`.

**Layer C: behaviour state machine** (per character), one active state with explicit transitions:

`Animated -> Hit (reactive) -> Stagger (balance control) -> Falling (protective) -> Ragdoll -> Settle -> GetUp -> Animated`, plus `Dying` (to Ragdoll without GetUp).

- **Hit:** apply impulse at the hit bone, lower weights along the chain (existing `hit()` falloff), start a directional additive reaction layer (4 to 8 additive poses chosen by hit-direction octant and body region, scaled by impulse), randomise within a seeded range for variety.
- **Balance monitor (every step):** compute CoM and velocity from rigid bodies; support polygon from feet in ground contact; `x_cp = com_xz + v_xz * sqrt(h/g)`. Margin = signed distance of x_cp to the support polygon edge. Margin above 0: stay in Hit and recover. Margin below 0 and above fall threshold: Stagger. Beyond reach (step length > leg length * 0.9, or hips below 0.5 * standing height, or torso tilt > 60 deg): Falling.
- **Stagger:** SIMBICON-like swing-foot placement targeting the capture point projected onto the reachable disc; swing leg driven by IK foot target + PD; stance leg stiff; torso keeps near-upright target; arms counterbalance (windmill offset opposite the CoM velocity). Re-evaluate every step, allow up to N steps (default 3).
- **Falling:** choose protective response by fall direction relative to facing: forward -> arms extend toward the ground ahead, chin tuck; backward -> arms back, tuck head forward; sideways -> near arm extends. Implement as PD targets on arms/neck, with raised arm weights, active until first significant contact, then arm stiffness falls to ragdoll level over about 0.1 s. Triggered only if time-to-impact (from pelvis height and downward velocity) is more than about 0.15 s.
- **Ragdoll:** all weights to 1 with small residual damping (the "muscle tone") that fades; add per-joint angular damping that increases at low speeds to kill jelly.
- **Settle:** when kinetic energy and max joint velocity stay below thresholds for 0.5 s, mark settled; freeze/sleep bodies (or set heavy damping) to remove jitter.
- **GetUp:** classify orientation by sign of torso up/forward vs world up (face up, face down, side); choose clip from a tag-indexed set (`getup_faceup`, `getup_facedown`, optional `getup_left/right` and `roll_over`). Pick the clip start frame by pose matching (minimise sum of weighted joint position distances between ragdoll pose and clip frames within the first 0.3 s, per Zordan). Align the clip root to the ragdoll pelvis position and yaw. Blend: capture ragdoll local pose at start, then per-bone blend `slerp(ragdoll_pose, clip_pose, s(t))` over 0.25 to 0.5 s with s ease-in-out, while physics weights fall from 1 to base over the same interval; keep contacts active so limbs do not cut through the floor.

### 4.3 Blending without pops
- Never switch representations in one frame: always cross-fade weights with a half-life (existing `weight_halflife`) and use a per-bone blend of rotation (slerp) rather than position.
- On entry to physics, initialise body velocities from animation derivatives (existing `target_v`), so momentum is preserved.
- On exit, blend from the captured simulated pose, never from T-pose (a common bug reported in engine forums).
- Re-root: when the sim root drifts from the animated root, move the animation root to the sim root with exponential smoothing and let foot IK absorb the difference.

### 4.4 Anti-failure rules
- **Rubbery:** limits plus critical damping plus per-bone torque clamp; mass ratios realistic (pelvis/torso heavy, hands light; avoid mass ratios above 10:1 between connected bodies in an iterative solver).
- **Jitter at rest:** sleep thresholds, restitution 0, solver iterations proportional to depth penetration, contact slop 0.5 cm, angular velocity clamp.
- **Limbs through floor/body:** capsules for bones not points, continuous ground query with substepping (240 Hz fixed already), limb-limb collision excluding neighbours.
- **Instant snap-back:** only the GetUp state returns to animation, and only through the blend above; hits never set weights back to base faster than the half-life.
- **Identical reactions:** seeded variation of impulse point, direction jitter, reaction clip choice, step phase, and muscle tone.

### 4.5 Acceptance tests (extend the existing deterministic test pattern)
1. Limits: random torques for 10 s; zero joint angle violations beyond 2 deg; bone length error under 1%.
2. Rest: dropped ragdoll reaches settled within 4 s on flat ground; RMS joint jitter under 0.1 deg per frame for the following 2 s.
3. Impulse sweep: magnitudes 20/80/200/400 N s at chest from 8 directions; classify outcome (recover/stagger/fall) and assert monotone ordering and direction consistency.
4. Stumble: push from behind with capture margin slightly below 0; assert at least one step lands within 15 cm of the capture point and the character does not fall; push 2x larger must fall.
5. Fall: forward fall; assert hands contact before chest in at least 80% of 50 seeded runs.
6. GetUp: from face-up/face-down/side settled poses; assert correct clip tag, root yaw error under 10 deg at blend start, max per-frame bone rotation delta under 15 deg, final foot-ground error under 2 cm, no ground penetration.
7. Variety: 20 seeded identical hits; assert mean pairwise pose distance above threshold.
8. Determinism: two runs bit-identical.
9. Budget: bench per-character cost (rigid-body mode and particle LOD mode) in `bench/`.

## 5. Prioritised implementation steps
1. **Joint limits and rigid-body volumes** (Layer A): capsule bodies, swing/twist limits, self-collision; keep particle ragdoll as LOD. Adds tests 1 and 2. This is the biggest visible quality gap.
2. **PD joint motors with per-bone gains and torque clamps** (Layer B), replacing the position drive; blend weight modulates gains. Add settle/sleep logic and stronger rest damping.
3. **Behaviour state machine skeleton** (Hit/Ragdoll/Settle/GetUp/Dying) with fall detection and clean weight cross-fades; reuse `hit()` and `go_limp()` as entry points. Adds test 3 and the death path.
4. **Get-up**: orientation classification, pose-match clip choice, ragdoll-to-clip blend with root/yaw alignment (test 6).
5. **Balance and stagger**: CoM/support-polygon/capture-point monitor, stepping with foot targets, arm counterbalance (test 4).
6. **Protective falling reactions** (arms, head tuck) and directional additive hit-reaction clips with seeded variation (tests 5 and 7).
7. **Tooling and LOD**: debug draw of support polygon, capture point, joint limits; per-bone parameter presets; distance LOD to particle mode; benchmarks (test 9).
8. **Later, optional ML tracking policy** (DReCon/SuperTrack-style) behind the same motor interface; keep deterministic fallback.

## 6. References (URLs seen during research)
- NaturalMotion / euphoria overview: https://en.wikipedia.org/wiki/Euphoria_(software)
- Game Developer, GTA IV and euphoria: https://gamedeveloper.com/game-platforms/product-i-grand-theft-auto-iv-i-using-naturalmotion-s-euphoria
- CEDEC 2011 report (Japanese, secondary): https://game.watch.impress.co.jp/docs/news/475674.html
- Unreal Engine physics components: https://dev.epicgames.com/documentation/unreal-engine/physics-components-in-unreal-engine
- Unreal PhysicsControlComponent API: https://dev.epicgames.com/documentation/unreal-engine/API/Plugins/PhysicsControl/UPhysicsControlComponent
- Unreal forum, Physical Animation vs Physics Control: https://forums.unrealengine.com/t/difference-between-physicsanimationcomponent-and-physicscontrolcomponent/859872
- RootMotion PuppetMaster FAQ: https://rootmotion.freshdesk.com/support/solutions/articles/77000057786-faq
- RootMotion PuppetMaster patch notes: https://rootmotion.freshdesk.com/support/solutions/articles/77000484277-patches
- PuppetMaster forum thread (BehaviourPuppet states): https://discussions.unity.com/t/puppetmaster-advanced-character-physics-tool-released/599766?page=110
- Naughty Dog, Physics Animation in Uncharted 4 (GDC 2017): https://gdcvault.com/play/1024087/Physics-Animation-in-Uncharted-4
- Naughty Dog at GDC 2021 (motion matching): https://naughtydog.com/blog/naughty_dog_at_gdc_2021
- Overgrowth physics and animation posts: https://wolfire-blog.appspot.com/2009/05/creating-the-overgrowth-physics-engine ; https://www.moddb.com/games/overgrowth/videos/improved-ragdoll-physics-for-overgrowth ; GDC talk https://gdcvault.com/play/1020049/contactUs
- SIMBICON: https://www.cs.ubc.ca/~van/papers/2007-siggraph-simbicon.pdf
- Zordan et al. dynamic response: https://graphics.cs.ucr.edu/projects/dynResp/mocsim2.html ; https://history.siggraph.org/?p=113900
- Capture point (patent describing it): https://patents.google.com/patent/US7949430 ; Pratt, Carff, Drakunov 2006 "Capture point: a step toward humanoid push recovery" (cited, not opened)
- DReCon: https://theorangeduck.com/media/uploads/other_stuff/DReCon.pdf
- SuperTrack: https://www.theorangeduck.com/media/uploads/other_stuff/SuperTrack.pdf
- DeepMimic: https://xbpeng.github.io/projects/DeepMimic ; AMP: https://arxiv.org/abs/2104.02180v2
- Ragdoll get-up tutorials (secondary): https://subscription.packtpub.com/book/game-development/9781785883910/9/ch09lvl1sec96/getting-up-from-a-ragdoll ; https://help.autodesk.com/cloudhelp/ENU/GOLAEM-Maya/files/tutorials/physics-simulation/glm_ragdoll-recovering-animation.html ; https://forums.unrealengine.com/t/simulating-physics-to-ragdoll-a-character-then-blending-into-a-get-up-animation/54463
