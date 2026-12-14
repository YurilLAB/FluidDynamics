# Authoring, editing and the AAA quality bar for procedural animation

Scope: how engines let designers and animators author, tune and debug procedural animation, what makes animation read as "fluid, AAA", and what FluidDynamics should build. Items I could not confirm from a primary source are marked "(unverified)". Proprietary internals are not described beyond what is public.

## 1. The AAA quality bar and which techniques matter most

The feel of top-tier animation is mostly the sum of a few transition and contact behaviours, not of a single clever solver. Ranked by how much of the "AAA feel" they carry (ranking is my judgement; the technique descriptions are sourced):

1. **Transitions that never pop or float: inertialization.** Bollo's GDC 2018 talk (Gears of War 4) removes blended transitions and applies the transition as a post-process on the current pose; the talk covers the math for vectors and quaternions. The SIGGRAPH 2017 write-up claims the post-process is about 60% cheaper than blended transitions, because only one animation is evaluated during the transition. Cross-fade is the single biggest visible gap in FluidDynamics today: it produces foot-slide, doubled motion and mush, and it costs two evaluations. Daniel Holden's articles give a practical implementation: record the offset (position and velocity) between the old and new streams at the switch, then decay that offset with a critically damped spring (closed-form update, one tunable half-life). Caveats he lists: a spring gives no fixed blend time and can overshoot; his "dead blending" alternative (extrapolate the source, then cross-fade) is simpler but can feel mushy and extrapolates badly over long blends.
2. **Locomotion that matches the capsule: stride, orientation and distance matching.** Unreal's Pose Warping set has Stride Warping (stretches foot spacing so stride matches capsule speed, avoiding hand-tuned speeds), Orientation Warping (rotates the leg IK bones toward the locomotion direction while twisting the spine to keep the upper body facing the root-motion direction), and Slope Warping (documented as still in development). Distance Matching drives a clip by a distance curve instead of time, which effectively changes play rate to stop foot sliding. FluidDynamics already has foot placement and orientation warp modifiers; the gap is driving them from clip data and tying them to the gameplay capsule.
3. **Root motion plus motion warping.** Unreal's Motion Warping places warp windows as Anim Notify States on a montage; each names a warp target. Gameplay supplies named targets (location and rotation) at runtime; modes are Scale and Skew Warp (root motion bent so position and rotation hit the target by window end). The window defines when to warp, the name defines what to warp to. This is the cleanest known split of authored versus runtime data, and it fixes vaults, mantles, interaction snaps and melee alignment.
4. **Contact quality.** Foot locks, hand grips and prop attachment that do not slide. This depends on contact data being authored or detected in the clip (see section 3), not only on IK strength.
5. **Look-at and anticipation/follow-through.** Eyes lead, then head, then chest, each with its own lag; turn-in-place and start/stop transitions use anticipation. Secondary motion is cheap and carries disproportionate polish: critically damped springs on head, spine, hair and props (Holden's spring article gives the exact closed-form update; he does not cover jiggle specifically, so applying it to secondary motion is an inference).
6. **Selection quality (motion matching).** Ubisoft's For Honor popularised motion matching (GDC 2016 talk "Motion Matching and The Road to Next-Gen Animation"); Naughty Dog presented Motion Matching in The Last of Us Part II at GDC 2021. Reports say feet and weapon position and velocity drive the match and that markup is placed on long clips instead of hand-built transitions (secondary sources; the vault pages were paywalled). Unreal's Pose Search expresses this as a Schema asset (a list of feature channels: pose, position, velocity, trajectory) plus a database. Epic itself recommends as few channels as needed because memory and runtime grow with channels and samples. This is a later-phase feature, not a first-version one.

Ordering for FluidDynamics: inertialization, then curves/events in clips (enabling contact quality and warping), then root motion and motion warping, then secondary-motion springs and look-at chains, then motion matching.

## 2. How engines expose procedural animation to authors

**Unreal Engine** (the richest public reference):
- *Animation Blueprint / AnimGraph*: a node graph that evaluates to a pose. Linked Anim Graphs and Linked Anim Layers (via an Animation Layer Interface) let a graph be split and loaded or unloaded for memory. Blend Profiles (per-bone blend-speed weights, created on the skeleton) can be applied to Blend Pose nodes, state-machine transitions and montage in/out. Pose Watch shows a node's output pose in the viewport so the first node that corrupts the pose can be found.
- *Control Rig*: a rig graph with events: Construction, Forwards Solve (the normal runtime direction, used in Sequencer and Animation Blueprints) and Backwards Solve (maps animation back onto controls, used mainly to bake). *Modular rigs*: a rig is a tree of reusable modules (arm, leg, spine). Each module has a primary connector (resolves to a socket) and secondary connectors (bones, nulls, controls) with rules (And, Or, Child of Primary, Tag, Type). Modules run in tree order on one thread; a module's Pre/Post Forwards Solve hooks can edit other modules (a foot module adjusting a leg module). Metadata lives at root, parent or module scope. The model is a serialised data structure (module references, resolved connectors, variable bindings), with the logic in per-module graphs.
- *IK Rig*: goals (effectors) bound to a solver stack that runs in sequence, each solver feeding the next; solvers can be enabled, disabled and reordered. The same asset drives runtime IK and retargeting (the retargeter has its own operation stack).
- *Animation Modifiers*: native or Blueprint classes with OnApply and OnRevert, applied to a skeleton (all sequences on it) or a single sequence. They add or remove curves, notifies and sync markers; "Instance Editable" properties give per-asset parameters; an out-of-date modifier is flagged until re-applied. Shipped examples: generate a curve from sync markers, generate footstep notifies or sync markers from bone contacts. This is Unreal's content-pipeline automation for clip metadata: derive events from the data, keep them reversible, flag staleness.
- *Notifies, Notify States, curves, sync markers*: time-ranged or point events and float curves embedded in the clip; sync markers align cycles of different clips in a blend.
- *Motion Warping, Pose Warping, Distance Matching, Pose Search*: see section 1. All are authored as small data (windows, curves, schema assets) plus graph nodes.
- *Debugging*: the Rewind Debugger (built on Animation Insights, trace files .utrace) records a play session, you pause, pick an actor, and a timeline fills with tracks (Animation Blueprint activity, sequence playback, variables, notifies, curves). Scrubbing the playhead updates the viewport and a details panel together; double-clicking an Animation Blueprint opens it in its recorded state; Pose Watch must be enabled on nodes before recording; teams can add custom tracks (Pose Search does). Docs warn traces grow large if left on. The key design idea: record cheap per-frame state, replay it through the same visualisation as live.

**Unity**: Animation Rigging authors procedural behaviour as constraint components (Two Bone IK, Chain IK, Multi-Aim, Damped Transform, Twist Correction, Override/Blend) added under Rig GameObjects, built on the C# Animation Jobs API, requiring an Animator. So it is a *list of weighted components*, not a graph, with a per-constraint weight. The Playables API underneath is a graph (PlayableGraph with mixers, outputs, custom ScriptPlayables). Timeline is the clip-sequencing layer (details not fetched; unverified here). Lesson: Unity splits the author-facing list (constraints) from the runtime graph (playables).

**Proprietary engines**: Public material is thin. Ubisoft and Naughty Dog talks (above) describe motion matching with markup on long clips; I did not find a primary public description of Frostbite's ANT, so I make no claims about it (a search returned only a credit-line mention). Rockstar: nothing verified. Houdini's KineFX is a real production-side example: a SOP-based procedural character toolset where joints are tagged to assign rig components and rig functions point at the tags; SideFX states APEX is the engine underneath (from SideFX pages; I did not verify rig-VOP or motion-clip details).

**Graph versus list**: engines use both. Authors tune a *list* (constraint stack, IK solver stack, modifier pipeline) when order is linear and the data flows through one pose; they use a *graph* when poses must be blended, layered or branched. FluidDynamics' ModifierPipeline is already the list form; it needs a graph only at the pose-source end.

## 3. Architecture patterns worth copying

- **Typed node graph with a compiled evaluation order.** Nodes have typed ports (pose, float, vec3, bool, transform). Compile the graph once on load to a flat topologically sorted array; evaluate with preallocated pose buffers from a pool (no allocation per frame). Bound runtime cost = node count x bones, which you can report per node.
- **Parameter binding.** Gameplay writes into a flat, typed parameter blackboard (speed, direction, lean, aim target, contact flags); nodes read by name resolved to an index at compile time. Unreal exposes variables on linked graphs similarly (Instance Editable). Keep per-frame lookups index-based.
- **Curves and events in clips.** Float curves (foot contact, blend weights, distance, speed) and point/range events (foot-down, grab, hit frame, warp window with named target) sit on the clip, sampled by clip time, optionally driven by sync markers. Motion Warping's "window + target name" is the model for gameplay-supplied targets.
- **Derive metadata offline.** Use the Animation Modifier pattern: an idempotent apply/revert step that computes contacts (foot speed and height thresholds), distance curves and root-motion speed from the clip, writes them next to the clip, and records a content hash so staleness is detectable. This doubles as an automated quality check.
- **Blend profiles.** Per-bone blend-speed weights applied to transitions and layers, authored once per skeleton.
- **Serialization and versioning.** Versioned text format (human-diffable, mergeable in source control), an explicit `version` field, one migration function per version step, and unknown-field tolerance. Compile text to an in-memory form at load; consider a binary cache later.
- **Hot reload.** Watch files, re-parse and re-compile to a new graph object, then swap at a frame boundary, copying matching parameter values and state-machine state by node id. On a parse or type error keep the old graph and show the error. Tuning-only changes (weights, half-lives, thresholds) can be patched in place without recompiling.
- **Deterministic record/replay.** Fixed timestep, explicit input stream (the parameter blackboard each frame plus the seed), no wall-clock reads. Record inputs only (tiny) and re-simulate to any frame; or also keep a ring buffer of output poses and per-node reports for instant scrubbing, as the Rewind Debugger does. FluidDynamics' deterministic capture mode is already the foundation.
- **Visual debugging.** Per-node pose watch, bone axes, contact/lock markers, IK targets and reach limits, capsule versus root drift, curve and event timelines, and a per-modifier weight/priority/report panel (the existing reports are the data source).
- **Automated checks in the content pipeline.** Reject or warn on: missing contact events on locomotion clips, loop seam pops (first versus last pose and velocity), root-motion speed outside the declared range, skeleton mismatch, unreferenced assets, graph type errors, and foot-slide metrics measured in the deterministic replay. Run them in CI against a golden-capture set.

## 4. Recommended authoring model for FluidDynamics

**Model: a serialized *pose graph* feeding the existing modifier pipeline, with data-driven clips (curves/events), a parameter blackboard, and a live-tweak/record/rewind debugger.** Do not build a visual editor first; make text assets the source of truth and let the debug app edit and re-save them.

**Data assets** (one file each, referenced by stable string ids):
1. `skeleton` / `rig`: bones, IK chains, foot/hand definitions, blend profiles.
2. `clip` sidecar: the clip source (or a procedural generator id plus parameters), loop flag, root-motion mode, **curves** (named float tracks) and **events** (point or range: name, time, payload such as bone, target name, strength). Foot-contact curves and `warp` windows live here.
3. `graph`: pose sources (clip player, blend space, state machine, layer) wired to nodes (blend, inertialize, additive layer, mask with blend profile, modifier slot). The modifier pipeline appears as an ordered list node or sub-asset: weight, priority, enabled, parameters.
4. `params` schema: typed blackboard variables with ranges, defaults and units; the graph and debugger both read it.
5. `profile` (tuning): per-character override of node parameters (half-lives, IK limits, thresholds) layered over the graph, so tuning data is separate from structure and can be hot-patched.

**File format**: JSON with a published JSON Schema (or JSON5/TOML-style comments if the parser is already available; choose one parser, not several). Reasons: diffable, schema-validated with line/column errors, easy to emit from tools later, no new dependency beyond a small header-only parser such as nlohmann/json (unverified as the best choice for this repo). Avoid a custom DSL and avoid embedding a scripting language: transition conditions use a small expression syntax over blackboard variables (comparisons, and/or, thresholds, "time in state"), parsed to bytecode or a closure tree, replacing C++ lambdas. Keep a C++ registration path for custom nodes and modifiers (factory registry with a type name and a typed parameter descriptor so the same descriptor drives serialization, validation and the ImGui inspector).

**Graph versus pipeline**: graph for pose *sources and blending* (it needs branching and layering), pipeline (ordered list) for *modifiers* (it is linear, matches Unity's constraint list and Unreal's IK solver stack, and already exists). Evaluation order is the topological order of the graph, then the modifier list by priority.

**Curves/events**: sampled by clip time, exposed to the graph as signals (e.g. `foot_contact_L` feeds the foot-lock modifier; a `warp` range plus a named target from the blackboard feeds a motion-warp node). Events fire on forward crossing with loop wrap handled; scrubbing never re-fires them.

**Debugger features, minimal to complete**:
1. Live parameter inspector generated from descriptors (extends today's sliders); a save button writes the tuning profile back to disk.
2. File watcher with hot reload (profile first, graph second) and an on-screen error banner on failure.
3. Per-frame ring buffer (a few thousand frames) of blackboard values, node reports, root transform, contact state and optionally the final pose; timeline panel with scrubbing and a pause-and-step mode; a recording can be saved and replayed headless in CI.
4. Gizmos: bone axes, contacts, IK targets, capsule versus root, warp targets, spring state.
5. Pose watch: pick any node, draw its output pose as a ghost skeleton against the final pose.
6. A/B compare of two profiles or two recordings (overlay or diff of foot-slide and root-error metrics).

**Minimal first version that is valuable without an editor** (aim: weeks, not months):
- Text `clip` sidecars with curves and events, loaded and sampled; foot-contact curve consumed by existing foot placement.
- Inertialization node (offset plus spring decay per bone, with the quaternion case from Bollo's talk) replacing cross-fade as the default transition; keep cross-fade selectable for A/B.
- A `profile` file holding the tunable parameters of every existing modifier, with schema-validated load, hot reload and save-from-ImGui.
- Parameter blackboard with typed, named variables and the small expression language for transition conditions; state machines loadable from JSON.
- Record/replay of blackboard inputs with deterministic re-simulation, plus a scrub timeline in the debug app.
- A headless `validate` command that loads assets, type-checks the graph, runs the content checks listed in section 3 and exits non-zero on failure.

Defer: full node graph file for arbitrary topology (start with state machine + layer stack + modifier list serialised), a visual node editor, motion matching, binary asset cache.

## 5. Prioritised implementation steps

1. **Inertialization** as a transition mode (biggest visible gain, independent of file formats). Test: transition pose and velocity continuity at the switch frame; negative control against cross-fade foot-slide metric.
2. **Descriptor-based parameter system** (typed fields with ranges and units) shared by serialization, validation and ImGui. Everything later reuses it.
3. **Tuning profile file + hot reload + save from UI.** Gives designers the live-tweak loop immediately.
4. **Clip curves and events**, plus the offline "derive contacts / distance / root speed" tool with content hash and staleness flag.
5. **Blackboard and expression conditions; serialise state machines and layer stacks.** Removes C++ lambdas from authoring.
6. **Record/replay and scrub timeline;** golden-capture regression set in CI; `validate` command.
7. **Root motion extraction and motion-warp windows** with named runtime targets; stride/orientation warp driven by capsule velocity; distance matching for start/stop.
8. **Secondary motion and look-at chain** nodes (springs on spine, head, props; eyes-head-chest lag), tuned through the profile.
9. **General pose graph serialisation** (blend, mask with blend profile, additive layers) once the pieces above exist.
10. Later: pose search / motion matching with a schema asset (feature channels), small channel count first; optional node-graph editor view on top of the same JSON.

## 6. References (only pages actually opened or seen in search results)

- Bollo, "Inertialization: High-Performance Animation Transitions in Gears of War", GDC 2018: https://gdcvault.com/play/1025165/Inertialization-High-Performance-Animation-Transitions
- Bollo, "High Performance Animation in Gears of War 4", SIGGRAPH 2017 talk: https://history.siggraph.org/wp-content/uploads/2022/09/2017-Talks-Bollo_High-Performance-Animation-in-Gears-of-War-4.pdf
- Holden, Spring-It-On / critically damped springs: https://theorangeduck.com/page/spring-roll-call
- Holden, Dead Blending: https://theorangeduck.com/page/dead-blending
- Unreal, Animation Rewind Debugger: https://dev.epicgames.com/documentation/en-us/unreal-engine/animation-rewind-debugger-in-unreal-engine
- Unreal, Animation Insights: https://dev.epicgames.com/documentation/unreal-engine/animation-insights-in-unreal-engine
- Unreal, Modular Control Rigs: https://dev.epicgames.com/documentation/en-us/unreal-engine/modular-control-rigs-in-unreal-engine
- Unreal, Control Rig forwards and backwards solve: https://dev.epicgames.com/documentation/unreal-engine/control-rig-forwards-solve-and-backwards-solve-in-unreal-engine
- Unreal, Animation Modifiers: https://dev.epicgames.com/documentation/en-us/unreal-engine/animation-modifiers-in-unreal-engine
- Unreal, Motion Warping: https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-warping-in-unreal-engine
- Unreal, Pose Warping (Stride, Orientation, Slope): https://dev.epicgames.com/documentation/en-us/unreal-engine/pose-warping-in-unreal-engine
- Unreal, Distance Matching: https://dev.epicgames.com/documentation/en-us/unreal-engine/distance-matching-in-unreal-engine
- Unreal, Motion Matching / Pose Search schema: https://dev.epicgames.com/documentation/en-us/unreal-engine/motion-matching-in-unreal-engine
- Unreal, IK Rig: https://dev.epicgames.com/documentation/unreal-engine/ik-rig-in-unreal-engine
- Unreal, Blend Masks and Blend Profiles: https://dev.epicgames.com/documentation/unreal-engine/blend-masks-and-blend-profiles-in-unreal-engine
- Unreal, Animation Blueprint Linking: https://dev.epicgames.com/documentation/unreal-engine/animation-blueprint-linking-in-unreal-engine
- Unity, Animation Rigging constraint components: https://docs.unity3d.com/Packages/com.unity.animation.rigging@1.2/manual/ConstraintComponents.html
- Unity, Animation Rigging workflow: https://docs.unity3d.com/Packages/com.unity.animation.rigging@1.4/manual/RiggingWorkflow.html
- Unity, Playables graph: https://docs.unity3d.com/Manual/Playables-Graph.html
- Ubisoft/GDC, Motion Matching and the Road to Next-Gen Animation (2016): https://www.gdcvault.com/play/1022985/Motion-Matching-and-The-Road
- Naughty Dog at GDC 2021 (Motion Matching in The Last of Us Part II listed): https://naughtydog.com/blog/naughty_dog_at_gdc_2021
- SideFX KineFX overview: https://www.sidefx.com/docs/houdini/character/kinefx/overview.html
