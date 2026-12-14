# Hands and grips: research notes

Scope: reaching, hand shaping, finger placement, contact, holding, two-handed grips, release. Goal: a research-backed target for `fd::interact` (GripController).

Source quality note. Most AAA internals (Naughty Dog, Rockstar) are not public; I found no primary GDC/SIGGRAPH material for TLOU2 or RDR2 hand placement. Statements marked "(unverified)" are from general knowledge, not confirmed in this research pass. Nothing below describes proprietary code beyond what the cited public sources say.

## 1. What good looks like

Observable properties of a convincing grip, each phrased so it can be tested on a pose or a recorded clip:

1. **Contact fidelity.** Every finger intended to touch makes contact: pad-to-surface distance under ~2 mm, penetration under ~2 mm (finger thickness modelled, not zero-width lines). Fingers not in the grasp type (e.g. little finger on a pinch) do not touch and look relaxed.
2. **Grasp type matches object and intent.** Pistol grip = power grasp with index free for trigger; tool handle = power; pen/coin = precision pinch; rope/ladder rung = power wrap; mug handle = hook. Thumb is opposed, not curled like a fourth finger.
3. **Hand pre-shapes during the reach.** Aperture opens before contact and scales with object width; the hand reaches final shape roughly at contact, not after arrival. Literature: maximum grip aperture varies roughly linearly with object size, exceeds object width by a margin, and peaks late in the reach, at about 60-80% of movement time depending on source (Jeannerod 1981/84; Smeets and Brenner 1999, as summarised in the search results).
4. **Reach kinematics.** Hand path is smooth with a bell-shaped speed profile (minimum-jerk, Flash and Hogan 1985), not constant-velocity linear; slight arc for obstacles; wrist leads, orientation settles near the end.
5. **No pops.** Grab, switch of grasp, and release have C1-continuous wrist and finger motion; no frame where a joint moves more than a set angular rate (e.g. >720 deg/s) except where authored.
6. **Plausible arm.** Elbow bends toward the body/outside per a pole target, no hyperextension, wrist within anatomical limits (flexion/extension, deviation), no forearm twist beyond limits, arm does not pass through torso.
7. **Held object is stable.** Hand tracks the object (or object tracks hand) with no relative slip unless the object moves hard; fingers adjust slightly to object motion (Lone Echo: grip "keeps changing after you grab").
8. **Two hands agree.** Second hand lands on the right frame each frame (zero lag), both wrists exert plausible constraint (support hand slightly lags/leads for weapon sway, never detaches).
9. **Release is a story.** Fingers open before the hand withdraws; hand returns along a smooth path to the animation, not a snap.

## 2. How AAA games and engines do it

What is publicly documented:

- **Lone Echo (Ready At Dawn).** GDC talk "It's All in the Hands" (Jacob Copenhaver). Press coverage: only the "gun grip" is hand-animated; every other pose is procedural, derived from "a physical model" of the object and surface, with "complex finger joint optimisation" and estimated IK for elbows and shoulders; grip keeps adapting after the grab; works on both floating physics bodies and fixed geometry. The solver details are not in the sources I could read; slides/video not fetched.
- **The Walking Dead: Saints and Sinners (Skydance).** Per search-result snippet only (page itself returned 403): objects carry multiple grip points and grip splines. I could not verify more.
- **Half-Life: Alyx.** Public Valve wiki shows `prop_handpose`, a point entity that sets the VR hand into a specific pose when the hand is near it (page fetch blocked; summary via search). This confirms the authored-pose-in-the-level pattern. No public hand-pose editor found. Details of Alyx's finger solver are not public.
- **Meta Interaction SDK (Unity), the best-documented authoring model.** `HandGrabInteractable` on the object, one or several `HandGrabPose` entries each holding a wrist transform relative to the object, finger joint rotations, and an optional **Surface** so the grab can slide along a cylinder or curve (with a **Slippiness** 0-1 control). Candidate poses are scored by a position/rotation weighted distance (default 0.8 rotation weight). Poses at several hand scales are interpolated. Finger roles per grab type (Required/Optional/Ignored). Alignment modes: snap on grab, attract during hover, or shape fingers only during hover (the closest thing to pre-shaping). Poses are recorded by miming the grab with tracked hands, mirrored for the other hand, in seconds (Meta developer blog).
- **Unity XR Hands.** Hand Capture records real poses into reusable shape assets (Unity blog, via search). Animation Rigging gives Two Bone IK with a hint (elbow pole) and Multi-Parent constraints for attaching arm effectors to weapon bones (Unity docs/blog, via search).
- **Unreal.** Hand IK Retargeting node blends an IK hand toward the FK hand to keep hands on props (4.27 docs); Control Rig/Full-Body IK for hand placement is documented but I did not retrieve the pages. Line-trace finger IK with Two Bone IK per finger, 3 traces per finger, is a known community recipe, with twist accumulation without pole targets as a stated pitfall.
- **Shooters (off-hand on weapon).** Common practice (documented in Unity tutorials and Game Engine Architecture section "Grabbing and Hand IK"): attach weapon to the dominant hand, then IK the support hand to a socket on the weapon, per-weapon offsets authored, with SmoothDamp or springs adding sway/lag. Procedural recoil layered on the weapon, not the hand.
- **TLOU2 / Uncharted / RDR2.** No hand-grip technique found in public material. Naughty Dog's public GDC 2021 talks were on motion matching and other topics (unverified relevance). Uncharted 4 reportedly built finger tooling for climbing (single social-media comment via a news article). Do not assume details.

Pattern across everything public: **authored hand poses on objects (often few), blended/aligned by IK, with procedural finger fitting only as refinement.** Fully procedural fingers are used where authoring cannot scale (Lone Echo: arbitrary surfaces).

## 3. Research state of the art

- **GRASP taxonomy (Feix et al., 2016).** 33 grasp types; reducible to 17 by hand configuration alone. Organised by opposition type, virtual finger assignment, power/precision/intermediate, thumb position. Practical use: pick a small subset as the enumerated set of hand shape templates.
- **Learned grasp synthesis.**
  - ManipNet (Zhang, Ye, Shiratori, Komura, SIGGRAPH 2021): regresses finger motion from wrist and object trajectories using voxel occupancy plus closest-distance samples; handles grasp, in-hand, bimanual on novel shapes. Later work (GRIP) reports it infers one hand at a time, generalises poorly to new objects and has ~13% more penetration than GRIP.
  - GRIP (2024): pre/post-grasp opening from body and object motion; 0.022 s forward pass on a V100 (~45 fps), needs ~10 future frames (~1/3 s latency), trained only on small hand-held objects (GRAB).
  - GOAL (CVPR 2022): whole-body grasp CVAE (GNet) plus motion in-betweening (MNet) on GRAB; research code under licence.
  - Verdict: research-only for us. Needs GPU, training data under research licences, future-frame lookahead, and no hard contact guarantees. Useful as a source of ideas (distance features, pre-opening) and possibly offline pose generation.
- **Contact-driven authoring.** ContactEdit (CMU, SIGGRAPH 2023): contact areas as editable primitives, IK solves pose, real-time editing, works with custom high-DOF rigs. Ye and Liu (2012): contact sampling plus IK. Practical for *offline* pose building tools, not a runtime dependency.
- **Physics dexterous manipulation.** Physically based grasping control from example, in-hand manipulation: powerful but fragile, expensive, and conflicts with a deterministic kinematic character pipeline. Not recommended.
- **Practical today for a C++ runtime:** (a) authored pose library + blending, (b) analytic/iterative per-finger IK against simple collision geometry, (c) minimum-jerk reach with aperture schedule, (d) grasp-type templates selected by heuristics from object shape. Everything else above is a dataset or tool, not a runtime.

## 4. Recommended design for FluidDynamics

### 4.1 Data model

**Hand pose (per skeleton, per grasp type):** local rotations for every finger joint (3 per finger, 2 for thumb plus CMC), a wrist offset in a canonical palm frame, and per-finger metadata: `contact_pad` joint/offset, `finger_radius`, `role` (Required/Optional/Ignored/Free), `limits`. Ship a small library: `power_wrap`, `power_pistol` (trigger finger free), `hook`, `pinch_tripod`, `pinch_precision`, `flat_palm` (push/lean), `open` (pre-shape), `relaxed`. Poses are open/closed pairs for each so blending is a single scalar (the "synergy" or curl parameter) plus optional per-finger overrides.

**Grip definition on an object** (extend `GripTarget`):
- `shapes`: variant of Cylinder, Box, Sphere, Capsule, Torus segment (ring/rung), Mesh (convex hull set, for contact queries only).
- `grips[]`: each has grasp type, hand (L/R/any), a wrist frame in object space, optional **surface** (slide axis and range, slippiness like Meta's), preferred finger roles, approach cone (axis, half-angle), weight/priority, and a mirror flag so left hand is derived.
- `two_hand_role`: primary / support, with the support frame defined in the primary's or a bone's space (already supported).
- Scale: grips interpolate over object size where a size range is authored.

**Hand anatomy per character:** wrist limits, per-joint limits, finger lengths/radii, palm size, thumb opposition axis. Derive aperture/size ranges from these.

### 4.2 Runtime algorithm (per hand, per frame)

1. **Select grip.** Score authored grips by position distance to the hand's current/predicted wrist, rotation difference (default rotation weight 0.8), approach cone, hand match, and occupancy. Add hysteresis so selection does not flip mid-reach. If the object has only a shape and no authored grip, synthesise one from the shape (cylinder: existing; box: edge/face pinch or wrap by size vs. aperture; sphere: spherical wrap or tripod by diameter; mesh: pick from convex-hull faces, grasp type by size).
2. **Reach.** State machine: Idle -> Anticipate -> Reach -> Contact -> Hold -> Release -> Recover. Reach duration from distance (Fitts-like, e.g. 0.3-0.7 s). Wrist position along a minimum-jerk profile with a mild arc (offset perpendicular to line, scaled by distance, raised to clear object/table). Wrist orientation slerps on its own faster curve, finishing slightly before translation. Optional anticipation: head/eye/torso lean starts before the hand.
3. **Pre-shape.** Finger pose drives from `open` pose: aperture = object width/diameter + margin (~25-40 mm, tuned), peaking at ~70-80% of the reach, then closing so fingertips arrive in contact at t=1. Thumb opens opposite the fingers, not a copy.
4. **Arm solve.** Existing two-bone IK gets: pole target (elbow hint from last stable elbow plus body-relative preferred direction), wrist and forearm twist limits, shoulder/clavicle assist for long reaches, torso lean, and a body-collision capsule check (push elbow/pole away from torso; clamp wrist target out of torso volume).
5. **Finger fit.** Start from the grasp-type pose (not from straight fingers). For each finger required to touch: shape-cast the phalanx capsules (radius = finger thickness) toward the object along curl; close each joint in turn (proximal first) until contact, with distal joint curl coupled to the proximal (synergy ratio ~ 0.66-1 for DIP/PIP, per-pose) so the chain stays natural. Clamp to joint limits; if no contact within range, keep the template pose (no spidering). Thumb: separate solve choosing opposition target (against index/middle pad for pinch, along the palm for wrap), with CMC abduction/opposition before MCP/IP curl. Per-finger target weight smoothed (10-20 Hz low-pass) so contact changes do not pop.
6. **Hold.** Object attachment: either object follows the wrist frame (default) or hand follows the object through IK with a short damped spring. Add slip/adjust: low-amplitude re-fit at 5-10 Hz while the object moves; optional surface slide if the grip has a surface. Authored relaxation: fingers ease a few degrees toward the template pose when the object is static.
7. **Release.** Open fingers first (0.1-0.2 s), wrist keeps position, then blends weight back to the animation along an ease curve. Release pre-opening is the mirror of the reach pre-shape.
8. **Events.** Emit `ReachStarted`, `ContactMade` (the frame to attach/detach the object), `GrabComplete`, `ReleaseStarted`, `Released`, tied to normalised phase, so audio/VFX/gameplay line up with the animation instead of a timer.

### 4.3 Two-handed grips

Primary hand drives the object's pose; support hand targets a frame defined on the object (zero lag because it is evaluated after the primary's solve each frame), solved in the same pass in dependency order: primary -> object -> support. Support-hand weight and sway lag are tunable; a constraint check measures wrist-to-socket error; if the object is too far (arm over-stretch), the system either moves the torso (lean/step hint) or lets the support hand release. Large objects: two symmetric grips with wrist separation set by authoring.

### 4.4 Authoring workflow

1. Place a rigged hand in a viewer (the existing debug visualiser), pose by dragging a wrist and an open/closed slider; optional per-finger override.
2. **Record** a pose: store wrist-in-object-space plus finger angles into a `GripPose` asset. Mirror for the other hand (derive, do not duplicate).
3. **Auto-fit assist:** run the runtime finger-fit against the object shape from the wrist frame to propose finger angles, which the author can accept or tweak (the ContactEdit idea at a lower fidelity).
4. Define optional surface (axis, range, slippiness).
5. Validate in tooling: a batch test that approaches each grip from N directions and reports contact, penetration, joint-limit and pop metrics (see 4.5).
6. Data lives in text/JSON next to the object; hot-reloadable.

### 4.5 Measurable acceptance tests (numbers are starting thresholds, tune with art review)

| Test | Metric | Pass |
|---|---|---|
| Contact | max fingertip-to-surface distance for Required fingers at Hold | < 2 mm (p95 over 200 randomised approaches per grip) |
| Penetration | max phalanx capsule penetration into object shape | < 2 mm, 0 for pad bones |
| Joint limits | fraction of Hold frames outside any limit | 0 |
| Pops | max wrist angular/linear step and finger angular rate across grab/release | wrist < 20 mm/frame at 60 Hz and finger < 720 deg/s except authored |
| Reach | speed profile: single peak, peak at 35-65% of duration, jerk RMS vs minimum-jerk reference | within 25% |
| Aperture | peak aperture/object width | 1.1-1.5, peak at 60-80% of reach, closed to contact at t=1 |
| Arm | elbow hyperextension; wrist/torso collision; forearm twist | 0 frames in violation; twist < limit |
| Grasp choice | each object class (cyl r in [8,60] mm, box, sphere) picks the expected grasp type and thumb is opposed (thumb pad direction vs. finger pad direction angle > 90 deg for wraps) | 100% on the fixture set |
| Two-hand | support-hand wrist error to socket during motion | < 1 mm without sway, bounded by authored lag otherwise |
| Hold stability | wrist-to-object relative motion while object static | < 0.5 mm |
| Timing | `ContactMade` fires within +/-1 frame of fingertip contact | yes |
| Perf | full grip solve per hand | < 0.2 ms on target CPU (sweeps limited to 12 capsule casts per finger) |

Negative controls: break the shape-cast (return no hit) and confirm the contact test fails; feed a zero-radius finger and confirm the penetration test fails; disable pre-shape and confirm the aperture test fails.

## 5. Failure modes and how to avoid them

- **Fingers through objects.** Cause: zero-thickness fingers, no collision on the thumb, curling beyond the contact. Fix: capsule shape casts per phalanx with true radius, thumb solved separately, per-joint stop on first contact, and a final penetration resolve pass pushing joints back along the surface normal within limits.
- **Floating hands.** Cause: IK target frame not on the surface, or the grip chosen for a different hand pose. Fix: authored wrist frames plus a surface-snap check (palm-to-surface distance target), and the contact test above.
- **Pop on grab.** Cause: weight ramp on position only, finger pose switched instantly, grip selection flipping. Fix: weight on position, orientation and fingers each with its own eased curve; selection hysteresis; C1 blend from the animation hand pose captured at grab start.
- **Claw hands.** Cause: all joints curled equally, no grasp type, thumb treated as a finger, little/ring fingers over-curled. Fix: start from a grasp template, coupled DIP/PIP, role-based finger handling (Free fingers relaxed), thumb opposition.
- **Twisted fingers/arms.** Cause: IK without a pole target (noted for Control Rig finger limb IK) and unclamped twist. Fix: pole targets, twist limits, rotation-order handled per joint.
- **Arm through body.** Torso capsule clearance in the pole/target solve.
- **Object size mismatch.** Interpolate grips by size, and refuse (or switch grasp type) outside the range.
- **Authoring explosion.** Mirror poses, derive support-hand grips from primary, procedural fallback from shape.

## 6. Prioritised implementation steps

1. **Metrics harness first.** Implement the test table (contact distance, penetration, pops, aperture, reach profile) over the existing cylinder grips so every change is measured. Add finger thickness to the current curl solver as the first improvement.
2. **Hand pose asset + grasp-type library.** Open/closed pose pairs, roles, limits; rewrite `curl_fingers_to_cylinder` to start from a template with coupled joints and a separate thumb solve.
3. **Reach shaping.** Minimum-jerk wrist profile with arc, separate orientation curve, pre-shape aperture schedule, per-channel blend curves (position, rotation, fingers). Add phase events.
4. **Shape types + grip selection.** Box, sphere, capsule, ring shape casts; scoring with hysteresis; shape-derived procedural grips; size interpolation.
5. **Arm quality.** Pole target and elbow history, wrist and twist limits, torso collision, clavicle/torso assist.
6. **Hold and release.** Slip/adjust re-fit, surface slide, finger-first release, two-hand dependency ordering and over-stretch handling.
7. **Authoring tools.** Record/mirror, auto-fit assist, batch validator, hot reload.
8. **Optional.** Offline learned/contact-optimised pose generation to seed the library (ManipNet/GRIP-style or ContactEdit-style); not a runtime dependency.

## 7. References (URLs seen in this research)

- Feix et al., The GRASP Taxonomy of Human Grasp Types, IEEE THMS 2016: https://ieeexplore.ieee.org/document/7243327 ; PDF https://www.eng.yale.edu/grablab/pubs/Feix_THMS2016.pdf
- Zhang, Ye, Shiratori, Komura, ManipNet, SIGGRAPH 2021 (DOI 10.1145/3450626.3459830): https://history.siggraph.org/?p=121237 ; https://research.fb.com/publications/manipnet-neural-manipulation-synthesis-with-a-hand-object-spatial-representation/
- GRIP, Generating Interaction Poses Using Spatial Cues and Latent Consistency: https://arxiv.org/html/2308.11617v2
- GOAL, Generating 4D Whole-Body Motion for Hand-Object Grasping (CVPR 2022): https://arxiv.org/abs/2112.11454
- ContactEdit, SIGGRAPH 2023: https://arxiv.org/abs/2305.02051 ; https://www.andrew.cmu.edu/user/aslakshm/pdfs/SIGGRAPH2023ContactEdit.pdf
- Real-time grasp pose generation for virtual hand (Caputo thesis): https://www.politesi.polimi.it/retrieve/a81cb05b-642c-616b-e053-1605fe0a889a/Real-Time%20Grasp%20Pose%20Generation%20for%20Virtual%20Hand%20-%20Paolo%20Caputo.pdf
- Lone Echo hands, Road to VR: https://www.roadtovr.com/lone-echos-virtual-hands-unassuming-vr-innovation/ ; https://roadtovr.com/lone-echo-developer-shows-impressive-procedural-hand-posing-system-vr/
- GDC Vault listing, "It's All in the Hands: VR Animation and Locomotion Systems in Lone Echo": https://www.gdcvault.com/play/1024240/contactUs
- Skydance, Saints and Sinners (grip points/splines; page not retrievable, snippet only): https://www.unrealengine.com/tech-blog/skydance-interactive-shows-how-it-injected-vr-physicality-and-melee-combat-in-the-walking-dead-saints-sinners
- Valve `prop_handpose`: https://developer.valvesoftware.com/wiki/Prop_handpose
- Meta Interaction SDK hand grab: https://developers.meta.com/vr/documentation/unity/unity-isdk-hand-grab-interaction/
- Meta hand-pose recording blog: https://developers.meta.com/vr/blog/new-oculus-open-source-library-and-pirates-demo-app-qa-with-developer-luca-mefisto-on-hand-tracking-innovation/?locale=en_GB
- Unity XR Hands tooling: https://unity.com/blog/hand-tracking-tools-for-unity-xr
- Unity Animation Rigging Two Bone IK: https://docs.unity3d.com/Packages/com.unity.animation.rigging@1.0/manual/constraints/TwoBoneIKConstraint.html
- Unreal Hand IK Retargeting (4.27): https://docs.unrealengine.com/4.27/en-US/AnimatingObjects/SkeletalMeshAnimation/NodeReference/SkeletalControls/HandIKRetargeting
- Unreal 4.21 finger IK with line traces: https://gamedeveloper.com/programming/inverse-kinematics-for-fingers-explanation-and-example-in-unreal-engine-4-21
- Arrival in Hell, picking up objects with IK: https://gamedeveloper.com/design/arrival-in-hell-dev-blog-5-picking-up-objects-with-ik
- Game Engine Architecture, Grabbing and Hand IK: https://www.oreilly.com/library/view/game-engine-architecture/9781466560017/xhtml/ch11a.xhtml
- Flash and Hogan 1985, minimum jerk: https://pmc.ncbi.nlm.nih.gov/articles/PMC6565116
- Grip aperture scaling (Jeannerod; Smeets and Brenner): https://pmc.ncbi.nlm.nih.gov/articles/PMC3084940 ; https://personal.fbw.vu.nl/~jsmeets/2001/fingers_and_grasp-EBR01.pdf
