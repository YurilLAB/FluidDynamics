# Feet and terrain: what AAA quality looks like and how to build it

Scope: bipeds and quadrupeds on slopes, stairs, edges and uneven ground. Baseline: `FootPlacement` (one vertical ray per animated ankle, pelvis follows the lowest foot, height-threshold plant weight, analytic two-bone IK, springs) and `BalanceModifier` (static CoM vs support polygon). Locomotion clips are in-place and a spring controller moves the root, so planted feet slide.

Evidence labels: sources I read are cited; "(unverified)" marks claims from search snippets or secondary sources; proprietary internals are not guessed. Public AAA tolerances in numbers were not found, so the numeric thresholds in section 1 are proposed targets, not published standards.

## 1. What good looks like (measurable)

A foot is "in stance" when its contact signal says so (see section 4). For a whole-character test run, record per frame: ankle/heel/ball/toe world positions, ground height and normal under each, contact flags, pelvis position, root velocity.

| Metric | Definition | Proposed target |
|---|---|---|
| Stance skate | Horizontal speed of the contact point (ball or heel) during stance, measured against the ground, after the first 2 frames of a contact | p95 <= 1 cm/s, max <= 3 cm/s on any terrain; also max horizontal slip per stance <= 1 cm |
| Float | Sole-to-ground gap while contact flag = 1 | p99 <= 0.5 cm, max <= 1 cm |
| Penetration | Depth of heel/ball/toe below the surface at any time | max <= 1 cm; mean 0 |
| Contact timing error | Difference between the contact start/end frame in the output and in the source animation (or the IK plant/unplant times) | <= 2 frames at 30 Hz (about 66 ms), mean <= 1 |
| Pelvis smoothness | Third derivative (jerk) of pelvis height relative to the animated pelvis, plus step-to-step pelvis vertical delta | no spike above 3x the flat-ground baseline jerk; per-frame vertical delta caused by IK <= 2 cm on non-step terrain |
| Pops | Frame-to-frame change in foot position or rotation not explained by animation velocity | no single-frame jump > 2 cm or > 10 deg |
| Leg stretch | Hip-to-ankle distance / full leg length | <= 0.995 normally, never > 1.0 (IK must clamp, not stretch) |
| Slope alignment | Angle between sole plane and ground plane at mid-stance | <= 3 deg on slopes below the limit |
| Swing clearance | Lowest toe height over terrain during swing | >= 2 cm over any tread/lip on the path; no toe stubbing into riser |

The Kovar et al. cleanup paper frames the same thing: footplant constraints must be satisfied exactly while changes stay smooth; blending the correction into neighbouring non-constrained frames hides the transition.

## 2. How shipped engines and games do it

**Unreal Engine 5 (primary docs).** Epic's "Pose Warping" documentation covers three nodes in the Animation Warping plugin:
- *Stride Warping*: scale = locomotion speed / root-motion speed; scales foot stride to match capsule speed; a pelvis IK foot solver pulls the pelvis down toward IK feet when legs would over-extend (spring interpolation, alpha to retain original pelvis motion, max distance, iteration count); options to clamp IK to FK limits and orient by floor normal.
- *Orientation Warping*: rotates feet/pelvis toward the locomotion direction with the spine absorbing twist, with a rotation interpolation speed and a threshold (default 90 deg) for large changes.
- *Slope Warping*: pelvis bone, IK/FK feet with foot size, max step height, separate interpolators for pelvis offset, floor normal and floor offset, "pull pelvis down" toggle. The docs describe it as warping feet to the floor normal for inclines and stairs. A translated page marks it as in development; check the current English page.
- *Foot Placement node* (`FAnimNode_FootPlacement`, AnimationWarping plugin): per-leg definitions, trace settings, interpolation settings, pelvis settings, plant settings. Plant settings seen in the Python API reference: `speed_threshold` (planted below this foot speed taken from FK speed curves), `unalignment_speed_threshold` (fully unplanted above it, intended to cover the foot roll phase), `lock_type` (Unlocked, PivotAroundBall, PivotAroundAnkle; a fully locked mode is also listed, aimed at mechanical creatures), `unplant_radius` / `unplant_angle` and `replant_radius_ratio` / `replant_angle_ratio` (hysteresis for breaking and re-establishing a lock), `distance_to_ground` (planted and fully aligned within this distance), `min/max_extension_ratio` (limb extension limits), `adjust_heel_before_planting`, `ankle_twist_reduction`, `separating_distance` (keep feet apart), and a per-leg disable-lock curve. `plant_speed_mode` chooses Graph (root-motion attributes) or Manual (per-foot curve names). A forum reply states the plant alpha is derived from the FK speed curve between the two thresholds and that the foot aligns to ground as soon as the trace hits unless alpha says otherwise.
- *Distance Matching* (docs + Lyra): distance curves baked into clips (negative = distance remaining to stop/pivot, positive = distance travelled); the pose is chosen by distance to target, which keeps start/stop/pivot feet from skating.

Take-away: Epic's stack uses animation-derived speed curves for contact, a lock with hysteresis, stride/slope warping upstream of IK, and pelvis solving that respects leg reach.

**Guerrilla, Horizon Zero Dawn (player).** From the traversal talk slides: animation controls timing via "foot rest" events; code chooses positions from game state and physics probes; foot rays start at knee height; two-bone IK ankle-knee-hip plus pelvis adjustment; vertical-only fixes left floating feet so extra probes correct in several directions; ground gradient from averaging several probes (filters small bumps) builds a contact plane; 50 deg max slope; probe results arrive asynchronously and are used one frame late. Machines/creature internals were not found in sources I could read (unverified).

**Ubisoft.** GDC 2016 "Fitting the World: A Biomechanical Approach to Foot IK" (Roche, Torres-Cros): moves from reactive foot IK (sluggish against snappy knee motion, looks procedural) to a predictive biomechanical solver that preserves animation detail. Algorithm details are behind the paywall (unverified). La Forge's Learned Motion Matching article lists foot locking plus IK as the final polish over motion matching output. Clavet's For Honor motion-matching talk is the origin of using foot position/velocity in the match features.

**Rockstar RDR2 horses.** The GDC 2021 horse slides (as seen in search results) say IK alone did not deliver what they wanted and ask about adding dimensions such as surface; press coverage says the game selects bespoke animations by terrain type/depth and gaits have min/ideal/max speeds. Implementation details of foot IK not confirmed (unverified).

**Indie/other.** Rosen (Overgrowth, GDC 2014) shows few keyframes plus procedural layers; the specific foot method was not verifiable from accessible pages. Rune Skovbo Johansen's Locomotion System (Unity, 2009 thesis): blends walk/run cycles by velocity, ray casts to ground, IK on legs only, any leg count including quadrupeds, purely kinematic. Unity Final IK "Grounder" and common assets: lowest-foot pelvis adjustment (AnyIK documents this), optional heel handling; Animation Rigging grounders use a pelvis constraint ordered before two-bone IK and a plant weight so feet tilt to the surface only when planted (community projects, not official Unity docs).

## 3. Research state of the art

- **Kovar, Schreiner, Gleicher 2002 footskate cleanup**: per-frame IK to satisfy plant constraints exactly; when the hip cannot reach, project the root to the nearest feasible position, filter the projections over time, and stretch the leg slightly to cover the residual; blend changes into unconstrained frames; blend ankle orientation to avoid jumps when switching heel-only/ball-only/flat contact. Wisconsin released a BSD C++ library.
- **Contact detection**: height + velocity thresholds are the heuristic baseline. UnderPressure (Mourot et al., SCA 2022) predicts vertical ground reaction force with a network; contact labels (5% body weight threshold) reach about 95% accuracy at 100 Hz and beat height/velocity heuristics, notably on skate-corrupted motion; then IK-based cleanup. For a procedural framework the practical lesson is to author contact as data (curves or markers) rather than infer it from the pose.
- **Motion matching + locking** (Clavet 2016; Naughty Dog's TLOU2 talk at GDC 2021 per their blog): matching on foot position/velocity keeps stride aligned; residual mismatch is removed by foot lock + IK. Sources describe motion matching as still prone to body/root misalignment causing foot sliding.
- **Dynamic balance**: Pratt et al. 2006 Capture Point: ICP = x_com + v_com / omega, omega = sqrt(g / z_com). If the capture point is inside the stance foot's support polygon the character can recover without stepping; otherwise it must step, and the step target lies in the capture region. This gives a principled trigger and target for step reactions.
- **Quadrupeds**: Zhang et al. SIGGRAPH 2011 (UBC/Disney/INRIA) physics-based quadruped gaits and transitions with separate foot placement for front and rear frames; EPFL work (Nature Comms 2024) frames gait transition as viability. For games the dominant approach is gait phase offsets + per-leg stance/swing + terrain-adapted foot targets, with the trunk pitch/roll solved from leg support positions (Johansen's thesis, Rockstar horse talk above).
- **Footstep planning** (Kapadia et al., Rutgers, dynamic footstep planning, CEIG 2013) appears in searches (unverified detail).

## 4. Recommended design for FluidDynamics

### 4.1 Diagnosis of the present system
1. No stance lock: foot position follows animated ankle + height delta, so root/clip speed mismatch = skate. This is the largest quality gap.
2. Contact = ankle height threshold: wrong on slopes (ankle height changes while planted), on stairs, and at foot roll.
3. One ray at the ankle: cannot see toe over an edge or heel off a step; foot plane is not fitted; the foot can penetrate the stair nosing.
4. Offsets are relative to root height, so they are wrong whenever the ground is not locally planar around the root. The pelvis follows only the lowest foot, with no reach awareness.
5. No predicted landing, no swing clearance, no stepping response.

### 4.2 Components

**A. Contact data carried by animation.** Per clip and per foot, a contact curve c(t) in [0,1] (0 swing, 1 stance), plus optional ball/heel sub-phase curves (heel-strike, flat, heel-off, toe-off). Source: authored, or auto-generated offline from foot height + speed with hysteresis, stored in the clip. Also store: clip stride length (root travel per cycle) and per-foot plant events. These drive locking, stride warping, and foot-roll weighting; keep the height threshold only as a fallback when a clip carries no curve. Expose a `contact_curve` in the clip format and a tool that reports clips whose derived and authored contacts disagree.

**B. Locomotion speed matching (prevents skate at the source).** Playback rate = root speed / clip speed within [0.85, 1.15]; beyond that blend clips of different speed (already available in blend spaces) and apply stride warping: scale the foot offset from the hip-pelvis axis in the swing phase so that stance-foot velocity relative to the root equals -root velocity. Distance matching for starts, stops and pivots (distance curves baked per clip as in Lyra). Orientation warping for strafing/turning.

**C. Foot locking.** State machine per foot: Swing -> Plant -> Locked -> Release. On entering stance (contact curve crosses 0.5 rising) record world contact point and yaw; while locked, IK target = locked point (blended in over the first ~3 frames via alpha, not snapped); release on contact curve crossing the falling threshold or when error to the animated foot exceeds `unplant_radius`/`unplant_angle` (hysteresis: replant needs error below ~0.5 of unplant). Blend the lock alpha out over the toe-off roll, using the ball/toe sub-phase, so the foot pivots around the ball (PivotAroundBall) rather than freezing flat. Where the lock cannot be reached (leg fully extended), apply Kovar-style handling: move the pelvis first, then allow a tiny leg stretch (<= 1-2%) with a filtered projection, never an abrupt clamp.

**D. Ground probing.** For each foot: ray (or short sphere/capsule sweep) at heel, ball and toe (3 casts) from above the animated sole, plus a forward sweep along the predicted swing path. Fit a plane through the three hits (rejecting hits > ~20 cm in height difference as edges; fall back to the two lower points); heel/toe height difference gives sole pitch and the toe-bend angle (rotate the toe bone only when the toe hit is higher than the plane). Limit slope to ~50 deg (the value used in HZD's player). Average several probes for gradient (HZD does this to reject bumps). Allow probe results one frame late if casts are async; compensate by predicting the foot position.

**E. Pelvis.** Compute per-foot required offset against the animated pose (not just root height). Pelvis target = weighted combination: lowest-foot drop for reach, plus a fraction of the average to avoid body sinking on one-sided steps; weights by stance state. Raise the pelvis when a stance leg cannot reach (never leave the foot floating). Clamp so no leg exceeds 0.99 of full length and the knee bend stays natural, using a smooth reach function (the `softness` option already exists). Interpolate with critically damped springs (half-lives: pelvis ~0.08-0.12 s down, shorter up) plus a velocity-limited fall to avoid pops; drive pelvis tilt from the stance-foot plane normals (small, <= 10 deg).

**F. Predictive placement for swing feet.** Each swing foot has a predicted landing = animated foot position at contact time (from the clip's contact time and the root path over the remaining swing). Ray cast there; the target ground height/normal for the landing is blended in over the swing by remaining time fraction (rise with a smoothstep). Add clearance: lift the swing arc so toe height >= terrain along the path + 2 cm; on stairs, detect risers with the forward sweep and raise the foot earlier. This replaces reactive-only IK (Ubisoft's published motivation for the predictive approach).

**G. Stairs.** Treat stairs as discrete steps: the landing probe snaps to the tread, the foot orientation stays flat (reject slope-averaging across nosings), the pelvis follows the smoothed average tread height with a rate limit, and the clip is chosen/warped to the step cadence (tread depth vs stride). Test with 18 cm riser / 28 cm tread plus irregular stairs.

**H. Balance and stepping.** Upgrade `BalanceModifier` from static to dynamic: compute the capture point from CoM position/velocity; if it leaves the support polygon, request a step to the nearest feasible foothold in the capture region (cap step length at ~0.6 leg length); otherwise shift pelvis and arms. Keep this off the critical path until A-G are stable.

**I. Quadrupeds.** Per-leg state machines as above with gait phase offsets from the clip (or gait generator), per-leg contact curves, trunk pitch/roll solved from the front/rear leg pair heights (so the spine follows the slope), per-leg reach limits, and FABRIK/two-bone with the same lock logic (lock type "fully locked" for hooves). Separate front and rear frames when placing feet (as in the 2011 quadruped paper). Gait speed ranges (min/ideal/max) with transitions at range boundaries.

### 4.3 Runtime order per frame
1. Sample animation + contact curves. 2. Apply playback-rate/stride/orientation warping. 3. Update root. 4. Probe ground at heel/ball/toe and landing points. 5. Update lock state machines. 6. Solve pelvis (reach-aware). 7. Solve legs (IK with soft reach, Kovar-style fallback). 8. Align feet/toe bend. 9. Apply smoothing/limits. 10. Record metrics (when under test).

### 4.4 Acceptance tests (automatic, headless, deterministic)
Scenes: flat; 5/15/30/45 deg slopes (up, down, traversing); 18 cm stairs up and down; random rough heightfield (amplitude 5 cm, wavelength 0.5 m); single 25 cm ledge step-down; narrow edge (foot half over); moving platform; quadruped on the same terrains. Speeds: 0.3, 1.0, 2.0, 4.0 m/s and speed ramps; turns of 90/180 deg.
Pass criteria (proposed): stance skate p95 <= 1 cm/s; float p99 <= 0.5 cm; penetration max <= 1 cm; contact timing error <= 2 frames; no leg stretch beyond 1.005; pelvis jerk spike <= 3x flat baseline; no single-frame pop > 2 cm/10 deg; swing toe clearance >= 2 cm on stairs; slope alignment <= 3 deg mid-stance; foot never below ground at the toe on stair nosings. Negative controls: disable locking and confirm the skate test fails (so the test is not vacuous); inject 2 cm ground noise and confirm the smoothing path stays within limits; re-run at 30 and 120 Hz to check frame-rate independence.

## 5. Prioritised implementation steps
1. Metrics harness first: stance skate, float, penetration, pelvis jerk, pops, leg stretch, contact timing; terrain scenes above; baseline numbers for the current system.
2. Contact curves in the clip format + offline auto-generation + fallback; use them in place of the height threshold for the plant weight.
3. Foot locking with hysteresis and Kovar-style reach handling; this alone removes most visible sliding.
4. Playback-rate matching and stride warping (then orientation warping, then distance matching for starts/stops).
5. Heel/ball/toe probing, plane fitting, toe bend, pivot-around-ball lock; edge handling.
6. Reach-aware pelvis with tilt, and predictive landing + swing clearance + stairs logic.
7. Quadruped path: trunk pitch/roll from leg pairs, per-leg state machines, gait speed ranges.
8. Dynamic balance (capture point) and step response.

## 6. References (URLs seen in this research)
- Epic, Pose Warping (stride/orientation/slope): https://dev.epicgames.com/documentation/en-us/unreal-engine/pose-warping-in-unreal-engine
- Epic, Foot Placement node API: https://dev.epicgames.com/documentation/unreal-engine/API/Plugins/AnimationWarpingRuntime/FAnimNode_FootPlacement
- Epic, Foot Placement node properties: https://dev.epicgames.com/documentation/en-us/unreal-engine/python-api/class/AnimNode_FootPlacement
- Epic, Foot placement plant settings: https://dev.epicgames.com/documentation/en-us/unreal-engine/python-api/class/FootPlacementPlantSettings
- Epic, lock type enum: https://dev.epicgames.com/documentation/en-us/unreal-engine/API/Plugins/AnimationWarpingRuntime/EFootPlacementLockType
- Epic forum, plant alpha thread: https://forums.unrealengine.com/t/foot-placement-node-option-to-gradually-match-the-ground-normal-on-planting/2687590
- Epic, Distance Matching: https://dev.epicgames.com/documentation/en-us/unreal-engine/distance-matching-in-unreal-engine
- Epic tech blog, Lyra animation: https://www.unrealengine.com/tech-blog/adapting-lyra-animation-to-your-ue5-game
- Kovar, Schreiner, Gleicher, Footskate cleanup: https://research.cs.wisc.edu/graphics/Gallery/kovar.vol/Cleanup
- Footskate solver library: https://research.cs.wisc.edu/graphics/Gallery/FootskateSolver
- Mourot et al., UnderPressure: https://arxiv.org/pdf/2208.04598
- Ubisoft, Fitting the World (GDC 2016): https://gdcvault.com/play/1023009/Fitting-the-World-A-Biomechanical
- Ubisoft La Forge, Learned Motion Matching: https://www.ubisoft.com/en-us/studio/laforge/news/6xXL85Q3bF2vEj76xmnmIu/introducing-learned-motion-matching
- Clavet, Motion Matching and the Road to Next-Gen Animation: https://www.gdcvault.com/play/1022985/Motion-Matching-and-The-Road
- Guerrilla, Player traversal in Horizon Zero Dawn: https://www.slideshare.net/guerrillagames/player-traversal-mechanics-in-the-vast-world-of-horizon-zero-dawn
- Rockstar, RDR2 horses GDC 2021 slides: https://gta.com.ua/img/news/making-horses-rdr2-gdc2021.pdf
- Rosen, An Indie Approach to Procedural Animation (GDC 2014, listing only): https://gdcvault.com/play/1020049/contactUs
- Johansen, Locomotion System: https://runevision.com/tech/locomotion/ and thesis https://runevision.com/thesis/rune_skovbo_johansen_thesis.pdf
- Pratt et al., Capture Point: https://cs.utexas.edu/~shivaram/readings/b2hd-PrattCDG2006.html
- Zhang et al., quadruped gaits (SIGGRAPH 2011): https://www.cs.ubc.ca/~van/papers/2011-TOG-quadruped/paper.pdf
- Naughty Dog at GDC 2021 (motion matching in TLOU2): https://naughtydog.com/blog/naughty_dog_at_gdc_2021
- Unity community grounder on Animation Rigging: https://github.com/rob1997/Grounder
