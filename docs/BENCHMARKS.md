# Benchmarks

Recorded on an AMD Ryzen 5 5600X (6 cores / 12 threads), 32 GB, Windows 11, GCC 16.1 `-O3`,
SSE2. Raw output: [`bench_output.txt`](bench_output.txt); machine-readable: [`bench_results.json`](bench_results.json).

Reproduce:

```
cmake -S . -B build/gcc -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/gcc
build/gcc/bench/fd_bench --json docs/bench_results.json
python tools/bench_chart.py
```

All scenarios use fixed seeds and fixed time steps, so two runs differ only in timing.

## Frame cost

![frame cost](images/bench_frame_cost.svg)

One humanoid with a state machine + blend space, foot placement, balance, lean, IK, aim and a
partial ragdoll costs about **30 µs** per frame on one core. The ragdoll (24 particles, 240 Hz
internal step, 6 iterations) is the largest share.

## Crowd scaling

![crowd scaling](images/bench_crowd.svg)

| Characters | 1 thread | 12 threads | Speed-up | Identical results |
| ---: | ---: | ---: | ---: | :---: |
| 1 | 0.020 ms | 0.019 ms | 1.0x | yes |
| 64 | 1.21 ms | 0.24 ms | 5.0x | yes |
| 256 | 4.87 ms | 0.72 ms | 6.8x | yes |
| 1024 | 20.7 ms | 2.70 ms | 7.7x | yes |

(No physics in this scenario.) Results are compared byte-for-byte between the serial and the
threaded run every time.

## IK

![IK convergence](images/bench_ik_convergence.svg)

| Solver | Converged (1 mm) | Mean iterations | Mean error | Cost |
| --- | ---: | ---: | ---: | ---: |
| Two-bone (20k targets) | — | 1 | 2.5e-7 m (max 9.5e-6 m) | 2.4 µs incl. pose reset |
| FABRIK, 8 segments | 100% | 5.0 | 0.47 mm | 3.1 µs |
| CCD, 8 segments | 98.4% | 28.9 | 0.69 mm | 49 µs |
| FABRIK + 40° cone limits | 82.5% | 28.6 | 25 mm | 45 µs |
| CCD + 40° cone limits | 85.9% | 45.5 | 24 mm | 108 µs |

FABRIK reaches 1 mm in a few iterations except near full extension; CCD needs many more,
especially for far targets. With a 40° cone on **every** joint of a straight chain, a share of
random targets is simply outside the limited reach, so 100% is not attainable; the solvers
then stop at the closest limited pose (mean 24–25 mm away). Before FABRIK finished limited
solves with limit-aware CCD sweeps it converged on only 41% (mean error 0.36 m).

## SIMD

![SIMD vs scalar](images/bench_simd.svg)

Pose blending is 1.5x faster with SSE2; motion-matching search 2–3x (with an early-out after
the trajectory features).

## Memory

* Fully equipped character instance: **31.8 KiB** in 105 allocations, all at set-up / warm-up.
* **0** heap allocations over 600 steady-state frames (also enforced by the `alloc/` test).
* A 50-bone pose: 2000 bytes. Three procedural locomotion clips (shared): 56 KiB.
* Motion-matching database: 177 frames = 49.5 KiB (28 floats x 2 per frame plus refs).

## Stability

20,000 frames (5.5 minutes at 60 Hz) with every system on, varying speed and direction over
bumpy terrain:

| Run | Invalid poses | Pipeline rollbacks | Peak local bone speed |
| --- | ---: | ---: | --- |
| No physics | 0 | 0 | 24.6 rad/s (calf, running) |
| Physics, a 12 N·s shove to the chest every 1.5 s | 0 | 0 | 80.5 rad/s (chest, within 4 frames of a shove) |

Peaks with physics occur only in the frames right after an impact. Two ragdoll defects were found
and fixed through this run: an ill-conditioned twist estimate for bones with two children, and
world-space drive springs fighting a shoved body (see [decisions](DECISIONS.md#004--xpbd-particle-ragdoll-rather-than-a-rigid-body-engine)).

## Test-suite strength

`tools/mutation_check.py` injects eight realistic defects (quaternion product sign, knee bend
direction, attachment grip, SIMD hemisphere test, XPBD correction sign, pelvis rule, spring
integration, motion search comparison). All eight make the suite fail.
