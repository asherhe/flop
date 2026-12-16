# Dynamic collision detection in Box2D 3.2.0

**Do not adopt bullet designation as the ordinary spacecraft collision policy.** Use indexed, relative-motion casts to localize contacts that can cross between solver steps, then let Box2D resolve them. This is the lowest-cost option tested that produced an impulse for every expected contact in the high-cap sweep. Keep investigating how long to subdivide after contact before enabling it for welded or multi-craft encounters. Four outer subdivisions are a simpler candidate for the sampled non-grazing 2 m geometry at up to 4 m of relative travel per production outer interval.

## Setup

The standalone probe uses the Box2D 3.2.0 archive pinned at FLOP commit `3aef198`. The archive SHA-256 matched the dependency declaration. It uses four Box2D solver substeps per world step, zero gravity, sleep disabled, default continuous collision, 0.6 friction, zero restitution and the production 8 Hz linear and 6 Hz angular weld settings with critical damping. Production outer intervals at 1x, 5x, 10x and 20x are 16.667, 16.667, 20.833 and 41.667 ms.

- The earlier experiment retained CSVs and a fixture description. This probe reconstructs its head-on, 0.15 m thin, grazing, edge/face, corner/face and separated-control fixtures. It retains the 20% and 80% start phases and adds 50%. The graze uses 1 cm of transverse overlap. The edge/face uses 0.6 m overlap and the corner/face uses a 45° striker. The previous temporary source did not survive, so the fixture offsets are a reconstruction.
- The translational matrix crosses all 13 speeds from 5 through 1,000 m/s, four warps, three phases, six geometries, three mass ratios and four solver frames. The four frames put the target, midpoint or striker at rest or add a +400 m/s boost to the target frame. The striker is the designated bullet for C, with the target tested separately in C-reversed. D uses the fastest craft by initial solver-frame COM speed, breaking ties in creation order. All part bodies of a designated welded craft are bullets.
- The assembly matrix uses 10, 50, 120, 300, 500 and 1,000 m/s, head-on, thin and edge/face geometry, equal aggregate craft masses, and the same warps, phases and frames. The striker is a single body, a compound with three shapes, or three welded bodies. Moderate rotation is 4 rad/s. The long rotating compound and weld have ten parts at 2.2 m spacing. The other craft is a single body.
- The symmetric three-craft matrix crosses the full speed, warp, frame, phase and mass grid for head-on and thin geometry. In C both outside craft are bullets and the middle craft is ordinary, so both intended contact edges have exactly one bullet. D designates just one craft.
- The main matrix uses the previous investigation's 4,000 m/s diagnostic cap. A 240-case sensitivity matrix repeats selected 300–1,000 m/s head-on and thin cases at the 400 m/s production cap. The Box2D diagnostic flag combines linear and angular limiting. The high linear cap leaves angular limiting in effect.

The geometric reference uses swept separating axes for translating rectangles and sampled rigid free flight with bisection for rotation. It looks for first overlap through two outer intervals. The simulations run six intervals. The rotating reference samples at up to 0.025 m of estimated maximum relative point motion per sample and can miss a shorter grazing window. Three-body scoring expects the two middle-craft contacts. Each pair must show a sampled normal impulse above 0.001 N·s to count. The manifold separation reports sampled penetration. The private TOI flag records a rewind separately, even when Box2D produces no sampled normal impulse. A centered two-body response also passes a provisional physical screen if target momentum transfer is within 10% of the analytic perfectly inelastic impulse and the final relative normal speed is within 10% of the incoming speed. The screen is a test choice. No equivalent analytic acceptance bound is inferred for grazing, rotation, welds or three-body response.

## Detection and response

| Policy | Two-body translation misses / 9,108 | Later translation impulses | Assembly misses / 6,912 | Three-body cases with both impulses / 3,744 |
| --- | ---: | ---: | ---: | ---: |
| A, default | 5,464 | 3,524 | 3,964 | 1,338 |
| B, all bullets | 5,464 | 3,524 | 3,964 | 1,338 |
| C, striker or outer craft bullets | 2,099 | 6,889 | 1,420 | 2,269 |
| C-reversed, target or middle craft bullet | 4,340 | 4,654 | 3,137 | 827 |
| D, fastest craft bullet | 741 | 8,247 | 429 | 1,321 |
| E2, 2 outer subdivisions | 3,108 | 2,176 | 2,168 | 2,388 |
| E4, 4 outer subdivisions | 2,024 | 1,484 | 1,456 | 2,760 |
| E8, 8 outer subdivisions | 1,116 | 772 | 994 | 2,970 |
| E16, 16 outer subdivisions | 572 | 56 | 632 | 3,264 |
| E32, 32 outer subdivisions | 380 | 20 | 480 | 3,420 |
| E64, 64 outer subdivisions | 193 | 0 | 192 | 3,612 |
| F, cast-assisted solver steps | 0 | 12 | 0 | 3,744 |

“Later” means the first sampled impulse fell after the geometric reference's outer interval. The translational denominator contains hits inside the reference horizon. The 1,872 intentionally separated translation controls per policy produced zero impulses. Slow corner cases whose reference first impact fell beyond the horizon are outside those totals. A and B matched every recorded correctness field in all 22,128 scenarios, including the production-cap subset.

### Bullet timing and solver-frame dependence

The pinned `solver.c` skips bullet targets in `b2ContinuousQueryCallback`. Only bullets query the dynamic tree in `b2SolveContinuous`, and a body's own CCD eligibility uses its solver-frame motion and extent. The bullet pass runs after broad-phase refit. A TOI can rewind the bullet alone at the end of the step, and a contact impulse can follow in a subsequent world step. The local speeds of the other bodies also affect when their transforms and broad-phase bounds are finalized.

- With a 300 m/s centered approach at 1x and phase 0.5, C in the target frame rewound during the impact interval and transferred 150.63 N·s in the next interval. In the striker's frame C produced zero impulse. The geometry and relative motion were identical. With opposite designation and a +400 m/s boost, Box2D recorded a TOI in the first interval and zero impulse or target velocity change over all six. F transferred about 150.01 N·s in the impact interval in all four frames.
- All four frame variants produced the same hit/miss outcome for F across 2,340 translational case groups with intended hit geometry. For C, 1,376 groups differed across the four frames and 1,358 differed between the two anchor choices. D removed that particular anchor swap discrepancy by swapping the bullet too. It still changed hit/miss in 723 groups across all frames, including common boosts.
- A separate warm-world replay used the neighborhood's Box2D transform and velocity setters to move the origin from the target to the striker after two free-flight steps. The measured separation and relative velocity immediately before the encounter matched at 4.49999952 m and 300 m/s. C transferred 150.63 N·s when the frame stayed with the target and zero after the switch. D transferred 150.63 N·s in both frames, one interval late. F delivered 150.007721 N·s in the impact interval in both. This exercises an in-place solver rebase. Universe-managed neighborhood handoff remains a separate verification.
- Among translational oracle-hit rows with a rewind, C produced a later impulse in 5,232 of 5,323 and no sampled impulse in 12. C-reversed had 1,467 rewind-only rows out of 4,603. D produced a later impulse in 7,206 of 7,283 and no sampled impulse in 12. A TOI or stopped-looking pose alone is insufficient evidence of momentum transfer.
- The centered analytical screen passed 1,020 of 1,872 cases for A and B, 1,566 for C, 1,779 for D, and all 1,872 for E32, E64 and F. F's worst momentum-transfer error on this screen was 6.0%. Uncentered impacts require a different response screen.

### Relative travel envelope

Values below are the lowest sampled relative travel per production outer interval with a missing impulse, in meters. Each entry is 1x / 20x. A dash means that no miss was observed through 16.67 m at 1x or 41.67 m at 20x. These are sampled failure points. Grazing and phase can make misses nonmonotonic.

| Translating geometry | A or B | D | E8 | E32 | E64 | F |
| --- | --- | --- | --- | --- | --- | --- |
| Centered 2 m | 3.00 / 4.17 | 3.00 / 4.17 | — / 33.33 | — / — | — / — | — / — |
| Edge/face 2 m | 2.00 / 2.08 | 2.00 / 2.08 | — / 20.83 | — / — | — / — | — / — |
| Corner/face 2 m | 1.67 / 2.08 | 1.67 / 2.08 | 16.67 / 16.67 | — / — | — / — | — / — |
| 1 cm graze | 0.083 / 0.208 | 0.083 / 0.208 | 0.50 / 0.417 | 1.67 / 2.08 | 4.00 / 1.25 | — / — |
| 0.15 m thin | 0.50 / 0.208 | 0.50 / 0.208 | 3.00 / 2.08 | 8.33 / 10.00 | 13.33 / 12.50 | — / — |

E4 detected all 2,664 sampled head-on, edge/face and corner/face hits with travel at or below 4 m. Combined across those three geometries, E32 detected all 5,364 swept hits, while E64 still missed thin and grazing cases. D also missed a 5 m/s centered and thin case at 10x after adding the +400 m/s boost. A single displacement threshold for the entire fleet is unsupported. Geometry, phase, relative point velocity and the start-of-step frame matter.

### Cast localization and remaining response errors

F casts in relative coordinates using Box2D's translational pair cast or its sweep TOI for rotation. It advances to the earliest positive fraction with 1 cm of relative-motion allowance to expose the manifold, follows with a short contact step sized for 5 cm of estimated relative point travel, then recasts the remaining interval. Box2D supplies the normal impulse and constraint response. This is an experimental split rule with a 16-split cap. It never exhausted that cap in the sweep.

- Maximum sampled F penetration was 2.8 cm for single-body translation or moderate single-body rotation. It reached 20.4 cm with a long compound and 1.07 m with welds. Peak sampled weld stretch reached 21.0 m for F, 20.8 m for E64 and 61.8 m for C and D. A missing impact can also yield a smaller stretch. All tested sampled states were finite.
- F delivered both impulses in the same outer interval in all 3,744 symmetric three-body encounters. Worst penetration reached 1.94 m, including 1.35 m for an unclipped 100 m/s, 20x, 100:1 case. Early contact discovery alone leaves a response problem when the remainder of a coarse step contains ongoing multi-contact or joint motion.
- At the production 400 m/s cap F missed 60 of 240 expected hits. Every miss had a limiting flag. The 144 flagged F cases include initial local velocities beyond the cap, so those misses combine localization and representability failures. The geometric oracle describes the requested free-flight motion. Treat solver range handling as a prerequisite for changing the production cap.
- Configuration G was deferred. The analytic centered impulse screen already supplies a direct-response reference for simple pairs. The F follow-up needs to validate the contact window and joint response before a custom impulse path would be informative.

## Cost and deployment decision

The timing measures one production outer interval at 300 m/s and 20x on Windows, with 64 retained runs per cell. The 256-body layout has 128 independent pairs spaced 3 m apart. Timings include Box2D and, for F, cast search and splitting. They exclude world creation, instrumentation and game-side work. The indexed F pass caches body sweeps and uses sweep-and-prune on conservative swept bounds. Indexed and brute-force F produced identical recorded results and cast counts in all 22,128 correctness scenarios.

| Policy | Two bodies, median / p95 µs | 256 bodies, median / p95 µs |
| --- | ---: | ---: |
| A | 5.2 / 5.6 | 99 / 117 |
| B | 5.5 / 6.0 | 131 / 166 |
| C | 6.9 / 7.5 | 261 / 334 |
| D | 6.5 / 7.0 | 251 / 345 |
| E4 | 25.9 / 27.3 | 632 / 843 |
| E8 | 47.1 / 47.8 | 1,100 / 1,427 |
| E32 | 173 / 186 | 3,451 / 4,549 |
| E64 | 340 / 356 | 6,793 / 8,317 |
| F, indexed | 28.0 / 31.3 | 746 / 943 |

Brute-force F took 15.8 ms median for the 256-body layout in its separate run. The indexed layout took 0.75 ms and used three solver steps at the sampled contact phase. Absolute timings varied between runs. Costs in a single tightly packed contact cluster remain unmeasured.

Use small subdivisions where the geometry and relative travel fit a verified envelope. Carry indexed F forward for thin, grazing and longer-travel encounters. Before production adoption, keep the solver subdivided through persistent multi-contact or weld loading and measure when the response settles enough to resume the larger step. Validate that policy through real neighborhood re-anchoring and the production speed-limit guard. A reliable end-to-end policy for the full matrix still needs validation.

## Reproduction

Build the standalone probe with the normal test preset and the pinned dependency.

```powershell
cmake --preset tests
cmake --build --preset tests --target flop_dynamic_collision_probe
./build/tests/tests/flop_dynamic_collision_probe.exe spot
./build/tests/tests/flop_dynamic_collision_probe.exe rebase
./build/tests/tests/flop_dynamic_collision_probe.exe > build/dynamic-collision.csv
./build/tests/tests/flop_dynamic_collision_probe.exe timing > build/dynamic-collision-timing.csv
./build/tests/tests/flop_dynamic_collision_probe.exe timing-indexed > build/dynamic-collision-timing-indexed.csv
./build/tests/tests/flop_dynamic_collision_probe.exe verify-index
```

The main sweep and timings use Clang 23.1.1 for the probe and the previously built MinGW GCC 16.1.0 RelWithDebInfo library for the pinned Box2D engine. The warm-world replay used the CMake target built entirely with Clang for MinGW. For standalone MinGW binaries the runtime DLLs must be on the launch path or next to the executable. The standard GNU test preset stages them beside its executables. Negative times and interval indices in the CSV mean the event was absent. A pair suffix such as `01` identifies the two craft indices. The impulse times mark the beginning of the step with the first sampled impulse.
