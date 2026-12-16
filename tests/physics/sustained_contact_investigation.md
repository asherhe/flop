# Sustained contact resolution

Sustained stepping fixes contact penetration in the worst welded replay, but the weld still stretches about 6 m. It also improves both 100:1 three-body impacts, which still penetrate hundreds of millimeters with the tested adaptive policies. Carry F4 forward for contact localization and settling experiments. A production policy needs a separate envelope for simultaneous high-mass-ratio contacts and a separate limit for weld deformation.

## Setup

The probe reuses the dynamic-collision study's pinned Box2D 3.2.0 fixtures and indexed cast. The priority cases retain their original warp, phase and frame. They run for six production outer intervals, except for the 1 s repeated-compression fixture. Each world step uses four Box2D solver substeps. The main comparisons use 2,000 and 4,000 m/s world caps. The 2,000 m/s sensitivity grid sweeps 1x, 5x, 10x and 20x and four solver frames, over a common 0.25 s observation window or 1 s for compression. Contact phase is held as a fraction of the outer interval. The initial gap therefore changes with warp.

| Policy | Rule after the cast reaches contact |
| --- | --- |
| F0 | the dynamic-collision study's single short contact step, followed by a recast of the remainder |
| F1 | Fixed allowance divided by the cast's estimated relative point speed, through the end of the current outer interval |
| F2 | Same fixed rule, carried across outer intervals until there has been 10 ms without measured dynamic contact |
| F3 | Recompute the step from current relative contact-point speed, with the same episode exit rule |
| F4 | F3 with at most 2× planned timestep growth during fine stepping. The ramp continues after exit until the planned step reaches the fine-step ceiling. |

F1–F4 use allowances of 1, 2.5, 5 and 10 cm, a 4.167 ms fine-step ceiling and a 1 µs floor. The cast-to-impact advance retains the dynamic-collision study's approximately 1 cm pad, which isolates the post-impact rule. The allowance sets a planned step, and solver velocity changes inside that step can exceed the estimate. F3 and F4 use the largest relative velocity magnitude sampled at fresh manifold points within 2 cm. The episode stays dynamic when these points move faster than 0.05 m/s or the solver reports a significant impulse. Quiet contact requires at least one point within 5 mm and 10 ms under the speed and impulse thresholds.

The probe measures fresh rectangle overlap by separating axes after every world step. It also records the solver's cached manifold separation for comparison with A, weld anchor stretch, per-craft and total momentum in the initial system COM-velocity frame, total angular momentum, and kinetic energy after subtracting external work. A significant impulse has a summed normal impulse over the step consistent with an average force of at least 200 N or five times the initial inelastic pair impulse per second, whichever is larger. The compression fixture adds the steady load to that threshold. Significant duration is the sum of those step lengths. The CSV also records the time span from the first through last such step. These are time brackets whose resolution depends on the world step.

## Priority results

Peak post-step penetration in meters at the 2,000 m/s cap. F1–F4 use the 2.5 cm allowance in this table. F0 uses its existing 5 cm contact step.

| Fixture | F0 | F1 | F2 | F3 | F4 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 100 m/s, 20x, 100:1 three bodies | 1.350 | 0.496 | 0.496 | 0.532 | 0.532 |
| 1,000 m/s, 20x, 100:1 three bodies | 1.944 | 0.729 | 0.729 | 1.306 | 1.306 |
| Long rotating compound | 0.204 | 0.0107 | 0.213 | 0.0107 | 0.0107 |
| Long rotating weld, worst recorded penetration | 1.070 | 1.053 | 0.0103 | 0.0103 | 0.0103 |
| Centered analytical impact | 0.0181 | 0.0121 | 0.0121 | 0.0121 | 0.0121 |
| Thin graze | 0.0091 | 0.0096 | 0.0096 | 0.0096 | 0.0096 |
| Repeated catches into compression | 0.133 | 0.134 | 0.131 | 0.129 | 0.119 |
| Long rotating weld, worst recorded stretch | 0.0285 | 0.0130 | 0.0130 | 0.121 | 0.119 |

- In the long-weld replay F1 hands back a full outer interval after the first boundary. Its 1.05 m peak occurred at that interval's end. F2–F4 keep stepping finely across the boundary and hold peak penetration near 1 cm. The non-welded compound with the same mass, shape placement, spin and approach stayed within 1.33 cm even with F0.
- F4's growth limit helped in the original long-compound replay. At 1 cm allowance the peak fell from 17.0 cm with F3 to 0.75 cm with F4. The benefit varied by warp and phase. In the sensitivity grid, the same compound and 2.5 cm allowance reached 16.6 cm at 10x with F4 and 1.07 cm at 20x. The allowance controls the planned integration step. Penetration has to be measured separately.
- The 1 cm allowance brought the two three-body peaks to 0.263 and 0.311 m with F1 or F2, versus 0.340 and 0.648 m with F4. At the original warp, F1 and F2 reach the same peak because it occurs within the first outer interval. F2 can continue resolving the episode past that peak, at substantially higher cost.
- All five centered policies transferred 150.005–150.008 N·s to the target, compared with the analytic 150 N·s for a perfectly inelastic, equal-mass encounter. F4 reached the quiet screen at 20.8 ms versus 33.3 ms for F0. The thin graze produced an impulse in all five policies and then separated. F4's significant impulse bracket was 0.083 ms versus 20.8 ms for F0. The brackets include the time discretization.

## What caused the remaining errors

**Post-impact step duration explains the large welded-case penetration.** With continuous fine stepping its 1.07 m depth fell by roughly two orders of magnitude at every tested warp. F4 at 2.5 cm ranged from 1.03 to 1.09 cm across the four warps and four frames. The corresponding weld anchor stretch went from 5.74 m in F0 to 6.19 m in F4 in the priority replay. The stretch was a different response error from geometric overlap.

**Weld deformation persists under much finer integration.** A 25 µs uniform reference gave 6.41 mm of penetration and 6.56 m of weld stretch. Raising only the weld frequencies from 8/6 to 32/24 Hz at that timestep brought stretch down to 2.04 m. The collision-free rotating weld also stretched 0.220 m at 25 µs with production frequencies and 0.032 m with the stiffer weld. In the dynamic-collision study's worst stretch fixture, the same fine reference still stretched 19.36 m, versus 6.05 m with stiffer welds. The stiffer setting raised penetration there from 2.45 mm to 36.4 mm. These are diagnostic changes that isolate joint compliance and coupling.

**The 100:1 three-body residual is sensitive to contact solving under simultaneous load.** Neither case contains a weld. At fixed 25 µs the two peak depths were 73 and 707 mm. At 12.5 µs they shrank to 38 and 321 mm. At the same 25 µs with equal masses they shrank to 0.59 and 3.16 mm. Increasing contact stiffness from 30 to 120 Hz changed the 25 µs high-ratio depths to 63 and 615 mm. Increasing push-out speed from 3 to 30 m/s left those peaks identical at recorded precision. The residual is timestep-sensitive and strongly tied to mass ratio and simultaneous contacts. The sweep establishes neither a converged hard-contact limit nor a practical fine timestep for these encounters.

## Quiet compression, cost and frame sensitivity

The compression fixture starts with a symmetric three-body catch at 30 m/s, then applies an outward 8 N·s kick to each outside body at 70 ms and maintains a 120 N inward force on each. The subsequent catch transitions into sustained compression. At 20x and 2.5 cm, F4 first requalified as quiet after the kick at 0.629 s, versus 0.750 s for F0 and 0.797 s for F2. F0 and F4 spent 43.3 and 2.5 ms respectively in significant-impulse steps, with first-to-last spans of 229 and 189 ms. F2 and F4 finished quiet in all 16 warp/frame variants, compared with one variant for F0. The 100 µs uniform reference in the priority frame reached quiet at 0.214 s with 3.88 mm of peak penetration, compared with 119 mm for F4. Quiet contact and a small peak penetration are separate acceptance measures.

Representative solver-only cost per complete encounter below uses the local Windows median of three runs at 2,000 m/s. Each entry gives milliseconds and additional Box2D world steps relative to the unsplit schedule. Timers include the world step and any applied compression load. Fresh geometry, measurements, and cast scheduling are recorded separately in the CSV. The timings exclude game-side work and have no production budget meaning on their own.

| Fixture | F0 ms / extra steps | F2 ms / extra steps | F4 ms / extra steps |
| --- | ---: | ---: | ---: |
| Centered | 0.061 / 2 | 0.92 / 122 | 0.11 / 9 |
| 100 m/s triple | 0.17 / 9 | 9.26 / 964 | 0.76 / 82 |
| 1,000 m/s triple | 0.12 / 6 | 89.74 / 9,664 | 1.42 / 119 |
| Long compound | 0.11 / 4 | 4.62 / 807 | 3.17 / 636 |
| Long weld | 0.23 / 4 | 9.51 / 511 | 8.41 / 460 |
| Compression | 0.45 / 2 | 7.42 / 765 | 1.78 / 177 |

For 100 and 1,000 m/s triples, F4's 2.5 cm peak ranges across warps and frames were 0.532–0.541 m and 1.304–1.306 m. Differences between frames at the same warp were at most about 5 µm in those cases. F0's warp dependence was substantially larger. At 20x compression F4 reached about 11.9 cm, versus 1.16 cm at 1x, so the entire episode is still sensitive to coarse intervals despite the quiet-state improvement.

No run showed kinetic energy above its initial work-adjusted budget. Energy could rise within an encounter after earlier losses or storage, so the CSV includes the largest positive stepwise change as a separate observation. The largest was 348 J in an F0 100 m/s triple that began with 1 MJ of internal kinetic energy. Total and per-craft momentum vectors are included in the raw data. The largest momentum drift outside the explicit speed stress was 9.17 N·s in the 1,000 m/s triple with changed contact stiffness, about 0.009% of a 100 kg striker's incoming momentum scale.

## Local speed range and live neighborhood checks

All 510 matched priority runs and 60 matched live runs had identical measured depth, weld stretch, global momentum, kinetic gain and limiting flags at 2,000 and 4,000 m/s. That equality covers the tested cases in range. The flags combine linear and angular limiting, so a flag alone cannot identify a violation of the linear cap.

The explicit range stress adds +1,500 m/s to the 1,000 m/s three-body encounter. One body enters at 2,500 m/s. At 2,000 m/s it loses approximately 50,000 N·s of system momentum, consistent with clipping a 100 kg body by 500 m/s. F2's peak depth changes from 0.729 m at 4,000 m/s to 0.278 m at 2,000 m/s. The lower depth follows a different, clipped encounter. Compare local part speeds before and during the solve when interpreting the candidate cap.

The 120 live runs build real `PhysicsNeighborhood` craft assemblies and drive `PhysicsNeighborhood::step` for every assisted step. They cover the two triples, long weld, centered hit, thin graze and compression in two starting frames at both caps. The live 100 m/s and 1,000 m/s triples reproduce the standalone F0 and F4 peaks to the displayed precision. The live welded case has 1.070 m penetration and 5.74 m stretch with F0, versus 1.02 cm and 6.17 m with F4 in the boosted frame. The harness checks completed simulation time, finite samples, and the neighborhood's public part-state velocity against the solver body. The cap override and shape observations are test-only. The probe drives the coasting neighborhood entry point with no Universe-managed scheduling, gravity loads or mid-episode rebases.

## Decision

Use the F4 path for further ordinary and rotating-compound tests, and keep a fixed fine-step reference for qualification. The wide warp/phase range still needs a stricter bound on interval regrowth or a verified encounter envelope. Classify high-ratio simultaneous contacts separately. Neither a 1 cm allowance nor the 2,000 m/s cap resolves their worst penetration at practical step counts. Treat allowable weld stretch and joint stability as their own requirements. Localization and even very fine integration leave substantial weld deformation with the tested weld parameters.

## Reproduction

The standalone and live measurements were collected with the CMake test target on Windows using Clang 23.1.1 with the MinGW runtime and pinned Box2D. The live probe uses GNU-style linker wrapping to observe the handles created by the production neighborhood. All 550 existing tests passed. The original indexed-cast differential also passed 22,128 cases. The sustained-contact probe completed 1,784 standalone and 120 live rows, with no nonfinite samples or exhausted step budgets.

```powershell
cmake --preset tests
cmake --build --preset tests --target flop_dynamic_collision_probe
./build/tests/tests/flop_dynamic_collision_probe.exe sustained > build/sustained-contact-standalone.csv
./build/tests/tests/flop_dynamic_collision_probe.exe sustained-live > build/sustained-contact-neighborhood.csv
```

The CSV records interval counts, sample times and local speeds. `world_us` is accumulated solver time, `total_us` is instrumented encounter time, and `cast_us` separately measures scheduling queries for F1–F4. F0 retains the original uninstrumented cast loop inside its total. An absent time is recorded as −1. The deliberate above-cap replay appears under `speed-stress` with its policy and cap variants.
