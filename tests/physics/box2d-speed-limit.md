# Box2D linear speed limit investigation

**Keep the production limit at 400 m/s for now. Use 2,000 m/s as the candidate for a guarded change.** A 100:1 elastic test produced 592.678 m/s without a clamp at the raised caps. The 400 m/s world stripped about 192.64 kg·m/s from the light 1 kg body in the 1x run. The measured elastic speed gives 1.69× headroom at 1,000 m/s and 3.37× at 2,000 m/s. Applying the 2× rule gives 1,185.36 m/s, which rounds up to 2,000 m/s among the tested settings. A constructed rotating case starts at 800 m/s and provides a second sizing check of 1,600 m/s. That case had substantial absolute weld stretch, so the 800 m/s sample establishes velocity range only. The data give no operational reason to choose 4,000 m/s.

An unconditional increase fails the acceptance criteria. A departing authoritative member still silently lost 250 m/s at a 2,000 m/s cap, rotational stress and repeated impacts exposed solver failures independently of the linear cap, and 2,000 m/s permits an 83.3 m integration excursion in one 20x outer interval. Box2D can report speeds above even a finite cap at the end of a solve. Keeping 400 m/s pending a guarded change leaves a demonstrated issue in existing authoritative neighborhoods.

For ordinary contacts, retire the proposed 240–500 m/s blanket crossover. With the current timestep and CCD settings, this sweep found 2 m geometry misses starting at 120 m/s at 1x and 50 m/s at 20x. Thin geometry failed at 30 m/s at 1x and 10 m/s at 20x. Treat 100–120 m/s at 1x and 30–50 m/s at 20x as brackets for the onset of misses in the sampled 2 m scenes. Calibrate ordinary eligibility using relative travel, geometry and outer interval. Approximate-response acceptability and visible penetration require a separate player-facing decision.

## Base, settings and measurement

- Clean `main` was `3aef19869f3dcf10969fea9686c7697b88191168`, with `e02d8cb` in its ancestry. The investigation branch is `box2d-speed-limit` in the attached worktree. Production code, dependency sources and the local transient-encounters proposal were left as found.
- Windows MinGW GCC 16.1.0, CMake/Ninja `RelWithDebInfo`, Box2D 3.2.0 single precision. The cached Box2D archive matched FLOP's pinned SHA-256. Caps were 400, 1,000, 2,000, 4,000 and 1,000,000 m/s. The last value served as a diagnostic. It retained Box2D's angular cap.
- Neighborhoods use zero world gravity, application-supplied differential gravity, sleep off, default CCD on, default non-bullet dynamic bodies, default fast-rotation flag off, and four solver substeps. Production welds use 8 Hz linear, 6 Hz angular, and damping ratios of 1 and 1. Default contact friction was 0.6, restitution zero, and restitution threshold 1 m/s. Collision rows record where the probe varied friction, restitution or CCD.
- Used the production subdivision at 1x, 2x, 5x, 10x and 20x. The respective outer interval counts were 1, 2, 5, 8 and 8, with intervals of 16.667, 16.667, 16.667, 20.833 and 41.667 ms. The 1x Universe trajectory probe used two intervals to exercise late admission and applied loads. The raw Box2D one-frame matrix used one interval at 1x.
- The temporary probes linked the cached pinned library. A small read-only accessor retrieved `b2_isSpeedCapped`, the persistent broadphase pair count and fat shape bounds. Linker wrapping selected the cap at `b2CreateWorld` and captured per-body state and the flag immediately across `b2World_Step` for existing tests and FLOP fixtures. Standalone worlds sampled each body before and after every outer step. Body indices in their CSVs are zero-based creation order. In the two-body cases body 0 is the striker or first member and body 1 is the target or second member.
- The flag survives substep clamping and covers both linear and angular limiting. Counts are flagged body/outer-step occurrences. It does not encode the cause, count individual clamps or preserve exact velocities at the clamp instruction. Box2D also limits velocity immediately inside `b2Body_ApplyLinearImpulse` and `b2Body_ApplyLinearImpulseToCenter`, without setting this flag. For constrained motion, the strongest velocity proxy here is the before/after maximum and an otherwise identical high-cap replay. Free translation and the seeded impacts permit momentum-loss estimates by comparison with analytic motion or the unclipped replay. Neither outer snapshots nor the replay certify the maximum velocity reached inside a solve.
- Used the existing 1 mm, 0.01 m/s and 0.001 rad rails thresholds as provisional pose, velocity and orientation screens. For conservation screening, used a provisional 1% of initial momentum scale, angular momentum scale and initial internal kinetic energy where those denominators are meaningful. Reported absolute changes for near-zero baselines. Absolute weld stretch and settling have no owner-approved gameplay threshold. The probe flags a residual stretch above 1 mm and records the last sample exceeding it. A last sample at 0.5 seconds means the fixture was still outside that bound when it ended.

Row-level CSV measurements accompany this report in the archived `box2d-speed-limit/box2d-speed-limit-results.zip`. The archive contains measurements and a field guide. The probe source and wrappers are included alongside the report. Reproduction builds the executables locally.

## 1. Existing tests and ordinary flight

All 550 test cases passed at all five settings. Fifty cases produced solver state samples. The complete sampled traces matched byte for byte at every cap, with **0 m, 0 m/s, 0 rad and 0 rad/s** maximum divergence. The case “A drifting physics shadow is reseeded from the authoritative rails state” flagged two body/steps at every setting. It deliberately seeds a fast spinner at zero linear speed, so those flags came from the angular limit. No other existing test flagged. The bundled headless burn, steer and coast benchmark also produced the same 1,254,400-byte state trace at every setting, covering fixed and scaled outer steps and both weld profiles. This comparison excludes wall-clock columns.

## 2, 4, 9 and 12. Committed motion and lifecycle

The collision-free matrix used 300, 399, 401, 550, 850, 1,000, 2,000 and 4,000 m/s relative motion, either craft's anchor frame and a midpoint frame. The raw Box2D sweep compared analytic translation. The Universe sweep compared public committed states with the same initial states propagated analytically in the root frame. It included manually authoritative members, late admission, departing impulse and force cases, shadows, quiet automatic admission and release, controlled shadows, and a flyby. It did not implement a new frame selector.

| Cap, m/s | Manual Universe runs outside 0.01 m/s, out of 120 | Max position error within nominal velocity range, mm | Max velocity error within nominal velocity range, m/s |
|---:|---:|---:|---:|
| 400 | 80 | 0.0622 | 0.000268 |
| 1,000 | 25 | 0.0972 | 0.000399 |
| 2,000 | 10 | 0.0972 | 0.000581 |
| 4,000 | 0 | 0.1354 | 0.000726 |
| 1,000,000 | 0 | 0.1354 | 0.000726 |

- At 400 m/s, the 550 m/s pair lost 150 m/s in either anchor choice. The midpoint fit at ±275 m/s and the residual velocity error stayed below 0.000268 m/s. At 850 m/s the midpoint itself lost 25 m/s per member. A 20x frame at 550 m/s increased the clipped anchor-frame position error to 50 m from 5 m after the two 1x intervals. The cap's velocity effect was the same. For the 10 kg member, 150 m/s is 1,500 kg·m/s of artificial momentum change.
- At 2,000 m/s, a manually authoritative member admitted at 2,000 m/s and then given another 250 m/s lost the full increment, about 2,500 kg·m/s at 10 kg. At 20x position divergence reached 72.9 m. The impulse case reported zero solve flags because the impulse API had already capped it before the solve. Applying a one-tick part force instead also lost the increment and flagged the solve. The 4,000 m/s replay preserved the increment to about 0.0004 m/s. This is a representability stress case, excluded from sizing normal collision or rotation headroom.
- The common-drift probe added 150 m/s to both members with the second already moving at 300 m/s. At the 400 m/s cap the second lost 50 m/s before the anchor's 150 m/s velocity rebase. Delaying the rebase preserved the same loss. The 100 m and 10 m/s production thresholds apply to anchor drift after solve. They cannot prevent clipping in that solve or constrain where a fast non-anchor is located. At 2,000 m/s the largest position residual in the 100 m through 16 km Universe runs was 1.418 mm. Velocity error was at most 0.000054 m/s with normal recentering and 0.000075 m/s with delayed recentering.
- In the isolated 10-part weld sweep at 20x with 1,000 m/s boost, 50 m radius and 50 m/s tip motion, delayed positional shifting increased maximum COM-relative pose error from 0.075 mm at 100 m to 2.375 mm at 16 km. A diagnostic position-only 100 m shift yielded 0.074 and 0.664 mm respectively, with four shifts over 0.5 seconds starting at 16 km and less than 0.001 mm of arithmetic jump per shift. This shift test used Box2D transforms. The Universe probe tested actual recentering. No standalone cost attributable solely to recentering was measured.
- Quiet shadows retained their analytic committed state even in runs above the limit. Each cap admitted and released the uncontrolled departing fixtures in all 20 sampled cases. The controlled and flyby fixtures each retained both session handles and craft identity in all 20 cases. They exercised independent and joined residency over time while keeping the craft on authoritative rails. Existing slow suites covered bridge merge, split, invalid-assembly rollback, release/re-entry, cross-primary handoff and incomplete/blocked advancement with identical traces. Fast live cross-world merge, rotating merge/split, high-speed rollback, post-impact regrouping and cross-world contact response remain unvalidated. The force probe used an existing part-load path. It did not establish that an installed engine can generate those loads.

## 3 and 11. Boost, force precision and angular interaction

Chained welded boxes used 2, 10, 50 and 100 parts at 10, 50, 100 and 250 m radius. Requested tip speeds were 10, 50, 150, 400 and 500 m/s. Common boosts were 0, 300, 400, 1,000, 2,000 and 4,000 m/s. Each comparison used its own zero-boost trajectory at the same outer interval and sampled maximum COM-relative pose and orientation divergence over 0.5 seconds.

| Common boost test | Max relative pose error | Max COM speed error | Max orientation error |
|---|---:|---:|---:|
| 2,000 m/s, 4,000 m/s cap, 1x, 17 unflagged cases | 0.429 mm | 0.000610 m/s | 0.000113 rad |
| 2,000 m/s, 4,000 m/s cap, 20x, 15 unflagged cases | 0.549 mm | 0.0000984 m/s | 0.000112 rad |
| 2,000 m/s, 2,000 m/s cap, 1x, 20 flagged cases | 180.89 m | 250 m/s | 1.723 rad |
| 2,000 m/s, 2,000 m/s cap, 20x, 20 flagged cases | 491.20 m | 429.17 m/s | 3.100 rad |

A 2,000 m/s common boost passes the float screen for the unflagged fixtures with sufficient velocity range. Setting the cap itself to 2,000 m/s leaves no rotation margin at that COM velocity. In the unflagged 2,000 m/s boost rows, maximum internal energy difference from zero boost was 0.368 J at 1x and 0.280 J at 20x. Maximum angular momentum difference was 1.210 and 0.324 kg·m²/s respectively. These are boost-induced differences. Absolute weld stability is addressed below.

At 2,000 m/s the measured spacing was 0.0001220703 m/s. At 1x the requested accelerations of 0.001, 0.01, 0.03, 0.1 and 1 m/s² gave velocity increments of 0, 0, 0.0004883, 0.0014648 and 0.0166016 m/s, against ideal increments of 0.0000167, 0.0001667, 0.0005000, 0.0016667 and 0.0166667. Thus the first two nudges vanished even with a cap above the boost. CSV rows cover the same forces at 400, 1,000 and 4,000 m/s at all warp intervals. Small weld corrections are represented by the boost comparisons. There is no standalone sub-ULP contact correction test.

With the production flag off, the angular limiter uses π/4 divided by the **outer** interval, about 47.12 rad/s at 1x and 18.85 rad/s at 20x. A 500 m/s tip requires 50 rad/s at 10 m radius, 5 rad/s at 100 m and 2 rad/s at 250 m. The 10 m case can be angular-limited at both warps. Larger assemblies can reach the linear limit at moderate angular speed. Even the diagnostic high-cap two-part, 10 m fixture at 20x developed large angular and linear excursions. That behavior prevents using its sampled speeds as legitimate headroom demand.

## 5 and 7. Velocity excursions and absolute weld stability

The seeded contacts began with 0.1 mm overlap to isolate solver response from contact discovery. The 300 m/s elastic sweep varied mass ratio 1:1, 10:1 and 100:1 and restitution 0, 0.25, 0.5 and 1. The oblique case had a 350 m/s relative normal approach and a 350 m/s tangential component already carried by the light body. It used zero restitution and friction.

| 1x fixture | Cap, m/s | Light-body final speed, m/s | Observed outer-boundary peak, m/s | Flagged body/steps | Total x momentum change, kg·m/s | Energy change, J |
|---|---:|---:|---:|---:|---:|---:|
| Elastic 100:1 | 400 | 400.000 | 592.636 | 1 | −192.642 | −96,036 |
| Elastic 100:1 | 1,000 or higher | 592.636 | 592.636 | 0 | −0.0064 | −427 |
| Oblique 100:1 | 400 | 400.000 | 407.357 | 2 | −159.626 | −153,960 |
| Oblique 100:1 | 1,000 or higher | 493.638 | 493.638 | 0 | −0.0010 | −60,642 |

The ideal elastic light-body result is 594.059 m/s. The 20x result was 592.678 m/s with 0.105 m sampled penetration, versus 0.080 m at 1x. The elevated final speed seen at the 400 m/s cap before the next step clipped it demonstrates why a single final-speed check is ambiguous. The oblique baseline's replay differences were approximately 159.6 kg·m/s in x and 135.1 kg·m/s in y. This is an estimate of accumulated clamp effects and subsequent solver differences. There were no meaningful passive energy gains in the simple two-body sweep.

- A 100-part, 250 m chain with 300 m/s COM drift and ±500 m/s initial tip velocities recorded 800 m/s at entry and 799.997 m/s at the first measured peak. It had zero cap flags at 1,000 and 2,000 m/s at 1x and 20x, yet reached 2.10–2.13 m weld stretch, 3.04–3.06 kN weld force and remained outside the 1 mm settling bounds at 0.5 seconds. The 100 m chain in the same scenario reached more than 6.85 m stretch. Large boost-relative accuracy can coexist with poor absolute rigidity.
- A distributed +200 m/s translation and ±150 m/s rigid increment conserved linear momentum to within 0.00050 kg·m/s in the 2,000 m/s matrix and reached 350 m/s at entry. The fastest small-extent case still flagged angular limiting at 20x. Worst stretch was 10.18 m. The single appendage impact reached 8.10 m and 4.70 kN, and nine of 20 rows flagged at 2,000 m/s with sampled speeds at or below 300 m/s. Those flags are consistent with angular limiting, though the combined flag does not prove the cause within a substep.
- The 800 m/s one-part impulse and the aggregate impulse localized on one part exposed severe instability. Across the 20 localized 800 m/s rows at 2,000 m/s there were flags in every run, post-solve speed reached 2,168 m/s, stretch reached 233 m, and peak energy gain reached 4.51 MJ. A pair of seeded impacts on opposite appendages reached 1,362 m/s and 1.73 MJ peak energy gain. The latter was an adversarial passive load case. Neither is evidence of normal motion requiring a cap above 2,000 m/s. Impulses, repeated contact and zero-boost rotation require stability limits independent of the cap. Sustained compression was represented only by initial overlap/settling. Long compressed structures and authored craft with asymmetric internal mass were outside the measured matrix.

## 6. Ordinary contact envelope

Swept 10, 30, 50, 100, 120, 180, 240, 300, 400, 500, 600 and 800 m/s. Used dynamic boxes with head-on, grazing, off-center edge/face, angled corner/face, 0.15 m thin and separated near-miss fixtures. Tested two start phases, five warp intervals, common boosts of zero and 400 m/s, and a 4,000 m/s cap. The oracle was a translational shape cast at fixed attitude. A response was observable if target speed changed by over 0.01 m/s or target spin by over 0.001 rad/s. The recorded response time is the beginning of the first outer interval containing measurable motion change. Penetration and normal impulse are sampled manifold data and can miss transient contact. A 32× finer Box2D replay is an additional response comparison. It shares engine behavior and is not an analytic impulse oracle for grazing, friction or spin.

| Geometry | First missed speed at 1x, m/s | First missed speed at 20x, m/s | Missed at 1x / 20x, out of 24 hits per warp |
|---|---:|---:|---:|
| Head-on | 180 | 100 | 9 / 14 |
| Grazing | 180 | 100 | 12 / 18 |
| Edge/face | 120 | 50 | 12 / 17 |
| Corner/face | 180 | 100 | 9 / 15 |
| Thin | 30 | 10 | 21 / 23 |

At zero boost, 63 of 120 expected hits missed at 1x and 87 at 20x, with no response in the 24 deliberate near misses per warp. Turning CCD off gave the same aggregate counts. In the pinned solver, ordinary non-bullet CCD casts against static shapes. Both FLOP part bodies here are dynamic. Sampled penetration reached 2 m. Some grazing responses were first visible 47 ms from the cast time at 1x and 92 ms at 20x. The fine replay still missed 4 and 11 of 120 respectively. The seeded unequal-mass, rotating and welded stress tests provide additional response evidence. The geometric sweep did not cross all those variables or use a rotational oracle. These data support a geometry- and interval-dependent handoff investigation, with no validated lower bound for thin high-warp cases.

## 8. Containment

The invalid-speed fixture started bodies at 100,000 m/s. The large teleport moved the last part of a chain by 5 km after weld creation. Also exercised severe overlap, welds created with wrong rest anchors, a 100:1 mass imbalance with bad anchors, extreme concentrated impulse and repeated steps at every warp. No instrumented sample was nonfinite. Several fixtures remained unrecovered after 0.5 seconds.

| Cap, m/s | Free travel per 1x outer step / substep, m | Free travel per 20x outer step / substep, m | Max teleport-case outer travel, m |
|---:|---:|---:|---:|
| 400 | 6.67 / 1.67 | 16.67 / 4.17 | 16.67 |
| 1,000 | 16.67 / 4.17 | 41.67 / 10.42 | 41.66 |
| 2,000 | 33.33 / 8.33 | 83.33 / 20.83 | 83.33 |
| 4,000 | 66.67 / 16.67 | 166.67 / 41.67 | 166.67 |
| 1,000,000 diagnostic | 1,666.67 / 416.67 | 4,166.67 / 1,041.67 | 36,068 |

Outer travel is measured. Substep distances are inferred for the unconstrained uniform-velocity fixture from four equal integration substeps. A connected body's internal path and unobserved speed peaks were not directly sampled. At 2,000 m/s the 100-part invalid-velocity case traveled about 1 km over 0.5 seconds. The teleport case recorded post-solve speeds as high as 22,095 m/s, max 4,966 m weld error and roughly 948 MJ peak injected energy. A finite cap limits integration travel while a corrupt state can still leave the solve with excessive velocity and energy. The 83.33 m one-step excursion is close to the 100 m anchor recenter threshold. Approval of a neighborhood displacement budget remains a policy decision.

## 10. Broadphase and timing

Timed Box2D stepping without sampling overhead on 16, 64, 128 and 256 bodies. Swept sparse worlds with one fast body, several departing rows, alternating fast dense rows and a rotating 256-part chain. Measured 96 outer steps per cell after discarding two fixture recreations. Peak pair counts are persistent shape-pair/contact records. They are a proxy for occupancy and do not include rejected candidate tests. The byte metric is Box2D's reported counter and is not process memory. Timing is local Windows wall clock and noisy.

| 256-part 20x fixture | Mean / p95 at 400 m/s, µs | Mean / p95 at 2,000 m/s, µs | Peak pairs at 400 / 2,000 | Max fat AABB at 400 / 2,000, m diagonal |
|---|---:|---:|---:|---:|
| Lone fast body | 28 / 38 | 46 / 99 | 6 / 0 | 3.61 / 3.03 |
| Departing rows | 35 / 50 | 53 / 99 | 16 / 0 | 3.13 / 3.03 |
| Dense | 96 / 325 | 124 / 467 | 930 / 930 | 2.97 / 2.97 |
| Rotating | 209 / 365 | 306 / 489 | 0 / 0 | 3.04 / 4.05 |

In the dense 20x case the reported byte counter was 640,280 at 400 m/s and 638,544 at 2,000 m/s. Across the cases there was no monotonic pair or allocation explosion as cap increased. The timing sample shows differences and does not establish a bound on overhead. The existing uneven 64-craft fixture measured total Universe tick cost for 64 independent controlled worlds. At 20x the five mean results ranged from 23.6 to 32.7 ms, with 26.0 ms at 400 and 27.5 ms at 2,000 m/s. Corresponding p95 values were 42.5 and 57.0 ms. This fixture measures unrelated forecast and regrouping work along with the solver and cannot attribute that timing difference to the linear limit.

## Smallest follow-up if approved

Establish a named **neighborhood solver** speed setting with a default of 400 m/s and a regression reproducing the 550 m/s anchor/midpoint discrepancy. Add a separate regression for the 2,000 to 2,250 m/s departing case so the candidate cannot appear to solve range checks. Before raising the production value, cover part-center linear velocities and individual angular speeds at admission, promotion from rails or shadow, resume, merge, split, rebase and every loaded advance. Include angular motion at each part, existing internal velocity, predicted force and impulse increments, and reserve based on measured solver excursions. Check impulse results before calling the Box2D API, since the solve flag cannot diagnose immediate API clamping. Validate solver position magnitude and displacement separately. Any staged or completed solve that exceeds the supported bounds needs a diagnostic and a path that preserves the last valid committed inertial state. A reliable public or narrow diagnostic for both solve clamp types is still needed for that commit. This investigation's private accessor is measurement equipment.

The candidate cap belongs in the named settings only after those regressions and an owner decision on the disposition of unsupported states. Keep the collision eligibility threshold independent. The current measurements do not settle acceptable visible penetration or bounded resistance, and no experimental response was added.

## Verification

The standard test gate built and passed 550/550. The instrumented copies passed 2,750/2,750 cap/test combinations. The `windows-debug` preset built the game with the same MinGW runtime and pinned dependencies. Both builds ran with `the MinGW UCRT64 bin directory` on PATH so the compiler could load its runtime DLLs. The archive retains the probe sources and reproduction wiring.
