# Physics warp benchmark

Build an optimized headless executable and run the bundled scenario from the repository root.

```powershell
cmake --preset tests
cmake --build --preset tests --target flop_physics_benchmark
.\build\tests\tests\flop_physics_benchmark.exe
```

Pass a YAML file as the only argument to customize the run. Omitted keys use the defaults shown below. The default asset root is the frozen flight-v1 catalog used by `tests/fixtures/warp-v1.yaml`. Set `assets` to use a different asset catalog. Relative roots resolve from the scenario file. The save address uses the normal `assets/` prefix, and `craft_index` selects a craft in save order starting at zero.

```yaml
save: assets/saves/orbital_test.yaml
craft_index: 0
thrust_scale: 1
burn_sec: 4
pulse_sec: 0.4
coast_sec: 4
substeps: 4
tick_hz: 60
warps: [1, 2, 5, 10, 20, 50, 100]
welds:
  baseline: [5, 4, 0.6, 0.6]
  stiffer: [8, 6, 1, 1]
```

The game's local physics preview uses the stiffer profile. The four values of a weld profile are linear frequency in hertz, angular frequency in hertz, linear damping ratio, and angular damping ratio. Thrust scaling applies to every engine on the selected craft and changes its fuel draw through the usual engine model. Fuel loads and the initial orbit come from the save. Set `initial_angular_momentum_kg_m2_per_s: 0` to start without spin, and `pulse_sec: 0` to skip the steering pulse.

By default the benchmark uses the colliders in the part definitions. To override them for a scenario, supply one or more convex polygons per installed part type. Vertices are `[x, y]` in metres relative to the authored part origin. For example, a rectangular tank entry looks like this.

```yaml
colliders:
  TestingTank:
    - [[-1, -1], [1, -1], [1, 1], [-1, 1]]
```

When a collider map is supplied, include every part type in the selected craft. The bundled craft can use the preview's colliders by omitting the map.

Each run starts fresh and applies full throttle, a steering pulse with throttle closed, then coast. Both strategies reproduce those phase boundaries in simulation time. `fixed` repeats 1/60-second universe ticks within each simulated app frame. Set `tick_hz: 50` to compare against the previous 20 ms cadence. `scaled` uses one longer universe tick per frame, with the same number of Box2D substeps per tick. The benchmark measures simulation work inside `Universe::tick`. It excludes scene loading, measurement, rendering, and particles.

To compare bounded larger steps at the same warp, set `scaled_min_tick_hz: 30` for steps up to 33.3 ms, or `scaled_min_tick_hz: 15` for steps up to 66.7 ms. The benchmark divides each nominal frame evenly, so the reported step can be a little shorter. Fixed runs use the base rate for every comparison.

Set `auto_steer_deg` to a heading offset from the starting attitude. This uses the in-game command controller throughout the burn and coast, including when the offset is zero. The steering phase remains a timed coast in this mode. The heading columns report the error at engine cutoff and the end of the run.

CSV goes to stdout and includes the base tick rate and the measured configuration's outer step size. The 95th-percentile frame cost groups the ticks needed to advance one nominal app frame at the requested warp. Weld peaks are sampled at each universe tick, so a coarse tick can miss a transient peak. Settling time runs from the end of the steering pulse to the first sample after which every weld stays within 1 mm and 0.001 rad. A blank value means the craft was still outside those bounds at the end. The spin column reports the craft heading rate at steering cutoff. Final orbital COM velocity error is measured against a fixed 1× run for the same scenario and weld profile.


## Orbital neighborhood costs

Build the excluded benchmark with `cmake --build --preset tests --target flop_physics_benchmark`.
Run `build/tests/tests/flop_physics_benchmark.exe` with one of these options.

- `--idle-neighborhoods` measures 0, 1, 2, 4, 8 and 16 independent controlled craft at 1x and 20x. The zero-craft case measures fixed Universe step overhead.
- `--distributed-neighborhoods` measures 64 controlled craft at both rates. The frozen orbital fixture has 23 craft at Hamswell, 17 at Mozza, 16 at Yerf, four at Discus, three at Cratos and one at Yerb. Radius and orbital phase vary with index.
- `--distributed-rails` runs the same 64 craft at both rates without opening control sessions and checks that there are zero solver worlds.
- `--world-lifecycle` measures create/destroy pairs for a raw Box2D world, a neighborhood with no craft, and a craft assembly in an existing neighborhood.

The timing output is CSV in wall-clock microseconds. Step modes discard 40 warm-up steps,
report mean and p95, and verify both craft and solver counts. The lifecycle fixture runs 4,000
pairs per operation. To estimate break-even idle time, add neighborhood and assembly lifecycle
means, divide by the difference between the one-craft and zero-craft step means, and multiply
by 1/60 second of real time or warp/60 second of simulation time.

## Tidal acceleration and adaptive compound physics

This branch archives a completed experiment and is not intended for merging into main.
Its exact base commit is `3aef19869f3dcf10969fea9686c7697b88191168`.

The benchmark tests slow tidal convergence, post-impact separation, sustained compression,
reversal-induced release, rotational secondary contact, and contact-chain stability. It also
measures the cost of keeping a compound world resident during analytic free flight.

Recorded CSVs are in [tidal-results](tidal-results). The four files hold the full fixed and
alternating matrix, double-position refinement checks, warm-start transition checks, and
isolated timing trials. Scenario and collider definitions are embedded in
[tidal_benchmark.cpp](tidal_benchmark.cpp). The game build uses Box2D 3.2.0 with
BOX2D_DOUBLE_PRECISION disabled. The supplemental build enables double world positions,
with single-precision velocities and rotations in both builds.

```powershell
cmake -S . -B build/tidal -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build/tidal --target flop_tidal_benchmark
./build/tidal/tests/flop_tidal_benchmark.exe > tidal.csv
./build/tidal/tests/flop_tidal_benchmark.exe --timing > tidal-timing.csv
./build/tidal/tests/flop_tidal_benchmark.exe --transition-check > tidal-transitions.csv
```

Each craft is one dynamic body with two polygon fixtures and fixed mass properties. The world
has no uniform gravity, friction, restitution or sleep. Equal and opposite COM forces apply the
differential acceleration in a local inertial-axis frame. The reversal uses the projection of
Hamswell's circular-orbit tidal tensor at a radius of 3,200 km, with initial tangential alignment
and fixed 2 m spacing in the force calculation. The fixture applies the exact interval-average
normal acceleration. The other tidal fixtures use constant forces. B5 starts with an opening
contact on the left protrusion while rotation closes clearance to a second protrusion.

| Case | Initial condition | Span |
| --- | --- | ---: |
| B1 | 100 mm gap, zero relative speed, −10⁻⁶ m/s² | 900 s |
| B2 | 0.5 mm gap, opening at 0.2 mm/s, +10⁻⁶ m/s² | 900 s |
| B3 | Touching, −10⁻⁵ m/s² | 900 s |
| B4 | Touching, normal tidal acceleration reverses at 375.1495 s | 1,200 s |
| B5 | Coincident COMs, 0.04 rad/s rotor, initially clear second protrusion | 300 s |
| B6 | Three touching craft, −10⁻⁵ m/s² per link | 900 s |

B1 also covers −10⁻⁷ m/s² and a −10⁻² m/s² stress load. B3 also covers −10⁻⁷ and −10⁻⁴ m/s².
The four-substep sweep covers all nine requested intervals. Selected intervals also use one,
16 and 64 substeps. Alternating runs repeat one second at 1/60 s followed by one long outer
step. The transition check repeats selected cases with warm starting disabled on the first step
after each switch. The analytic B2 run advances and synchronizes the retained world every 300 s.
The analytic B1 runs synchronize once at 40 mm clearance and then step the same world at 0.5 s.

The exact B1 event is the ballistic zero-gap time. The exact B5 event comes from bisecting the
polygon separating-axis gap under free rotation. B4's exact event column is the force zero,
while its release column requires no reported impulse and a sampled gap above 0.1 mm. The
Box2D reference is 1/480 s with four substeps, checked by halving the interval to 1/960 s.
The single-precision reference can drift in slow free flight. The analytic expectations and
a separate large-world Box2D build with double-precision positions provide additional checks.
For the supplemental check, use a MinGW-compatible toolchain shell. Reuse the pinned
Box2D source downloaded by the main build.

```powershell
$box2d = 'build/tidal/_deps/box2d-src'
cmake -S $box2d -B build/tidal-double -G Ninja -DCMAKE_BUILD_TYPE=Release -DBOX2D_DOUBLE_PRECISION=ON -DBOX2D_SAMPLES=OFF -DBOX2D_UNIT_TESTS=OFF -DBOX2D_BENCHMARKS=OFF
cmake --build build/tidal-double --target box2d
c++ -std=c++20 -O3 -DNDEBUG -DBOX2D_DOUBLE_PRECISION "-I$box2d/include" tests/physics/tidal_benchmark.cpp build/tidal-double/src/libbox2d.a -o build/tidal-double/tidal-reference.exe
./build/tidal-double/tidal-reference.exe --references > tidal-double-reference.csv
```

Geometry and contact impulses are measured after each outer step. The CSV reports the first
interpolated zero-gap crossing and the first step endpoint with a positive normal impulse.
Speculative response can precede geometric touch, and an outer-step sample can miss an entire
crossing or peak. The B5 event-shape column selects the second protrusion. Loaded fractions
are interval-weighted observations. Mechanical energy includes the constant-force potential
where applicable. Peak kinetic energy and peak mechanical energy gain are sampled separately.
End-state error columns compare with the same build's 1/480 s run.

The timing mode measures force submission plus stepping, or analytic propagation plus body
synchronization. It excludes world construction, diagnostics, trajectory forecasting, orbit
publication and rendering. Timing trials advance 300 simulated seconds each. The warp
estimate uses an 8 ms physics budget at 60 frames/s and applies to one benchmark world.

### Results (2026-12-16)

Four substeps, fixed outer intervals, Box2D 3.2.0 in an optimized Windows build.

| Outer interval | B1 first impulse (s) | B2 max gap error (mm) | B3 max penetration (mm) | B4 release (s) | B5 second contact impulse (s) | B6 max penetration (mm) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1/60 s | 447.35 | 0.837 | 0.00012 | 405.97 | 4.20 | 0.00012 |
| 1/30 s | 447.27 | 0.351 | 0.00012 | 405.17 | 4.20 | 0.00024 |
| 0.1 s | 447.20 | 0.186 | 0.00012 | 404.20 | 4.20 | 0.00024 |
| 0.5 s | 447.50 | 0.027 | 0.00012 | 404.00 | 4.50 | 0.00036 |
| 1 s | 447.00 | 0.114 | 0.00072 | 404.00 | 5.00 | 0.00155 |
| 5 s | 450.00 | 0.565 | 0.020 | 405.00 | 10.00 | 0.041 |
| 10 s | 450.00 | 1.125 | 0.081 | 410.00 | 30.00 | 0.162 |
| 60 s | 480.00 | 6.750 | 2.687 | 420.00 | 120.00 | 5.391 |
| 300 s | 900.00 | 33.750 | 25.976 | 600.00 | — | 57.922 |

- **B1 — convergence and precision.** The zero-gap prediction was 447.214 s. The single-precision
  1/480 s and 1/960 s references reported first impulse at 446.406 s and 446.210 s. At
  −10⁻⁷ m/s² the prediction was 1,414.214 s and those references reported 1,450.335 s and
  1,534.615 s. The 0.5 s runs reported 447.50 s and 1,414.50 s. Analytic approach followed
  by 0.5 s solving reported 447.410 s and 1,414.445 s, using 1,109 and 1,411 updates
  instead of 1,800 and 3,600. At the −10⁻² m/s² stress load, both 60 s and 300 s missed
  the impulse entirely.
- **B2 — separated motion.** No solver impulse or overlap was observed at any interval.
  At 300 s the final relative speed was within 0.00013 µm/s of the analytic trajectory,
  while the gap was 33.75 mm too large from the position integration. The analytic
  synchronization had under 0.1 µm of sampled gap error. Over-refining to 1/960 s
  increased gap error to 25.0 mm and relative speed error to 63.3 µm/s. Double-position
  Box2D produced the same speed error and reduced gap error to 18.7 mm. The benchmark
  supplies differential force directly, so this identifies a solver integration precision
  limit even with an accurate differential force input.
- **B3/B6 — loaded motion.** Fixed 5 s and 10 s held every link with submillimetre
  overlap throughout the sampled run. At 60 s and 300 s the final penetration was close
  to the peak, consistent with persistent compression error. At 60 s, B3's peak
  penetration ranged from 0.027 mm at −10⁻⁷ m/s² to 26.87 mm at −10⁻⁴ m/s².
  At 300 s, raising substeps from four to 64 reduced B3/B6 peaks from 26.0/57.9 mm to
  0.285/0.571 mm. Box2D caps contact frequency at 0.125 divided by substep duration,
  so increasing the configured hertz alone cannot remove the long-step cap.
- **B4 — release.** Rigid unilateral contact gives a last support time of 375.150 s
  and 0.1 mm clearance at 403.926 s. Both fine single-precision solves last reported
  support at 375.150 s, then reached 0.1 mm at 442.981 s and 469.979 s. The two
  double-position references reached it at 403.935 s and 403.934 s. Fixed 0.5 s
  reported 404.00 s. The 300 s run eventually released at 600 s and 64 substeps
  left that time unchanged. The outer interval controls when the applied force and
  contact observations can reflect the reversal.
- **B5 — rotational contact.** Free rotation predicts geometric contact at 4.155 s.
  Both fine solver runs report the second impulse at 4.196 s. At 0.1 s outer steps
  (0.004 rad or 0.23° of free rotation per step), the impulse arrived at 4.20 s and
  peak penetration was 2.00 mm versus 1.46 mm in the refined run. At 0.5 s
  (0.020 rad or 1.15°), it arrived at 4.50 s with 2.96 mm of penetration. At 3 s it
  arrived at 9 s with 63 mm of penetration. At 300 s an overlap was sampled without
  an impulse, and increasing substeps to 64 did not recover it. Box2D's angular speed
  clamp also applies above roughly 19.6 s for this initial spin.
- **Timestep changes.** Alternating between 1/60 s and 0.5 s held both B6 links with
  under 1 µm of penetration. Alternating with 5 s lost one or both links in roughly
  15% of interval-weighted samples and added 0.34 µJ of peak mechanical energy.
  Alternating with 60 s or 300 s added 0.615 J or 5.93 J respectively, and left
  0.299 J or 4.57 J of kinetic energy at the end. Fixed steps at those same
  long intervals had no positive sampled mechanical energy drift. Disabling
  warm starting for each transition left the instability in place.

On the i5-13420H test host, B2's 300 s retained-world analytic update averaged
0.41 µs versus 5.26 µs for one 300 s solver step. Steady B3 and B6 contact
averaged 2.87 and 5.42 µs per 0.5 s update, respectively. At 8 ms per frame and
60 frames/s, those means imply solver-only warp ceilings of about 84,000×
and 44,000× for one world. With 1/60 s outer steps the same calculation gives
about 2,770× and 2,000×.

Use analytic free flight in the retained world when clearance is certified through the
advance, and bracket the earliest plausible convergence, rotation or release before stepping
across an event. Use 0.5 s as an initial four-substep bound for the tested loaded transitions
and shorten near angular contact. The 0.1 s rotational result is specific to this geometry
and spin. Up to 5 s is a candidate for steady weak compression with a fixed interval.
Re-evaluate with inclined and sliding contacts, authored craft geometry, and the actual
orbital prediction and publication costs before setting a game-wide warp ceiling.
