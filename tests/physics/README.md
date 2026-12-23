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

The timing output is CSV in microseconds of real time. Step modes discard 40 warm-up steps,
report mean and p95, and verify both craft and solver counts. Controlled step modes hold
solver residency through the timed interval. The lifecycle fixture runs 4,000
pairs per operation. To estimate break-even idle time, add neighborhood and assembly lifecycle
means, divide by the difference between the one-craft and zero-craft step means, and multiply
by 1/60 second of real time or warp/60 second of simulation time.

## Controlled residency and wake

Run these retained modes of `flop_physics_benchmark`. Fixtures are frozen in-memory
scenes, not game saves. Times are microseconds of real time; mean and p95 describe
samples, not confidence intervals. These are Windows measurements on one machine;
timing varied substantially between runs, especially in the tail.

`--controlled-residency` uses 1 or 16 controlled three-part welded stacks, no passive
craft, in separate Hamswell neighborhoods. After 40 warm-up steps, the warm arm holds
solver residency and the cold arm releases quiet shadows at committed UT to isolate
quiet-step cost. Both arms retain control sessions and craft-level work, verify residency
and time 600 quiet steps.

| Craft | Warp | Warm mean / p95 (us) | Cold mean / p95 (us) |
| --- | --- | --- | --- |
| 1 | 1x | 77.67 / 203.0 | 56.74 / 94.6 |
| 1 | 20x | 424.74 / 738.9 | 269.85 / 534.9 |
| 16 | 1x | 1456.56 / 2356.1 | 873.67 / 1615.7 |
| 16 | 20x | 7625.75 / 10783.2 | 4988.83 / 7521.0 |

These are gross quiet-step savings, not net release-and-wake savings. The fixture has
independent neighborhoods; the separately timed arms and noise limit precision.

`--controlled-wake-step` compares a resident steering step with the first advancing
step after release. Each of 160 samples constructs a fresh controlled pod or welded
stack in one Hamswell neighborhood. Setup is excluded; release is timed separately,
including the guard and dormant bookkeeping. Both arms receive identical steering.

| Parts | Warp | Warm step mean / p95 (us) | Cold step mean / p95 (us) | Release mean / p95 (us) |
| --- | --- | --- | --- | --- |
| 1 | 1x | 37.21 / 52.3 | 58.42 / 105.3 | 9.64 / 15.9 |
| 1 | 20x | 206.83 / 309.6 | 235.46 / 495.4 | 13.76 / 29.0 |
| 3 | 1x | 93.00 / 195.7 | 118.42 / 174.4 | 18.45 / 35.0 |
| 3 | 20x | 429.62 / 849.2 | 522.12 / 1003.2 | 24.45 / 49.3 |

For the three-part singleton, combining these independent runs gives a rough mean
break-even `(release + cold wake step - warm wake step) / quiet saving` of 2.1 quiet
steps at 1x and 0.76 at 20x: about 35 ms and 13 ms real time at 60 steps/s, or 35 ms
and 0.25 s of simulation time. The negative 1x p95 wake-step difference shows why
subtracting tail percentiles is not meaningful. These unpaired estimates exclude
contact reconstruction and cannot identify a reliable grace interval for input gaps.

The historical 4.18 ms at 1x and 1.09 ms at 20x used one controlled craft minus zero
craft as the saving, also subtracting craft-level work retained by a cold controlled
session and tending to overstate solver-only savings. The historical 15.6 microsecond
recreation omitted loss of warm contact state. The new illustrative real-time
break-even is longer on this run, but different workloads, wake accounting, hardware
and measurement noise preclude a direct numerical comparison.

`--reconstruction-by-parts` times 4,000 assembly add/remove pairs and neighborhood
plus assembly create/destroy pairs. One part gave means/p95 of 3.37/7.5 and
49.78/151.1 us; three parts gave 7.03/11.2 and 32.25/69.6 us, respectively. These
include teardown, omit control-session and Universe wake work, and omit warm contact
state. The reversal in total means shows this run cannot reliably distinguish world
creation cost by part count.

`--wake-divergence` compares one controlled three-part stack with resident flight at
1x for 120 steps (2 s) after a steering pulse. Maximum position, velocity, heading and
spin differences were 3.63e-7 m, 1.79e-7 m/s, 2.44e-6 rad and 2.53e-6 rad/s. The
fixture tolerances are 0.001 m, 0.001 m/s, 0.001 rad and 0.001 rad/s. Neither craft
had external contact and there were no contact-state mismatches.

`--repeated-wake` alternates steering over 20 release/wake cycles separated by 60 quiet
1x steps, using one controlled pod and no passive craft. Mean warm wake, cold wake and
release times were 55.21, 224.55 and 95.10 us. Maximum position, velocity, heading and
spin differences were 2.83e-9 m, 3.86e-12 m/s, 8.95e-4 rad and 0 rad/s; the same
0.001-unit tolerances apply. This small sample and variation from the fresh-fixture run
make these timing means unsuitable for break-even estimation.

`--detailed-contact-rebuild` is an isolated detailed-solver experiment, not a production
release. Two one-part craft are held in weak contact for 8 s; their assembly states are
imported into a new world without contact state. Before stepping, the warm world has
contact and the rebuilt world does not. Over 40 subsequent 0.05 s steps under weak
compression, maximum relative position and velocity differences were 4.97e-7 m and
1.71e-6 m/s, with zero endpoint contact-state mismatches after the first step. The
0.001 m and 0.001 m/s tolerances apply only to this fixture. This does not establish
equivalence for active or high-load contact.

Correctness tests cover first-step fuel settlement, three repeated steering and throttle
wakes, and an encounter with a controlled target that coasted for two seconds after
release before a passive craft approached. The encounter compares admission, collision
time and final motion with resident flight; other geometries remain unmeasured.

**Recommendation:** consider releasing isolated quiet orbital shadows, but retain
contacts and meaningful residual motion. Investigate a grace interval for intermittent
control using paired timings and representative populations before choosing a policy.
No release-policy behavior is changed here.

## Detailed encounters

Build `flop_physics_benchmark` as above and pass `--detailed-collisions`.
The frozen fixtures in `tests/support/detailed_collision_fixture.hpp` adapt the thin, grazing,
edge/face, corner/face, rotating, welded and simultaneous contacts from
`experiment/dynamic-collision-contact` at `0f40792`. The benchmark uses 20 outer intervals at
1x and eight at 20x, with four Box2D substeps per solve. It replays each fixture 24 times.
The braking fixture starts a thin striker at 96 m/s with a 0.85 m gap and applies 2,304 m/s²
against its approach for the first outer interval.
The CSV reports missed target contacts, peak penetration sampled at committed outer endpoints,
peak positive kinetic-energy gain in the system COM frame, world-step count in the target
neighborhood, and elapsed real time. It also reports inconclusive casts, invalid queries, steps that
advanced beyond an unresolved search, and the number and largest factor of budget-driven step
enlargements.
The 100:1 simultaneous encounters fail the ordinary penetration
bound. To run the retained stress assertion, pass `"[.collision-stress]"` to
`flop_core_tests`. The default gate excludes that case.

Pass `--collision-index` to compare the production swept-bounds search with a benchmark-only
all-pairs reference on 128 isolated pairs. The CSV reports 4,000 timed searches for each method.
The fixture freezes 2 m boxes, 3 m row spacing, a 20x interval, a 300 m/s translation and a 2 cm
search margin. Both searches must emit the same pairs. Timings cover indexing and pair emission,
excluding shape casts and the solver.


## Passive encounter representations

Run `flop_physics_benchmark --compare-encounter-representations` to compare the same
centered, offset and welded approaches at 20×. A parked control session on the target
selects detailed physics. The passive replay uses compound physics. Neither replay
applies pilot loads. The CSV reports first impulse time, summed normal impulse,
relative COM velocity and spin at the end of the run, and peak penetration and energy
sampled at committed outer endpoints. Timings cover the eight Universe intervals,
including solver and encounter queries. The distributed case uses the uneven 64-craft
fixture above and gives its first pair a 20 m separation and 100 m/s closing speed.
Each timing uses 24 fresh replays.

Run `flop_physics_benchmark --compare-quiet-contacts` for two touching craft under a
weak inward acceleration. After settling, the retained compound pair is compared with
a compound rebuild and a transfer to detailed physics from the same snapshot. The
CSV reports COM and velocity differences after one interval, residual relative kinetic
energy, and time to reach 0.1 mm clearance after reversing the acceleration.

## Instant rapid passes

Run `flop_physics_benchmark --instant-rapid-passes` to replay the uneven
64-craft orbital fixture with an injected rapid pass at 100, 250, 500 and
1,000 m/s relative speed at 1x, 20x and 50x warp. Each replay uses the first
collision fact from any pair. The CSV reports the final replay's response owner
and the mean first-fact normal impulse across replays. Relative X velocity is
for the injected pair at the end of the final replay's impact-containing step.
The diagnostic column gives the mean count of instant collision diagnostic facts
per replay. Each replay's time sums the real time spent in its steps through the first
collision fact. The CSV reports the mean and 95th percentile of those times.
Different speeds take different numbers of steps to reach contact, so the elapsed
times cannot compare response cost across speeds.


## Surface bullet CCD comparison

Build the excluded `flop_terrain_ccd_benchmark` target under the optimized tests preset.

```powershell
cmake --preset tests
cmake --build --preset tests --target flop_terrain_ccd_benchmark
.\build\tests\tests\flop_terrain_ccd_benchmark.exe approach
.\build\tests\tests\flop_terrain_ccd_benchmark.exe cost
```

The two arms use fresh copies of each fixture. The benchmark sets the bullet flag
on the installed craft bodies before stepping and verifies it through Box2D.
Box2D's ordinary continuous collision setting and FLOP's refinement path stay
enabled in both arms. Production continues to enable bullets in surface worlds.

The fixtures pin canonical segments 3003 and 2409, the mildest and steepest v1 segments
around the same 1 km radius terrain profile. The approach matrix covers 2 cm, 5 cm, and
50 cm square parts, a two-part stack in detailed and compound form, nine initial
contact phases within one 60 Hz tick, and four substeps. Initial approach velocities
are chosen to lie just inside the 55 m/s entry limit or, for the already-resident
approaches, the 85 m/s retention limit. The oblique case includes spin. The
grazing case spends most of its speed budget on translation along the segment.
Each fixture starts over the selected segment with sufficient inward motion to
cross it in the first tick. The window is eight ticks.

A miss means that the window contains no positive terrain normal impulse.
Maximum depth is the worst radial corner depth below the canonical polygonal
surface, sampled after each outer tick. A sampled peak is a lower bound on a
transient peak between samples. Impact time is averaged across successful
trials. Linear and angular weld errors are sampled after each tick. A compound
row has zero weld error because its parts share one rigid body. World steps count
the subdivision calls made by refinement. Cells should be compared on their
physical outcomes and work together.

The cost matrix uses eight independent craft worlds on the mild segment with
60 warm-up ticks and eight paired runs of 120 measured population ticks. Mode
order alternates within pairs. Sliding trials target 0.8 m/s tangent velocity
before each tick. Resting trials get one small outward impulse after warm-up.
Only the population step loop is timed. Each arm reports mean and p95 real-time
cost in microseconds per population tick, supported craft-ticks, sampled peak
normal displacement, weld error, and world steps. Displacement in a sliding row
includes terrain changes along its path. Use the signed on-minus-off differences
within each pair to assess an effect. An approximate 95% interval uses the
paired mean and Student's t half-width. An interval containing zero is evidence
that this run did not resolve the cost difference.

## Surface population and terrain-chain benchmark

Build the excluded target with the optimized tests preset and run it from the repository root:

```powershell
cmake --preset tests
cmake --build --preset tests --target flop_surface_population_benchmark
.\build\tests\tests\flop_surface_population_benchmark.exe
```

The frozen fixture uses a 10 km radius rotating body and one-part craft placed in landed
residence directly, so setup and the preceding landing are excluded. For populations of 1,
16, and 64 at 20 m and 600 m spacing, it times 100 exact 1/60-second Universe ticks after
20 warm-up ticks and verifies that all craft remain landed. It then uses 16 fresh
populations per row to time waking the first craft and its first advancing Universe tick
separately. Fixture construction is excluded. The two singleton spacing rows have the
same physical layout and illustrate run-to-run timing noise. Wake and first-step samples
are consecutive measurements, not a paired comparison between the two spacing arms.

The chain rows move an isolated neighborhood's installation interval by 0, 2, or 64 m
per call, with 8 m installation and 64 m retention on each side. They time 120 calls
after 20 warm-up calls, excluding segment enumeration, and report the maximum installed
segment count and changes in canonical segment IDs over the timed interval. Mean and p95
are real-time microseconds; p95 of 16 wake samples is the largest sample. These measurements do not measure grouped landing, broadphase pair counts,
recenter cost, live contact retention, or extreme-speed sweep cost. They do not establish
performance limits or recommend constant changes.

## S9 follow-up surface sweep

```powershell
cmake --preset tests
cmake --build --preset tests --target flop_surface_sweep_benchmark flop_terrain_ccd_benchmark flop_surface_population_benchmark
.\build\tests\tests\flop_surface_sweep_benchmark.exe > build\tests\surface-sweep-results.csv
.\build\tests\tests\flop_terrain_ccd_benchmark.exe contact-rebuild > build\tests\surface-contact-rebuild.csv
.\build\tests\tests\flop_surface_population_benchmark.exe > build\tests\surface-population-followup.csv
```

Run the programs sequentially. The follow-up benchmark emits separate CSV sections;
headers identify the fields for the rows below them. It uses the actual Universe and
terrain forecast for admission, grouped descents, warp transitions and rapid approaches;
coverage-window, terrain rebase, and overlap-index experiments use isolated fixtures.
The 0.25/0.5/1 s coverage rows use `8 + 55 * window` metres as the fixture half-width,
plus 64 m retention. They do not alter the production window. Terrain aliasing compares
seven points per segment with the same continuous seeded noise before polygon sampling;
the sampled polygon remains authoritative. The overlap-index rows are stationary box
proxies, not Box2D's internal broadphase counter. Step timings exclude fixture setup but
include Universe work, and the output records blocked cells rather than treating them as
benchmark execution errors.

`contact-rebuild` settles a two-part craft in an isolated surface neighborhood, creates
another neighborhood at the same solver snapshot and imports the assembly without contact
history, then compares 60 subsequent steps. It reports whether each solver has contact
before the first comparison, endpoint contact mismatches, motion divergence, and mean step
times. It does not change production residency policy.

The run method, per-parameter verdicts, correctness findings, and limits of these
measurements are in [surface_sweep_report.md](surface_sweep_report.md); the captured raw
rows are in [surface_sweep_results.txt](surface_sweep_results.txt).
