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
neighborhood, and wall time. It also reports inconclusive casts, invalid queries, steps that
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
per replay. Each replay's time sums the wall time of its steps through the first
collision fact. The CSV reports the mean and 95th percentile of those times.
Different speeds take different numbers of steps to reach contact, so the elapsed
times cannot compare response cost across speeds.
