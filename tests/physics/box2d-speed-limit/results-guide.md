# FLOP Box2D speed-limit measurements

The measurements use FLOP `3aef19869f3dcf10969fea9686c7697b88191168` and its pinned Box2D 3.2.0. The branch report records settings, fixture designs, provisional thresholds and limitations.

| File | Content |
|---|---|
| `frame.csv` | 600 rows of gravity-free two-body frame comparisons |
| `forces.csv` | 500 rows of force increments at known common speeds |
| `collision.csv` | 2,773 seeded impact and separated collision sweep rows |
| `assembly.csv` | 2,625 rotation, load, position and containment rows |
| `performance.csv` | 160 raw solver performance cells |
| `no-op.csv` | 2,750 full suite/cap results with before/after differences versus 400 m/s |
| `universe-*.csv` | 300 committed-motion and lifecycle rows per cap, including clamp counts |
| `universe-*.bin` | Raw Box2D samples corresponding to byte ranges in the Universe CSVs |
| `flight-*.csv` | Existing orbit, burn and coast fixture output per cap |
| `flight-traces.csv` | SHA-256, length and baseline equality of each flight fixture solver trace |
| `orbital-64-*.csv` | Existing distributed neighborhoods benchmark at 1x and 20x |

The before/after speed columns are maximum part-center speeds over outer-step boundaries. A flag is one body/outer-step, and the pipe-separated indices identify standalone fixture bodies in creation order. The combined Box2D flag covers both linear and angular limiting. In the two-part collision fixture the striker is body 0. AABB sizes are diagonals. `persistent_pairs` counts entries in the pair set, and the reported contact count includes persistent contacts. `fat_aabb_diag_m` includes the broadphase margin. Reported maxima may come from different samples within a row.

The assembly rows use a 0.5-second horizon. The zero-boost reference uses the same geometry and timestep at the diagnostic cap. `delta_L` measures final minus initial angular momentum about the system COM. `delta_Px` and `delta_Py` are net momentum changes, and `delta_E` is final minus initial total kinetic energy in solver coordinates. In recentered diagnostic worlds, raw position-based travel includes the coordinate shift. Use the explicit `recenter_error_m` and relative pose columns for comparisons across that shift.

Collision rows with the suffix `_fine` used 32× finer outer intervals. A negative response time means the recorded event was absent. `first_impulse_step_begin_sec` comes from available contact manifold points. `response_step_sec` is based on target velocity/spin change and can capture a response missed by the contact point sample. `oracle_sec` is a linear fixed-attitude cast from the initial state. Seeded overlaps use it only as an auxiliary signal. The ideal x velocities are the one-dimensional frictionless two-mass formula and are intended for the seeded centered cases. `relative_mps` at seed is the normal approach speed for the oblique fixture. Their elasticity and phase are explicit in the row.

Each Universe binary range uses little-endian records. Each solver step begins with one signed 32-bit body count and one float32 outer interval. There follow that many body slots in Box2D ID order. Each slot is ten float32 values and one signed 32-bit integer. The values are position x/y, final velocity x/y, final spin, rotation cosine/sine, initial velocity x/y, initial spin, then the clamp flag. The CSV's byte end is exclusive. Slots identify Box2D bodies within that solve, and can be remapped across destruction, creation or regrouping. The sample preceding rebase is captured at the Box2D boundary before the Universe publishes inertial state.
