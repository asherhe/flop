# S9 surface follow-up measurements

These are observations from one optimized Windows/MinGW run on an Intel Core i5-13420H.
Timings are real-time measurements, not confidence intervals or proposed limits. The
benchmark fixtures vary initial conditions and benchmark-only terrain intervals; production
constants and behavior remain unchanged. Raw rows and column names are in
[surface_sweep_results.txt](surface_sweep_results.txt).

## Correctness observations

| Production parameter | Fixture range | Result | Verdict |
| --- | --- | --- | --- |
| Admission clearance 45 m / release 90 m | 10, 44, 46, 89, 91 m initial; outward 35, 45, 54 m/s | Three outward cases emitted release at 90.09–90.20 m. The 55 admission cells had no blocked ticks. | Boundary behavior observed; sampled cases only. |
| Surface speed 55 / 85 m/s | Tangential 0, 54, 56, 84, 86 m/s; radial 10–86 m/s; release increments 84–86 m/s | Grazing at 54 m/s entered; 56 m/s stayed external in the sampled short passes. 84 m/s release increment retained and 86 m/s released; the 85 m/s row measured slightly above 85. | Sampled boundary behavior observed; exact equality unresolved. |
| Part speed 75 / 125 m/s | Initial spin 0–180 rad/s; release spin increments 170–180 rad/s | Entry occurred at reported part speed 70.71 m/s and did not occur at initial spin 110 rad/s. Release occurred at a reported part speed of 127.31 m/s. | Sampled boundary behavior observed; exact boundaries unresolved. |
| Admission lead 0.5 s | Starting clearance 60–80 m, radial speed 10, 30, 54 m/s | Nine cells entered before their observed contact, with 1.02–2.28 s between reported entry and contact. | No late entry in these nine cells; not a proof for all trajectories. |
| Coverage window 0.5 s; install / retention 8 / 64 m | Isolated intervals for 0.25, 0.5, 1 s at 55 m/s; install margins 4–16 m, retention 0–128 m, movement 2 or 64 m/call | No center or adjacent segment was missing in 21 isolated interval cells. In the admission matrix, no installed segment was missing in 460 sampled near-ground corner checks. | No sampled gap; endpoint sampling cannot establish absence of transient tunneling or contact loss at all seams. |
| Support quiet interval 0.25 s, normal speed 0.5 m/s; landed quiet 0.75 s | Two sites, gravity 5/8/15 m/s², square and rectangular parts, passive / controlled, warp requested after support or after settlement | Without early warp all 24 cells settled once, with at most 4.41 mm sampled corner depth. With early warp all 24 blocked; 12 passive blocked ticks also published settlement, while 12 controlled cells had not settled. | **Failure:** advancing after early warp blocked. The exact 0.5 m/s support boundary and continuous angular-energy evolution were not isolated. |
| Terrain spacing 2 m | Seven interior samples per segment on the 1 km profile, including slope ≥0.8 | Maximum difference from the continuous source noise was 0.608 m overall and 0.440 m on steep segments. The physical surface is the sampled polygon, not the continuous source. | Aliasing magnitude observed; no independent correctness tolerance established. |
| Recenter threshold 4 km | Paired surface/comoving group separations 3.9, 4.0, 4.1, 7.8 km | One-step distant-member position difference was 0.249–0.320 mm; shifts of 2.05 and 3.90 km occurred at 4.1 and 7.8 km. | Sampled one-step precision observed; not a long-duration bound. |
| Rapid fallback | Direct and grazing approaches at 100–5,000 m/s on mildest and steepest 10 km profile segments | Eight of eight direct Universe impacts emitted fallback diagnostics. Eight grazing passes had no contact in their 0.1 s windows. The isolated forecast had zero committed-contact fallbacks in eight direct hits, while recording eight possible fallback candidates. | **Finding:** fallback is frequent for these direct impacts. Grazing fallback frequency on actual impacts remains unmeasured. |

Early-warp blocked reasons were 12 `Terrain clearance search exhausted its prefixes`, 11
`Encounter requires detailed physics before advancing warp`, and one `Terrain requires
clearance or contact handling before motion can continue`. The scheduler was used after
selecting warp; blocked-tick facts are retained in the counts.

## Performance observations

| Production parameter or operation | Fixture range | Result | Verdict |
| --- | --- | --- | --- |
| Proximity 512 m / release margin 64 m | Initial separations 400–800 m; departing pairs from 500 and 510 m | 510 m grouped and 514 m did not. Departing pairs remained grouped through 576.53–576.56 m and split at 577.53–577.56 m at 0.1 s sampling. | Boundary observed; split can occur between samples. |
| Group extent 8 km | 4, 8, 16, 21 craft at 470 m spacing | The 16-craft case had one world; the 21-craft case had two worlds and one declined link. One-step setup cost was 0.57–5.0 ms. | Extent refusal observed; single timing samples. |
| Grouped landing | 2, 4, 8 craft, 10 m spacing | All settled in 139, 202, 374 ticks; mean complete-step cost 0.202, 0.266, 0.383 ms; maximum sampled step 8.21, 20.82, 35.03 ms. | Tail cost observed; no statistical limit inferred. |
| Broadphase pairs | 2–16 axis-aligned proxy shapes, 0.8–470 m spacing | Production swept-overlap index returned 1–15 overlaps for 0.8 m spacing and zero for ≥1.5 m. | Proxy only. Actual Box2D broadphase pair counts during grouped landing are not exposed or measured. |
| Footprint budget 64 chunks | 16,000–16,400 requested segment span | 16,382 span installed 16,384 segments; 16,384 and 16,400 spans were rejected with no installed segments. | Guard observed, including its two-segment padding. |
| Chain churn and retention | Movement 0, 2, 64 m per call | The 64 m row added and removed 3,840 segments each over 120 measured calls; mean/p95 preparation was 26.55/183.3 µs. | Cost observed in an isolated no-contact world. |
| Warm surface contact | Mild / steep sites, detailed / compound, 60 steps after rebuild | Zero endpoint contact mismatches; maximum position difference 0.034 mm and velocity difference 0.000468 m/s. | Limited quiet-contact replay; not evidence for high-load equivalence. |
| Parked wake | 1, 16, 64 parked craft, spacing 20 / 600 m, 16 fresh wakes per row | 64-craft wake mean/p95 465/576 µs at 20 m and 646/1,398 µs at 600 m; first-step means 548 and 701 µs. | Noisy single-run timing; setup and prior landing excluded. |
| Recenter cost | Isolated static chains with 256–16,384 segments | Rebase took 0.272–23.34 ms; maximum endpoint rebase error 0.12–1.95 mm. | Largest fixture extends beyond the normal group extent; timings are single samples. |
| Extreme-speed forecast / Universe tick | Direct and grazing 100–5,000 m/s Universe cases; isolated forecasts through 10,000 m/s | Direct 100 m/s impact ticks took 1.77–1.84 s; 5,000 m/s impact ticks took 45–47 ms. Durations differ, so these are not speed-to-speed cost comparisons. | Large single-tick cost observed; no statistical limit inferred. |
| Grazing cell | 10 m clearance, −1 m/s radial, 54 m/s tangential, 30 ticks | One entry, no releases or contacts; 440 segment additions, zero removals, zero reported inconclusive refinement diagnostics, mean complete step 409 µs. | No observed oscillation in this short cell. Full forecast refinement counts are not exposed in the Universe path. |

No parameter change is recommended by this report. Physical tolerances, severe-impact
stabilization, and gameplay acceptance remain owner decisions.
