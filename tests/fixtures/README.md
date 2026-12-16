# Headless scenarios

These inputs are frozen at d721c96. Never refresh them during a build.
Run `python tests/fixtures/export.py build/check-flight` from the repository root
with Python 3.10+ and a fresh destination. Compare with
`git diff --no-index tests/fixtures/flight-v1 build/check-flight`.
Review changed discriminators and version intentional changes separately.

* flight-v1 retains the body catalog, resources, parts and save from assets.
  The export omits sprite texture overrides because these tests never draw pixels.
  Body lengths are km, angles degrees and days hours. Part masses are tonnes,
  thrust kN, torque kN m and collider coordinates metres. Save state uses metres,
  seconds, radians and kg m^2/s. Resource densities use kg per unit.
* flyby-v1 uses the Sun, Hamswell and Mozza and the initial saved state at UT zero.
  To reproduce, convert the three body YAML orbits to SI and radians, copy the
  Cartesian seed from saves/orbital_test.yaml and apply +4000 m/s prograde.
  Check capture after 3600 seconds followed by escape from the original primary.
* weld-v1 transcribes flight-v1 part masses (tonnes times 1000), nodes and
  polygon vertices (metres) in save order. Rebuild the stack placements and
  fuel from the save, zero the spin, and copy the baseline from
  src/flop/app/orbital_test_physics.hpp at d721c96. Apply the balanced
  480 N s transverse disturbance in craft/box2d_craft_tests.cpp.
* warp-v1 reuses the entire frozen flight-v1 tree. Recreate its YAML from the
  first example in tests/physics/README.md at d721c96, adding assets: flight-v1.
  Rates are Hz, durations seconds, and weld tuples are linear and angular Hz
  followed by the two dimensionless damping ratios. Compare simulation columns
  separately from machine-dependent timing.
