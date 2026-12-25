# Spring response at 60 Hz

The [archived samples](data/response-60hz.csv) come from the synthetic CPU replay recorded before the library was extracted. They describe a single bone, before skin weights or rendering. They provide a reference for a future run of the standalone crate. No game animation or character data is included.

![Classic and Directional peak displacement and vertical landing response](response.svg)

## Measurements

Peaks include all 120 samples. The last two columns show how long after the input stopped the tip was last measured more than 0.5 mm from its animated position. A smaller value means the motion stays below that threshold sooner. At 60 Hz, adjacent samples are about 16.7 ms apart.

| Input | Classic peak (mm) | Directional peak (mm) | Classic last (ms) | Directional last (ms) |
| --- | ---: | ---: | ---: | ---: |
| Walk | 3.92 | 3.92 | 167 | 167 |
| Run | 10.86 | 10.83 | 300 | 300 |
| Stop at 2 m/s | 13.21 | 10.66 | 383 | 317 |
| Land at 3 m/s | 13.75 | 10.70 | 450 | 317 |
| Half turn | 9.26 | 8.89 | 317 | 317 |

A walk stays within the range where both responses accept the same transverse input. A hard landing gives Directional enough energy to soften the impulse. The higher Classic peak also makes the spring stiffen more as it approaches its limit. This changes the timing of the rebound even at the same configured period.

## Replay the inputs

The [response cases](../src/response.rs) use the [single-bone fixture](../src/soft_tests.rs). Both responses use an 80 mm bone pointing along negative Y, a 0.26 s period, a 0.30 s settling time and a 10° limit. The fixture sets the stretch fraction to the numerical value of the limit in radians, about 0.17453. It uses a 0.1 s reset gap, a 1 m jump threshold and zero extra root travel.

Each input starts from fresh state, runs for one second and holds the last animated pose for the rest of the two-second window. The walk oscillates vertically at 2 Hz. The run combines vertical motion with rotation. The stop translates along X, the landing descends along Z and the half turn rotates about Z. Only the `SpringResponse` value changes between each pair.

For each frame, subtract the animated tip from the simulated tip in the same coordinate system. In the CSV, `classic_mm` and `directional_mm` are the lengths of those vectors. The `_z_mm` columns retain the signed vertical components. The figure uses each input's maximum length and the landing's vertical components from frames 60 through 90 inclusive. Frame 60 is the instant of impact.

The [stop example](../examples/stop.rs) demonstrates the API with a different speed and stretch. To compare a future build to this snapshot, use the response fixture at 60 Hz. Check both peak and last sample above threshold. The [test suite](../src/response.rs) also checks relative behavior across rates without treating these rounded numbers as exact targets.
