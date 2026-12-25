# Provenance

The initial source comes from the GPL-3.0-or-later Overtone workspace at commit `bea073f7909be499f9385e230621c1ed928db546`. Original copyright notices are retained.

| Original path | Legato location |
| --- | --- |
| `runtime/overtone/src/core/overtone-drive/src/{soft,soft_tests,response,slot,cloth,cloth_tests}.rs` and `cloth/` | `src/` |
| `crates/formats/linear/src/` affine, vector, rotation, eigen, nearest-point and four-lane code | `crates/legato-math/src/` |
| `runtime/overtone/src/host/passes/` soft step, cloth arithmetic, transform math and layouts | `shaders/` |
| `runtime/overtone/src/core/overtone-drive/tests/cloth_pin.rs` table cases | `tests/cloth_table.rs` |

The [response snapshot](REPLAY.md) retains the 60 Hz samples from the synthetic Classic and Directional comparison recorded before the split. Its inputs are defined in [response.rs](../src/response.rs). The CSV stores the 3D magnitudes and signed vertical offsets in millimetres, rounded to seven decimal places.

This is a source extraction. The consumer keeps runtime scheduling, draw jobs, the graphics fixture runner and generated device binaries. No models, recordings, proprietary data or host credentials are included.
