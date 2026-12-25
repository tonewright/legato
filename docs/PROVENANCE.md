# Provenance

The initial source comes from the GPL-3.0-or-later Overtone workspace at commit `bea073f7909be499f9385e230621c1ed928db546`. Original copyright notices are retained.

| Original path | Legato location |
| --- | --- |
| `runtime/overtone/src/core/overtone-drive/src/{soft,soft_tests,response,slot,cloth,cloth_tests}.rs` and `cloth/` | `src/` |
| `crates/formats/linear/src/` affine, vector, rotation, eigen, nearest-point and four-lane code | `crates/legato-math/src/` |
| `runtime/overtone/src/host/passes/` soft step, cloth arithmetic, transform math and layouts | `shaders/` |
| `runtime/overtone/src/core/overtone-drive/tests/cloth_pin.rs` table cases | `tests/cloth_table.rs` |

The [reference data](REPLAY.md) comes from a synthetic 60 Hz CPU replay recorded before extraction. It contains no models, personal recordings or game data. Hosts retain their own render passes, storage bindings and compiled shaders.
