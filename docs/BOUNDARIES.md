# Boundaries

| Legato owns | A consumer owns |
| --- | --- |
| Motion of tips relative to animated joints | Skeleton discovery, names, retargeting and rest pose |
| Spring integration, chains, cone limits, rings, capsules and articulated draping | Deciding which bones and surfaces participate |
| Fitting geometry supplied as points | File formats, mesh editing, weight painting and baking |
| Pose transforms and additive delta rows | Palette allocation, skinning, rendering and presentation |
| Packed tables and HLSL arithmetic | Device bindings, dispatches, synchronization and readback |
| Synthetic motion cases and numerical invariants | Presets, controls, user settings and visual acceptance |

The simulation receives joint locations and numbered slots. A spring can drive a strap, a pendant or a soft region with the same API. Region names and silhouette rules belong to the authoring application.

Cloth models chains of bones. The host supplies the skin weights. The library does not simulate arbitrary cloth triangles.

## Porting a rig

| Assumption | Consequence for a new caller |
| --- | --- |
| [Bind-space transforms](../src/slot.rs) | Compose the skeleton hierarchy and remove the bind pose before passing rows. A local joint rotation alone does not describe the motion of the tip. |
| [Gravity relative to the rest pose](../src/cloth.rs) | Cloth assumes the rest shape already includes sag. Both CPU and GPU apply the difference between gravity and gravity rotated by the animated bone. An identity transform gives zero extra pull. |
| [Vertical direction](../src/cloth/ring.rs) | Fitting and ring ordering use gravity when available. Choose a fallback with `Gravity::with_down` for zero gravity or collapsed animated segments. A plain zero vector defaults to negative Z. |
| [Articulated draping](../src/cloth/laid.rs) | One or more chains of tapered segments can push the same contact field. The CPU processes segments four at a time. Each articulated joint may span a group boundary. |
| [Set sizes](../src/soft.rs) | Use `new_cpu` for large sets. The compatibility constructors retain the GPU bone limits. Only split sets where the groups are independent. |
| [GPU packing](../src/cloth/table.rs) | Map external IDs to dense slots. A 32-bit palette count cannot address slot 4294967295 or above. `try_table` reports invalid slots and unsupported configurations. |

### Units and time

For a Y-up rig measured in centimetres, use `gravity([0.0, 1.0, 0.0], 0.01)` and `jump: 100.0` for a one-metre reset. For a Z-up rig in metres, use `gravity([0.0, 0.0, 1.0], 1.0)` and `jump: 1.0`. Slot translations, rest points, radii and root displacement must all use the same scale. A rest segment must be longer than 0.000001 scene units.

Use [`Timestamp`](../src/time.rs) for both solvers. Each instance keeps the full microsecond count. GPU passes receive `wrapping_micros()`. Clear GPU history on a rewind or after a full 32-bit cycle without a step.

CPU cloth caps the configured reset gap at 0.25 s. It normally advances in 1/120 s ticks. If five or more ticks are due, it divides the elapsed time across four longer steps.
