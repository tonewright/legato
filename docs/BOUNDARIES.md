# Boundaries

| Legato owns | A consumer owns |
| --- | --- |
| Motion of tips relative to animated joints | Skeleton discovery, names, retargeting and rest pose |
| Spring integration, chains, cone limits, rings, capsules and leg drape | Deciding which bones and surfaces participate |
| Fitting geometry supplied as points | File formats, mesh editing, weight painting and baking |
| Pose transforms and additive delta rows | Palette allocation, skinning, rendering and presentation |
| Packed tables and HLSL arithmetic | Device bindings, dispatches, synchronization and readback |
| Synthetic motion cases and numerical invariants | Presets, controls, user settings and visual acceptance |

The simulation receives joint locations and numbered slots. A spring can drive a strap, a pendant or a soft region with the same API. Region names and silhouette rules belong to the authoring application.

The cloth solver models chains of bones. It cannot simulate arbitrary cloth triangles. Capsule contacts and the optional two-leg drape are its current collision models.

## Porting a rig

| Assumption | Consequence for a new caller |
| --- | --- |
| [Bind-space transforms](../src/slot.rs) | Compose the skeleton hierarchy and remove the bind pose before passing rows. A local joint rotation alone does not describe the motion of the tip. |
| [Gravity relative to the rest pose](../src/cloth.rs) | Cloth assumes the rest shape already includes sag. Both CPU and GPU apply the difference between gravity and gravity rotated by the animated bone. An identity transform gives zero extra pull. |
| [Vertical direction](../src/cloth/ring.rs) | Ordinary motion accepts any up axis. Without usable gravity, ring ordering and single-joint [fitting](../src/cloth/fit.rs) can fall back to negative Z. A collapsed animated segment has the same fallback in the [kernel](../shaders/cloth_step.hlsli). |
| [Leg draping](../src/cloth/laid.rs) | This optional CPU pass accepts one or two legs, each with two segments and five radii. More than two disables the whole pass silently. Use independent capsules for rigs with other shapes. |
| [Set sizes](../src/soft.rs) | A spring set holds 32 bones and a cloth set holds 128, even on CPU. Partition only independent groups. A parent, ring or collision relationship cannot automatically cross a set boundary. |
| [GPU packing](../src/cloth/table.rs) | Cloth slots are CPU indices narrowed to 32-bit words. Map external IDs to dense slots first. GPU cloth also requires a nonempty set, at most 64 capsules and at most 64 shared rows. |

### Units and time

For a Y-up rig measured in centimetres, use `gravity([0.0, 1.0, 0.0], 0.01)` and `jump: 100.0` for a one-metre reset. For a Z-up rig in metres, use `gravity([0.0, 0.0, 1.0], 1.0)` and `jump: 1.0`. Slot translations, rest points, radii and root displacement must all use the same scale. A rest segment must be longer than 0.000001 scene units.

Use a monotonic source for both solvers. [Spring steps](../src/soft.rs) and GPU passes take wrapping microseconds. [CPU cloth](../src/cloth.rs) takes seconds and caps its configured reset gap at 0.25 s. It normally advances in 1/120 s ticks. If five or more ticks are due, it divides the elapsed time across four longer steps.
