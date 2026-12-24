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
