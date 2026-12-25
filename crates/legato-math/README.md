# legato-math

Dependency-free vectors, transforms, rotations and geometry for skeletal animation.

- Store matrices by row. Apply `M p + t` to column vectors.
- Store quaternions as `[w, x, y, z]`.
- Choose one coordinate system and length unit for the whole rig.

The crate uses `f64` for geometry and offers `f32` vector helpers. Four-lane contact math uses SSE on x86-64 and scalar operations elsewhere.

[Use with Legato](../../docs/DEPENDENCIES.md) · [License](LICENSE)
