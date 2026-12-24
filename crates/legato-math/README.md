# legato-math

Shared numerical types for skeletal animation. Includes f64 vector, affine, rotation, eigensystem and closest-point operations, f32 vectors, and four-lane arithmetic for contact calculations.

An affine transform applies `M p + t` to column vectors. Matrices store rows. Quaternions store the scalar first. The caller chooses coordinate axes and units.

The crate has no dependencies. The four-lane module uses SSE on x86-64 and scalar operations elsewhere. Its public API is safe. See the [workspace boundaries](../../docs/BOUNDARIES.md) and [license](LICENSE).
