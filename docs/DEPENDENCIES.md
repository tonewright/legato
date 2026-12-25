# Dependencies

`legato` depends only on the workspace member `legato-math`. Both packages use the Rust standard library, target Rust 1.95 or later and disable registry publication. Neither requires a build script, a native SDK, host features, external Git dependencies or a sibling checkout.

The repository pins its development toolchain. The examples, tests and shader source ship in the checkout. Python 3.11 or later runs the optional source audit, benchmark chart and browser demo builder. The [lab](../tools/lab/README.md) is a separate workspace for verification and examples. The consuming application selects its GPU compiler and optimization profiles.

The [simulation API](../API.md) exposes common transform types and vector helpers through `legato::math`. Use `legato-math` directly for advanced geometry or four-lane arithmetic. When consuming both crates from Git, use the same URL and revision so each transform has one Rust type identity.
