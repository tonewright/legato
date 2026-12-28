# Release checklist

1. Set both crates to the same workspace version.
2. For a new minor version, save the output of `python tools/api_surface.py` as `docs/api-<version>.txt`. Patches keep the snapshot of their minor version.
3. Update the [changelog](CHANGELOG.md). Note any solver or packed layout changes.
4. Run the [local checks](CONTRIBUTING.md#run-the-checks) and review all [CI jobs](.github/workflows/check.yml).
5. For driven groups, verify [motion, parity and allocations](docs/DRIVEN.md#release-checks). Run the [full timing matrix](tools/lab/README.md#driven-groups-on-windows) with `--require-gates`. Review build-to-build changes separately.
6. Compare the consumer's GPU output with the CPU. Record hardware, compiler, timestamps, motion inputs and tolerances.
7. Tag the verified commit. Pin both crates to that revision.

CI verifies changes on pushes to main, pull requests and manual runs. Registry publication is disabled.
