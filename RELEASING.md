# Release checklist

1. Set both crates to the same workspace version.
2. Update the [changelog](CHANGELOG.md). Note any solver or packed layout changes.
3. Run the [local checks](CONTRIBUTING.md#run-the-checks) and review all [CI jobs](.github/workflows/check.yml).
4. Compare the consumer's GPU output with the CPU. Record hardware, compiler, timestamps, motion inputs and tolerances.
5. Tag the verified commit. Pin both crates to that revision.

CI verifies changes on pushes to main, pull requests and manual runs. Registry publication is disabled.
