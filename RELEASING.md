# Preparing a revision

Keep both packages on one workspace version. Update the changelog and document table or solver compatibility changes. Run the checks in [CONTRIBUTING.md](CONTRIBUTING.md) and the consumer's GPU comparison before tagging a release. Record target, compiler, clock, motion inputs and tolerances.

The repository is private. Consumers pin the same commit for both packages. Registry publication is disabled. The verification workflow runs on pull requests, pushes to main and manual dispatch. It does not publish artifacts. Review all native jobs and record the hardware comparison separately.
