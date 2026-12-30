# Reporting a security issue

For issues that could expose data or compromise an application, use
**Security → Report a vulnerability** on GitHub.
If the button is unavailable, follow
[Tonewright’s reporting instructions](https://github.com/tonewright/.github/blob/main/SECURITY.md) to request a private contact.

Include the revision, target, toolchain and a minimal synthetic reproducer. Keep private recordings, game assets, credentials and unrelated logs out of the report.

Consumers must validate external data before constructing a rig. Check finite values, topology, slot indices and buffer capacities before dispatch. GPU tables are internal data produced by the matching library revision.
