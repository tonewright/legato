# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Build one offline HTML file from the pinned Rust compiler and local sources."""

from pathlib import Path
import base64
import subprocess
import tomllib

here = Path(__file__).resolve().parent
root = here.parents[2]
target = root / "target" / "web"
subprocess.run([
    "cargo", "build", "--release", "--lib", "--locked", "--offline",
    "--manifest-path", str(here.parent / "Cargo.toml"),
    "--target", "wasm32-unknown-unknown", "--target-dir", str(target)
], cwd=root, check=True)
wasm = (target / "wasm32-unknown-unknown/release/legato_lab.wasm").read_bytes()
page = (here / "index.html").read_text(encoding="utf-8")
version = tomllib.loads((root / "Cargo.toml").read_text(encoding="utf-8"))["workspace"]["package"]["version"]
page = page.replace("{{version}}", version)
for name in ("style.css", "lab.js"):
    page = page.replace("{{" + name + "}}", (here / name).read_text(encoding="utf-8"))
output = target / "legato.html"
output.write_text(page.replace("{{wasm}}", base64.b64encode(wasm).decode("ascii")), encoding="utf-8")
print(output)
