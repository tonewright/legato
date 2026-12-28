# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Audit the standalone package graph and shader includes without compiling anything."""

from pathlib import Path
import re
import tomllib
from difflib import unified_diff

from api_surface import comparable, header_pairs, snapshot

ROOT = Path(__file__).resolve().parents[1]


def require(condition, detail):
    if not condition:
        raise SystemExit(detail)


def manifest(path):
    return tomllib.loads(path.read_text(encoding="utf-8"))


def check_packages():
    root = manifest(ROOT / "Cargo.toml")
    math = manifest(ROOT / "crates/legato-math/Cargo.toml")
    require(root["workspace"]["members"] == ["crates/legato-math"], "unexpected workspace member")
    for package, name in [(root, "legato"), (math, "legato-math")]:
        require(package["package"]["name"] == name, f"expected {name}")
        require(package["package"]["license"] == {"workspace": True}, f"{name} must inherit the license")
        require(package["package"]["publish"] is False, f"{name} must remain private")
        require(not any(k in package for k in ("dev-dependencies", "build-dependencies", "target")), "review added dependencies")
    require(root["workspace"]["package"]["license"] == "GPL-3.0-or-later", "unexpected workspace license")
    require((ROOT / "LICENSE").read_bytes() == (ROOT / "crates/legato-math/LICENSE").read_bytes(),
            "workspace and math licenses differ")
    require(not math.get("dependencies"), "math must stand alone")
    require(set(root["dependencies"]) == {"legato-math"}, "unexpected root dependency")
    require(root["dependencies"]["legato-math"]["path"] == "crates/legato-math", "math must be local")
    version = root["workspace"]["package"]["version"]
    require(root["dependencies"]["legato-math"]["version"] == version, "math version mismatch")
    require({"API.md", "docs/api-*.txt"} <= set(root["package"]["include"]), "the package must include its contract")
    lab = ROOT / "tools/lab"
    tools = manifest(lab / "Cargo.toml")
    require(tools["dependencies"] == {"legato": {"path": "../.."}}, "unexpected lab dependency")
    lab_locked = manifest(lab / "Cargo.lock")["package"]
    require(sorted(p["name"] for p in lab_locked) == ["legato", "legato-lab", "legato-math"]
            and all("source" not in p for p in lab_locked), "unexpected lab dependency graph")
    locked = manifest(ROOT / "Cargo.lock")["package"]
    require(sorted(p["name"] for p in locked) == ["legato", "legato-math"], "unexpected locked dependency")
    require(all(p["version"] == version for p in locked), "lockfile version mismatch")
    require(all("source" not in p for p in locked), "external dependency")


def check_headers():
    files = {path.name: path.read_text(encoding="utf-8") for path in (ROOT / "shaders").glob("*.hlsli")}
    exports = (ROOT / "src/gpu.rs").read_text(encoding="utf-8")
    pairs = header_pairs(exports)
    require(files and sorted(pairs) == sorted((name, name) for name in files), "incomplete header exports")
    for name, text in files.items():
        require("register(" not in text, f"host binding in {name}")
        for include in re.findall(r'^\s*#include\s+"([^"]+)"', text, re.MULTILINE):
            require(include in files, f"missing {include} from {name}")


def check_api():
    # Patch releases keep the contract frozen at the start of their minor version.
    major, minor, _ = manifest(ROOT / "Cargo.toml")["workspace"]["package"]["version"].split(".")
    contract = ROOT / f"docs/api-{major}.{minor}.0.txt"
    require(contract.is_file(), f"missing {contract.name}")
    expected = contract.read_text(encoding="utf-8")
    actual = snapshot(ROOT)
    if comparable(actual) != comparable(expected):
        delta = unified_diff(expected.splitlines(), actual.splitlines(), fromfile=contract.name, tofile="workspace", lineterm="")
        raise SystemExit("Frozen API differs. Review API.md before changing the contract.\n" + "\n".join(delta))


if __name__ == "__main__":
    check_packages()
    check_headers()
    check_api()
    print("Local package graph, shader includes and frozen API declarations verified.")
