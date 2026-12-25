# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Source-level review guard for the workspace's declaration style.

Collect signatures, public fields, variants, derives, layout macros and shader
callbacks. This runs without Cargo. It does not infer types or expand Rust macros.
"""

from pathlib import Path
import re


def header_pairs(source):
    return re.findall(
        r'\(\s*"([^"]+\.hlsli)"\s*,\s*include_str!\(\s*"\.\./shaders/([^"]+)"\s*\)\s*,?\s*\)',
        source,
    )


def comparable(text):
    """Ignore rustfmt wrapping and trailing commas in named fields and method arguments."""
    lines = []
    for line in text.splitlines():
        # Keep tuple syntax intact. A one-element tuple needs its comma.
        line = re.sub(r",\s*}", "}", line)
        if "fn " in line:
            args, arrow, result = line.partition(" -> ")
            line = re.sub(r",\s*\)$", ")", args) + arrow + result
        lines.append(re.sub(r"\s*([{}(),])\s*", r"\1", line))
    return lines


def compact(s):
    return " ".join(s.split())


def declarations(source):
    lines = [line.split("//", 1)[0].rstrip() for line in source.splitlines()]
    owner = ""
    for i, line in enumerate(lines):
        if line.startswith("impl"):
            owner = compact(line.split("{", 1)[0])
            if " for " in owner or line.startswith("impl_error!("):
                yield owner
        elif line == "}":
            owner = ""
        if line.strip().startswith(("layout! {", "each! {")):
            yield from (item.strip() for item in block(lines, i) if item.strip())
        if line.strip().startswith("vectors!("):
            yield line.strip()
        if not line.lstrip().startswith("pub "):
            continue
        decl = line.strip()
        if re.match(r"pub (?:struct|trait|enum) ", decl):
            start = i
            while start and lines[start - 1].startswith(("#[derive(", "#[repr(")):
                start -= 1
            yield from lines[start:i]
            if decl.startswith(("pub enum ", "pub trait ")):
                yield compact(" ".join([decl, *block(lines, i), "}"]))
                continue
        if re.match(r"pub (?:const )?fn ", decl):
            while "{" not in decl:
                i += 1
                decl += " " + lines[i].strip()
            decl = decl.split("{", 1)[0]
        elif decl.startswith("pub use "):
            while not decl.endswith(";"):
                i += 1
                decl += " " + lines[i].strip()
        elif decl.startswith("pub const HEADERS:"):
            yield from (name for name, _ in header_pairs(source))
            decl = decl.split(" = ")[0]
        prefix = owner + "  " if owner and line.startswith(" ") else ""
        yield prefix + compact(decl.removesuffix(" {"))


def block(lines, start):
    indent = len(lines[start]) - len(lines[start].lstrip())
    for line in lines[start + 1:]:
        if line == " " * indent + "}":
            return
        yield line
    raise ValueError(f"unclosed declaration {lines[start]}")


def snapshot(root):
    sections = []
    for tree in ("src", "crates/legato-math/src"):
        for path in sorted((root / tree).rglob("*.rs"), key=lambda p: p.as_posix()):
            items = list(declarations(path.read_text(encoding="utf-8")))
            if items:
                sections.append([path.relative_to(root).as_posix(), *items])
    for path in sorted((root / "shaders").glob("*_step.hlsli")):
        signatures = [
            compact(s) for s in path.read_text(encoding="utf-8").splitlines()
            if re.fullmatch(r"\w+\s+\w+\(.*\);|void \w+_swing\(.*\)", s)
        ]
        sections.append([path.relative_to(root).as_posix(), *signatures])
    for path in sorted((root / "shaders").glob("*_table.hlsli")):
        constants = [compact(s) for s in path.read_text(encoding="utf-8").splitlines() if s.startswith("static const uint ")]
        sections.append([path.relative_to(root).as_posix(), *constants])
    return "\n\n".join("\n".join(section) for section in sections) + "\n"


if __name__ == "__main__":
    print(snapshot(Path(__file__).resolve().parents[1]), end="")
