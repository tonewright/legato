# SPDX-FileCopyrightText: 2026 stringwright
# SPDX-License-Identifier: GPL-3.0-or-later

"""Source-level review guard for the workspace's declaration style.

Collect signatures, public fields, variants, derives, layout macros, shader
callbacks and the macros a host can define. This runs without Cargo. It does not infer types or expand Rust macros.
"""

from pathlib import Path
import re


HOST_STRUCTS = ("Affine", "Spring", "Lever", "Moved")
INTERNAL_MACROS = ("LEGATO_DRIVE_MATH", "LEGATO_SKIP_PARENTS")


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
        if line.startswith("impl_error!("):
            invocation = line
            while not invocation.endswith(";"):
                i += 1
                if i == len(lines):
                    raise ValueError("unclosed impl_error! invocation")
                invocation += lines[i].strip()
            yield compact(invocation.replace(",", ", "))
            continue
        if line.startswith("impl"):
            owner = compact(line.split("{", 1)[0])
            if " for " in owner:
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
    entries = list((root / "shaders").glob("*_step.hlsli"))
    common = root / "shaders/soft_common.hlsli"
    if common.exists():
        entries.append(common)
    for path in sorted(entries):
        signatures = [
            compact(s) for s in path.read_text(encoding="utf-8").splitlines()
            if re.fullmatch(r"\w+\s+\w+\(.*\);|void \w+_swing\(.*\)", s)
        ]
        sections.append([path.relative_to(root).as_posix(), *signatures])
    # Every macro a host may define before including a kernel, and the structs its hooks receive.
    text = "\n".join(p.read_text(encoding="utf-8") for p in sorted((root / "shaders").glob("*.hlsli")))
    springs = "".join((root / "shaders" / f).read_text(encoding="utf-8") for f in ("drive_math.hlsli", "soft_common.hlsli"))
    sections.append(["shader structs", *(compact(re.search(rf"^struct {name} {{.*?^}};", springs, re.M | re.S)[0])
                                         for name in HOST_STRUCTS)])
    sections.append(["shader macros", *sorted(set(re.findall(r"\bLEGATO_\w+", text)) - set(INTERNAL_MACROS))])
    for path in sorted((root / "shaders").glob("*_table.hlsli")):
        constants = [compact(s) for s in path.read_text(encoding="utf-8").splitlines() if s.startswith("static const uint ")]
        sections.append([path.relative_to(root).as_posix(), *constants])
    return "\n\n".join("\n".join(section) for section in sections) + "\n"


if __name__ == "__main__":
    print(snapshot(Path(__file__).resolve().parents[1]), end="")
