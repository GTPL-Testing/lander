#!/usr/bin/env python3
"""Bundle everything one vehicle needs for a test or launch into one folder and a .tar.gz.

    python3 tools/export_vehicle.py monoprop            # build and bundle
    python3 tools/export_vehicle.py monarch --no-build  # source, parameters and docs only
    python3 tools/export_vehicle.py --list

What goes in the bundle is listed in vehicles/<name>/export.toml. The bundle holds:

    MANIFEST.md     the exact git commit, build commands, toolchain versions and a SHA-256 for every file
    params/         the vehicle's parameter and configuration files (copied flat, for test day)
    docs/           the vehicle's READMEs and the team action items
    bin/            the built binaries (firmware images, flight and ground programs)
    source/         the source code the binaries were built from, at that commit (git archive)

The export refuses to run with uncommitted changes, so the commit in the manifest is exactly what
was built. Pass --allow-dirty to override (the manifest then says DIRTY).
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import io
import shutil
import subprocess
import sys
import tarfile
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
VEHICLES = ROOT / "vehicles"


def git(*args: str) -> str:
    return subprocess.run(["git", *args], cwd=ROOT, check=True, capture_output=True, text=True).stdout.strip()


def version(cmd: list[str]) -> str:
    try:
        return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout.strip().splitlines()[0]
    except (OSError, subprocess.CalledProcessError, IndexError):
        return "not installed"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def available() -> list[str]:
    return sorted(p.parent.name for p in VEHICLES.glob("*/export.toml"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("vehicle", nargs="?", help="vehicle folder name under vehicles/")
    ap.add_argument("--out", type=Path, default=ROOT / "export", help="where to write the bundle (default: export/)")
    ap.add_argument("--no-build", action="store_true", help="skip building; bundle source, params and docs only")
    ap.add_argument("--allow-dirty", action="store_true", help="export even with uncommitted changes")
    ap.add_argument("--list", action="store_true", help="list vehicles that can be exported")
    a = ap.parse_args()

    if a.list or not a.vehicle:
        print("Vehicles with an export.toml:", ", ".join(available()) or "none")
        return 0 if a.list else 2
    spec_path = VEHICLES / a.vehicle / "export.toml"
    if not spec_path.exists():
        print(f"No {spec_path.relative_to(ROOT)}. Exportable: {', '.join(available())}", file=sys.stderr)
        return 2
    spec = tomllib.loads(spec_path.read_text())

    dirty = bool(git("status", "--porcelain", "--untracked-files=no"))
    if dirty and not a.allow_dirty:
        print("Uncommitted changes: commit them first (or pass --allow-dirty).", file=sys.stderr)
        return 1
    commit = git("rev-parse", "HEAD")
    short = commit[:8] + ("-dirty" if dirty else "")
    stamp = dt.datetime.now().strftime("%Y-%m-%d_%H%M")
    name = f"{a.vehicle}_{stamp}_{short}"
    out = (a.out / name).resolve()
    if out.exists():
        shutil.rmtree(out)
    for sub in ("params", "docs", "bin", "source"):
        (out / sub).mkdir(parents=True)

    # Source at the commit. git archive takes committed files only, so build outputs and secrets stay out.
    archive = subprocess.run(["git", "archive", "--format=tar", "HEAD", *spec["source"]], cwd=ROOT, check=True,
                             capture_output=True).stdout
    with tarfile.open(fileobj=io.BytesIO(archive)) as t:
        t.extractall(out / "source", filter="data")

    def copy(rel: str, dest: Path) -> None:
        src = ROOT / rel
        if not src.exists():
            raise SystemExit(f"{spec_path.relative_to(ROOT)} lists {rel}, which does not exist")
        if src.is_dir():
            shutil.copytree(src, dest / src.name, ignore=shutil.ignore_patterns(".git", "target", "__pycache__", ".pio"))
        else:
            shutil.copy2(src, dest / src.name)

    for rel in spec.get("params", []) + spec.get("param_dirs", []):
        copy(rel, out / "params")
    for rel in spec.get("docs", []):
        dest = out / "docs" / rel.replace("/", "__")
        shutil.copy2(ROOT / rel, dest)

    builds = []
    notes: list[str] = []
    if not a.no_build:
        for b in spec.get("build", []):
            print(f"== {b['name']}: {' '.join(b['run'])}")
            subprocess.run(b["run"], cwd=ROOT / b["cwd"], check=True)
            for rel in b["outputs"]:
                src = ROOT / rel
                shutil.copy2(src, out / "bin" / src.name)
                if b.get("hex"):
                    hexfile = out / "bin" / (src.name + ".hex")
                    tool = shutil.which("rust-objcopy") or shutil.which("llvm-objcopy")
                    if tool:
                        subprocess.run([tool, "-O", "ihex", str(src), str(hexfile)], check=True)
                    else:
                        notes.append(f"No .hex for {src.name}: install `cargo install cargo-binutils` and "
                                     "`rustup component add llvm-tools`, or convert the ELF in bin/ by hand.")
                        print("   (no rust-objcopy: ELF copied, .hex skipped)")
            builds.append(b)

    files = sorted(p for p in out.rglob("*") if p.is_file())
    lines = [
        f"# {spec.get('title', a.vehicle)}: export bundle",
        "",
        f"- Commit: `{commit}`{' (DIRTY: uncommitted changes were present)' if dirty else ''}",
        f"- Branch: `{git('rev-parse', '--abbrev-ref', 'HEAD')}`",
        f"- Exported: {dt.datetime.now().isoformat(timespec='seconds')}",
        f"- Built: {'no (--no-build)' if a.no_build else 'yes'}",
        f"- rustc: {version(['rustc', '--version'])}",
        f"- cargo: {version(['cargo', '--version'])}",
        f"- python: {sys.version.split()[0]}",
        "",
        "To rebuild exactly this: `git checkout " + commit + "`, then run the commands below.",
        "",
        "## Builds",
        "",
    ]
    lines += [f"- {b['name']}: `{' '.join(b['run'])}` in `{b['cwd']}`" for b in builds] or ["- none"]
    if notes:
        lines += ["", "## Notes", ""] + [f"- {n}" for n in notes]
    lines += ["", "## Files", "", "| SHA-256 | File |", "|---|---|"]
    lines += [f"| `{sha256(p)[:16]}` | `{p.relative_to(out)}` |" for p in files if p.parent != out / "source"
              and "source" not in p.relative_to(out).parts]
    lines += ["", f"Plus {sum(1 for p in files if 'source' in p.relative_to(out).parts)} source files under `source/`."]
    (out / "MANIFEST.md").write_text("\n".join(lines) + "\n")

    tgz = out.with_suffix(".tar.gz")
    with tarfile.open(tgz, "w:gz") as t:
        t.add(out, arcname=name)
    print(f"\nBundle: {out}\nArchive: {tgz}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
