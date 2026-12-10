#!/usr/bin/env python3
"""Convert every STL in a folder and print a markdown table of what happened.

    python tools/corpus-run.py "C:/path/to/models"                 # uses the Debug CLI
    python tools/corpus-run.py "C:/path/to/models" --cli path.exe  # or a published build

A model that kills the kernel still produces a row: the exit code is the access
violation (3221225477) and the result column is empty. That is the point - a
corpus run has to survive the crashes it is looking for.
"""
import argparse
import pathlib
import subprocess
import sys
import tempfile
import time

DEFAULT_CLI = ("src/Meshsmith.Cli/bin/Debug/net8.0-windows7.0/Meshsmith.Cli.exe")
SUPPORTED_EXTS = {".stl", ".obj", ".ply", ".glb", ".gltf", ".fbx"}


def run(cli: pathlib.Path, mesh: pathlib.Path, out_dir: pathlib.Path, timeout: int,
        mode: str | None = None, extra_args: list[str] | None = None):
    target = out_dir / (mesh.stem.replace(" ", "_") + ".step")
    started = time.time()
    row = {"file": mesh.name, "mb": mesh.stat().st_size / 1048576}
    cmd = [str(cli), "convert", str(mesh), "-o", str(target)]
    if mode:
        cmd.extend(["--mode", mode])
    if extra_args:
        cmd.extend(extra_args)
    try:
        # The CLI writes Windows console text: a Turkish character in a model name comes back as
        # cp1254 (0xfa = 'u' with a circumflex), not UTF-8. Decode leniently or one model kills the
        # whole corpus run with a UnicodeDecodeError instead of producing its row.
        proc = subprocess.run(cmd,
                              capture_output=True, text=True, encoding="utf-8",
                              errors="replace", timeout=timeout)
        row["secs"] = time.time() - started
        row["rc"] = proc.returncode
        lines = [l for l in proc.stdout.splitlines() if l.startswith("faces=")]
        row["result"] = lines[-1] if lines else ""
        row["warn"] = [l[6:] for l in proc.stdout.splitlines() if l.startswith("warn: ")]
        detail = [l[len("artifactDetail="):] for l in proc.stdout.splitlines() if l.startswith("artifactDetail=")]
        row["artifact_detail"] = detail[0] if detail else ""
        row["step_mb"] = target.stat().st_size / 1048576 if target.exists() else 0
    except subprocess.TimeoutExpired:
        row.update(secs=timeout, rc="TIMEOUT", result="", warn=[], step_mb=0)
    return row


def fields(result: str):
    pairs = {}
    for token in result.split():
        if "=" in token:
            key, _, value = token.partition("=")
            pairs[key] = value
    return pairs


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--cli", default=DEFAULT_CLI)
    ap.add_argument("--timeout", type=int, default=900)
    ap.add_argument("--mode", choices=["prismatic", "freeform", "auto"], default=None)
    ap.add_argument("--out", default=None, help="where the STEP files go (default: a temp dir)")
    ap.add_argument("--extra", nargs=argparse.REMAINDER, default=[],
                    help="extra flags forwarded verbatim to Meshsmith.Cli convert")
    args = ap.parse_args()

    cli = pathlib.Path(args.cli).resolve()
    if not cli.exists():
        print(f"no such CLI: {cli}", file=sys.stderr)
        return 2

    folder = pathlib.Path(args.folder)
    meshes = sorted(p for p in folder.iterdir()
                    if p.is_file() and p.suffix.lower() in SUPPORTED_EXTS)
    if not meshes:
        print(f"no supported mesh files in {folder}", file=sys.stderr)
        return 2

    out_dir = pathlib.Path(args.out) if args.out else pathlib.Path(tempfile.mkdtemp(prefix="corpus-"))
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"| file | in MB | s | faces | solids | valid | artifact | volume | faceted | STEP MB | exit |")
    print(f"|---|---|---|---|---|---|---|---|---|---|---|")
    failures = 0
    for mesh in meshes:
        row = run(cli, mesh, out_dir, args.timeout, mode=args.mode, extra_args=args.extra)
        f = fields(row["result"])
        if row["rc"] != 0:
            failures += 1
        print(f"| {row['file']} | {row['mb']:.2f} | {row['secs']:.1f} | {f.get('faces', '-')} | "
              f"{f.get('solids', '-')} | {f.get('valid', '-')} | {f.get('artifact', '-')} | "
              f"{f.get('volume', '-')} | {f.get('faceted', '-')} | {row['step_mb']:.2f} | {row['rc']} |")
        if row.get("artifact_detail"):
            print(f"|   ↳ | | | | | | | | | | {row['artifact_detail']} |")
        for warning in row["warn"][:3]:
            print(f"|   ↳ | | | | | | | | | {warning} |")
    print(f"\n{len(meshes)} models, {failures} not converted to a valid solid.")
    print(f"STEP files: {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
