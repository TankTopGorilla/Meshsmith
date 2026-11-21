#!/usr/bin/env python3
"""PASS 2 of the corpus sweep: delivered_coverage from the real CLI, base vs --rag.

Pass 1 measured the recognition ceiling. This measures what actually reaches the STEP file,
because `coverage` (recognised) and `delivered_coverage` (written) can disagree completely - the
quality report's clamp_body0 reads 57.9% recognised and 0.0% delivered.

Reads paths from a file (one per line) so the sample can be stratified by pass-1 results rather
than taken blindly.

    python tools/rag-sweep-pass2.py <paths.txt> <out.csv> [--rag] [--timeout 300]
"""
import argparse
import csv
import pathlib
import subprocess
import sys
import time

CLI = "src/Meshsmith.Cli/bin/Debug/net8.0-windows7.0/Meshsmith.Cli.exe"


def parse(line: str) -> dict:
    out = {}
    for token in line.split():
        if "=" in token:
            k, _, v = token.partition("=")
            out[k] = v
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("paths")
    ap.add_argument("out")
    ap.add_argument("--rag", action="store_true")
    ap.add_argument("--timeout", type=int, default=300)
    ap.add_argument("--cli", default=CLI)
    a = ap.parse_args()

    root = pathlib.Path.cwd()
    cli = root / a.cli
    if not cli.exists():
        print(f"no CLI at {cli}", file=sys.stderr)
        return 2

    paths = [line.strip() for line in open(a.paths, encoding="utf-8") if line.strip()]
    tmp = pathlib.Path(a.out).with_suffix(".stepdir")
    tmp.mkdir(exist_ok=True)

    rows = []
    for i, p in enumerate(paths, 1):
        target = tmp / f"p{i}.step"
        started = time.time()
        rec = {"path": p, "rag": int(a.rag)}
        try:
            cmd = [str(cli), "convert", p, "-o", str(target), "--quiet"]
            if a.rag:
                cmd.append("--rag")
            # lenient decode: a Turkish character in a filename arrives as cp1254, and one bad
            # name must not kill the whole sweep (the repo's own corpus-run.py learned this).
            proc = subprocess.run(cmd, capture_output=True, text=True,
                                  encoding="utf-8", errors="replace", timeout=a.timeout)
            rec["rc"] = proc.returncode
            lines = [l for l in proc.stdout.splitlines() if l.startswith("faces=")]
            fields = parse(lines[-1]) if lines else {}
            rec["faces"] = fields.get("faces", "")
            rec["delivered"] = fields.get("delivered", "").rstrip("%")
            rec["coverage"] = fields.get("coverage", "").rstrip("%")
            rec["valid"] = fields.get("valid", "")
            rec["kind_note"] = "faceted_fallback" if fields.get("faceted", "") == fields.get("triangles", "") else ""
            rec["secs"] = round(time.time() - started, 2)
        except subprocess.TimeoutExpired:
            rec.update(rc="TIMEOUT", secs=a.timeout)
        except Exception as exc:                     # noqa: BLE001 - one bad part is one row
            rec.update(rc=f"ERR:{type(exc).__name__}", secs=round(time.time() - started, 2))
        rows.append(rec)
        print(f"  {i}/{len(paths)}  rc={rec.get('rc')} cov={rec.get('coverage')} "
              f"del={rec.get('delivered')} {rec.get('secs')}s", file=sys.stderr)

    with open(a.out, "w", newline="", encoding="utf-8") as fh:
        # A FIXED schema. Taking fieldnames from rows[0] crashes when that row happens to be a
        # TIMEOUT or an error, which carry fewer keys than a converted part - measured: the first
        # run died in writerows with "fields not in fieldnames: coverage, faces, ...".
        fieldnames = ["path", "rag", "rc", "faces", "delivered", "coverage", "valid",
                      "kind_note", "secs"]
        w = csv.DictWriter(fh, fieldnames=fieldnames, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(f"wrote {a.out} ({len(rows)} rows)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
