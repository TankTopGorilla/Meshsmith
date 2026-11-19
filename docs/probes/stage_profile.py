"""Where does the time actually go, and does better recognition help the numbers?

The question is whether more geometry recognition makes Meshsmith more accurate AND faster.
That is an empirical claim about which stage dominates. The CLI already prints a per-stage
timings line, so this is a parsing exercise, not a debate.

Stratified sample by triangle count so dense parts don't dominate wall-clock.
Prints, per part: hit-rate of each stage as a fraction of total, and the quality fields.
"""
import glob, os, re, struct, subprocess, sys, json, time
import numpy as np

CLI = r"src/Meshsmith.Cli/bin/Release/net8.0-windows7.0/Meshsmith.Cli.exe"
STAGES = ["reading", "decimating", "recognising", "building", "sewing", "writing", "verifying", "validating"]


def tris(p):
    try:
        with open(p, "rb") as f:
            h = f.read(84)
            if len(h) < 84:
                return None
            n = struct.unpack("<I", h[80:84])[0]
            if 84 + n * 50 != os.path.getsize(p):
                return None
            return n
    except OSError:
        return None


def sample(n_per_band=6):
    pats = glob.glob(r"C:/Users/Berke/Desktop/Lastik Solid/**/*.[sS][tT][lL]", recursive=True)
    rows = []
    for p in pats:
        t = tris(p)
        if t:
            rows.append((t, p))
    rows.sort()
    if not rows:
        return []
    cuts = np.array_split(np.array([r[0] for r in rows]), 5)
    picked = []
    # 5 size bands, n_per_band from each, spread across the band
    bands = np.array_split(np.arange(len(rows)), 5)
    for b in bands:
        if len(b) == 0:
            continue
        take = np.linspace(0, len(b) - 1, min(n_per_band, len(b))).astype(int)
        for i in take:
            picked.append(rows[b[i]])
    return picked


def run(path, out):
    t0 = time.time()
    try:
        pr = subprocess.run([CLI, "convert", str(path), "-o", out, "--faces", out + ".json"],
                            capture_output=True, text=True, encoding="utf-8",
                            errors="replace", timeout=300)
    except subprocess.TimeoutExpired:
        return {"rc": "TIMEOUT", "secs": 300.0}
    secs = time.time() - t0
    out_lines = pr.stdout.splitlines()
    row = {"rc": pr.returncode, "secs": secs, "file": os.path.basename(path)}
    for l in out_lines:
        if l.startswith("timings:"):
            row["timings"] = dict((k, float(v.rstrip("s")))
                                  for k, v in re.findall(r"(\w+)=([\d.]+)s", l))
        if l.startswith("faces="):
            row["fields"] = dict(tok.split("=", 1) for tok in l.split() if "=" in tok)
        if l.startswith("warn:"):
            row.setdefault("warns", []).append(l[6:])
    return row


def main():
    picked = sample()
    print(f"sample: {len(picked)} parts across 5 size bands\n", file=sys.stderr)
    outdir = os.environ.get("TMPDIR", ".") + "/corpusprobe"
    os.makedirs(outdir, exist_ok=True)
    results = []
    for n, p in picked:
        r = run(p, os.path.join(outdir, "o.step"))
        r["tris"] = n
        results.append(r)
        f = r.get("fields", {})
        tm = r.get("timings", {})
        tot = tm.get("total", r["secs"])
        recog = tm.get("recognising", 0)
        print(f'{n:8d} tris  total={tot:8.2f}s  recog={recog:6.2f}s '
              f'({recog/max(tot,1e-9)*100:5.1f}%)  sewing={tm.get("sewing",0):7.2f}s  '
              f'valid={f.get("valid","-"):5s} cov={f.get("coverage","-"):>6s} '
              f'faceted={f.get("faceted","-"):>7s} {r.get("rc")}')
    json.dump(results, open(os.path.join(outdir, "results.json"), "w"), indent=1)

    ok = [r for r in results if r.get("rc") == 0]
    print(f"\n=== {len(ok)}/{len(results)} converted ===")
    if not ok:
        return
    for stage in STAGES:
        vals = [r["timings"].get(stage, 0) for r in ok if "timings" in r]
        tots = [r["timings"].get("total", 1) for r in ok if "timings" in r]
        if not vals or sum(vals) == 0:
            continue
        share = [v / max(t, 1e-9) for v, t in zip(vals, tots)]
        print(f'{stage:12s} median_share={np.median(share)*100:5.1f}%  '
              f'p90_share={np.percentile(share,90)*100:5.1f}%  max_s={max(vals):8.2f}')
    tots = [r["timings"].get("total", 0) for r in ok if "timings" in r]
    print(f'\ntotal time: median={np.median(tots):.2f}s p90={np.percentile(tots,90):.2f}s max={max(tots):.2f}s')


if __name__ == "__main__":
    main()
