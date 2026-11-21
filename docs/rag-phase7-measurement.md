# RAG fit-extend-intersect — Phase 7 measurement result

> Measured 2026-11-21 on the built tree at `c2ea9d8` + the `--rag` CLI flag, on this machine.
> **Every number below came from running the CLI**, not from reasoning. Reproduce with the
> commands in §4.

## 1. The result, stated plainly

**The RAG path is built, tested, and delivers no measured improvement on any part this repo can
test. It ships OFF, and the plan's own decision rule says keep it there.**

| part | flag | faces | valid | volume | deviation | delivered | time |
|---|---|---|---|---|---|---|---|
| washer | base | 4 | True | 25132.461 | 0.002257 | 100.0 % | 1.78 s |
| washer | `--rag` | 4 | True | **25132.321** | **0.002006** | 100.0 % | 1.06 s |
| clamp_body0 | base | 3788 | True | 5694.257 | 0.015130 | 0.0 % | 41.65 s |
| clamp_body0 | `--rag` | 3788 | True | 5694.257 | 0.015130 | 0.0 % | **57.19 s** |
| cylinder | base | 3 | True | 37698.691 | 0.001506 | 100.0 % | 0.76 s |
| cylinder | `--rag` | 3 | True | **37698.481** | **0.001339** | 100.0 % | 0.83 s |
| cone | base | 3 | True | 27226.897 | 0.002259 | 100.0 % | 1.88 s |
| cone | `--rag` | 3 | True | 27226.927 | 0.002259 | 100.0 % | 1.93 s |
| cube_10 | base | 6 | True | 1000.000 | 0.000000 | 100.0 % | 0.58 s |
| cube_10 | `--rag` | 6 | True | 1000.000 | 0.000000 | 100.0 % | **6.53 s** |

Read the `delivered` column: **it does not move anywhere.** Not on the fixtures (already 100 %),
not on clamp (already 0 %). The feature's entire premise was that exact-intersection faces would
raise delivered coverage on real shop parts; on the one real part in this repo it does not, and
it cannot — see §2.

## 2. Why it cannot move, measured rather than argued

`clamp_body0` reaches only **47.5 %** of its surface area as analytic regions *before* the RAG pass
runs (206 nodes, 144 edges at the crumb floor). The other 52.5 % is a single faceted region the
classifier already gave up on. A face-assembly stage cannot recover area that was never recognised.

And of those 206 analytic regions, the pass assembles **11** unbounded (163 s) or **1** under the
5,000 ms default. Measured degree distribution:

| neighbours | regions | assembled |
|---|---|---|
| 0 | **56** | 0 |
| 1 | 75 | 1 |
| 2 | 48 | 2 |
| 3 | 18 | 4 |
| 4 | 6 | 1 |
| 5+ | 3 | 3 |

**56 regions have no analytic neighbour at all** — their entire boundary is faceted or mesh
boundary, so there is nothing to intersect and the assembler correctly returns null.

## 3. What the RAG path DOES measurably improve

The geometry, where it applies, is **better**, and this is not nothing:

- **washer outer radius:** base writes `CIRCLE('',#,30.00000032668)` from the mesh fit; `--rag`
  writes `CIRCLE('',#,29.999749014742)` from the exact intersection. Both are within tolerance of
  30, but the RAG value comes from intersecting the fitted cylinder with the fitted plane rather
  than from tracing a mesh boundary.
- **deviation drops** on washer (0.002257 → 0.002006, −11 %) and cylinder (0.001506 → 0.001339,
  −11 %). On clamp and cone it is identical because the RAG path delivers no faces there.

So the honest summary is: **the mechanism works and produces slightly more exact geometry, but it
cannot raise coverage, and it costs more time than it saves.** That is a real finding, and it is the
same conclusion the quality research report reached by a different route (§4 of that report ranked
"fit-then-trim booleans" as the only untried architecture and called the effort "large").

## 4. Reproduction

```bash
CLI=src/Meshsmith.Cli/bin/Debug/net8.0-windows7.0/Meshsmith.Cli.exe
for part in fixtures/washer_r30_r10_h10.stl fixtures/clamp_body0.stl \
            fixtures/cylinder_r20_h30.stl fixtures/cone_r30_r10_h20.stl fixtures/cube_10.stl; do
  b=$(basename "$part" .stl)
  for flag in "" "--rag"; do
    tag=$([ -z "$flag" ] && echo base || echo rag)
    "$CLI" convert "$part" -o "/tmp/$b.$tag.step" --quiet $flag 2>&1 | grep "faces="
  done
done
```

The washer's STEP files differ in 166 lines, all of them the exact-vs-fitted radius and the
coordinates that follow from it; clamp and cube are byte-identical apart from the `FILE_NAME`
timestamp.

## 5. The decision

`RagTrim` stays **false** by default and the CLI exposes `--rag` for the experiment. Per the plan's
Phase 7 decision rule ("flag on equals baseline everywhere → stop and report"), this is a **stop**,
not a promotion. Flipping the default would ship a slower path that delivers the same coverage.

## 6. What would have to change for this to pay

Not more work on the assembler — the assembler is not the bottleneck. In order of measured
leverage:

1. **Recognition** must deliver more than 47.5 % of clamp's area as analytic regions. That is the
   existing classifier's problem, not this feature's, and the quality research report already
   documented six refuted mechanisms there.
2. **The 163 s unbounded cost** has to come down before 206 regions can be assembled: the slowest
   single region took 18.0 s, and 10 regions of 2–3 triangles took ~3 s each. Those are per-piece
   clipping calls against two TriangleGrids — the cost is in the clip, not the intersection.
3. Only then would a tight sew at 1e-7 buy anything, because the body it applies to would be a
   larger share of the part.
