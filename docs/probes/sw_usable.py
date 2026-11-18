"""Is a seeded-tessellated import actually USABLE in SolidWorks, or only openable?

The two questions that matter:
  1. does the imported component contain geometry at all (children count / body count)?
  2. can SW re-export it, i.e. did it become real BRep or stay a graphics body?
A body count of 0 means 'opened' but 'empty', which would not be a solution.
"""
import sys, json, os, time
sys.path.insert(0, r"C:/Users/Berke/AppData/Local/hermes/profiles/self-rewarding/skills/mcp/solidpilot-mcp/scripts")
from rest_call import Client

DIR = r"C:/Users/Berke/AppData/Local/hermes/profiles/self-rewarding/cache/scratch/mesh/tess"
OUT = r"C:/Users/Berke/AppData/Local/hermes/profiles/self-rewarding/cache/scratch/mesh/tess/resave"
os.makedirs(OUT, exist_ok=True)
c = Client(timeout=600)

for name in sys.argv[1:]:
    p = os.path.join(DIR, name).replace("\\", "/")
    print("==", name, flush=True)
    b = c.call("open_document", {"file_path": p})
    st = b.get("status")
    if st != "COMPLETED":
        print("  open FAILED", json.dumps(b)[:200], flush=True)
        continue
    print("  open OK", (b.get("cadState") or {}).get("documentType"), flush=True)
    comp = c.call("analyze_assembly", {})
    print("  assembly:", json.dumps(comp)[:600], flush=True)
    # ask SW to convert the imported graphics body into a solid via export round trip
    tgt = os.path.join(OUT, os.path.splitext(name)[0] + "_resaved.step").replace("\\", "/")
    t0 = time.time()
    ex = c.call("export_document", {"format": "STEP", "file_path": tgt})
    print(f"  export {round(time.time()-t0,1)}s:", json.dumps(ex)[:300], flush=True)
    if os.path.exists(tgt):
        print(f"  resaved size={os.path.getsize(tgt)/1024:.0f} KB", flush=True)
        txt = open(tgt, encoding="utf-8", errors="replace").read()
        for tok in ("TRIANGULATED_FACE", "ADVANCED_FACE", "MANIFOLD_SOLID_BREP", "FACETED_BREP",
                    "SHELL_BASED_SURFACE_MODEL", "TESSELLATED_SOLID", "TESSELLATED_SHELL"):
            if tok in txt:
                print(f"    {tok}={txt.count(tok)}", flush=True)
    c.call("close_document", {"save": False})
