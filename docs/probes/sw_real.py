"""Real CAD verdict, using the RIGHT reader for what SW actually creates.

Measured: a faceted STEP opens as a SolidWorks ASSEMBLY holding one imported
component ('<file>.step-1'), so analyze_model refuses it with WRONG_DOCUMENT_TYPE.
analyze_assembly is the correct probe."""
import sys, json, os, time
sys.path.insert(0, r"C:/Users/Berke/AppData/Local/hermes/profiles/self-rewarding/skills/mcp/solidpilot-mcp/scripts")
from rest_call import Client, errcode

DIR = r"C:/Users/Berke/AppData/Local/hermes/profiles/self-rewarding/cache/scratch/mesh/tess"
name = sys.argv[1]
p = os.path.join(DIR, name).replace("\\", "/")
c = Client(timeout=400)

t0 = time.time()
b = c.call("open_document", {"file_path": p})
dt = round(time.time() - t0, 1)
if b.get("status") != "COMPLETED":
    print(json.dumps(dict(file=name, open_s=dt, status=b.get("status"), err=str(errcode(b))[:180])))
    sys.exit(0)

doc_type = (b.get("cadState") or {}).get("documentType")
tool = "analyze_assembly" if doc_type == "ASSEMBLY" else "analyze_model"
t1 = time.time()
a = c.call(tool, {})
print(f"docType={doc_type} tool={tool} {round(time.time()-t1,1)}s", flush=True)
print(json.dumps(a)[:1500], flush=True)
# keep the source of truth: what did the importer produce?
st = c.call("verify_state", {})
feats = (st.get("cadState") or {}).get("features") or []
print("features:", json.dumps(feats)[:400], flush=True)
c.call("close_document", {"save": False})
print("closed", flush=True)
