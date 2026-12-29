import sys, os, json, cadquery as cq
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import parts_spec as S
from spec_cq import part
OUT = sys.argv[1]; os.makedirs(OUT + "/step", exist_ok=True); os.makedirs(OUT + "/glb", exist_ok=True)
info = {}
for key, title, fn in S.CATALOG:
    P = part(key)
    real = cq.Assembly(name=key); full = cq.Assembly(name=key + "_with_keepout")
    for nm, w, c in P:
        col = cq.Color(*c)
        if not nm.startswith("KEEPOUT_"):
            real.add(w, name=nm, color=col)
        full.add(w, name=nm, color=col)
    real.save(f"{OUT}/step/{key}.step", exportType="STEP")
    full.save(f"{OUT}/step/{key}_with_keepout.step", exportType="STEP")
    full.save(f"{OUT}/glb/{key}.glb", exportType="GLTF", tolerance=0.05, angularTolerance=0.2)
    bbs = [w.val().BoundingBox() for nm, w, c in P if not nm.startswith(("KEEPOUT_", "MARK_"))]
    info[key] = [round(v, 2) for v in (min(b.xmin for b in bbs), max(b.xmax for b in bbs), min(b.ymin for b in bbs), max(b.ymax for b in bbs), min(b.zmin for b in bbs), max(b.zmax for b in bbs))]
    print(key, len(P), info[key], flush=True)
json.dump(info, open(OUT + "/bbox.json", "w"), indent=1)
