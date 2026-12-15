#!/usr/bin/env python3
"""Reproduce material-separated OBJ and optional LOD in a temporary directory.
Does not overwrite production assets; a mismatch is a review failure.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def lod(src, dst):
    v, f = [], []
    for line in src.read_text().splitlines():
        if line.startswith("v "): v.append(list(map(float, line.split()[1:])))
        elif line.startswith("f "): f.append([int(x)-1 for x in line.split()[1:]])
    v, f = np.array(v), np.array(f)
    cell = min(.003, max(np.ptp(v, axis=0))/45)
    q = np.floor((v-v.min(0))/cell).astype(np.int64)
    _, inv = np.unique(q, axis=0, return_inverse=True)
    out = np.zeros((inv.max()+1,3))
    np.add.at(out, inv, v)
    out /= np.bincount(inv)[:,None]
    ff = inv[f]
    ff = ff[(ff[:,0]!=ff[:,1])&(ff[:,0]!=ff[:,2])&(ff[:,1]!=ff[:,2])]
    _, ix = np.unique(np.sort(ff,axis=1),axis=0,return_index=True)
    ff = ff[np.sort(ix)]
    used, flat = np.unique(ff.ravel(),return_inverse=True)
    with dst.open("w") as o:
        for x in out[used]: o.write("v "+" ".join(format(z,".9g") for z in x)+"\n")
        for x in flat.reshape(-1,3): o.write("f "+" ".join(str(z+1) for z in x)+"\n")

def main(root):
    manifest = json.loads((root/"mjcf/mesh_sources.json").read_text())["source_meshes"]
    count = 0
    with tempfile.TemporaryDirectory(prefix="mfr3duo-mesh-") as tmp:
        tmp = Path(tmp)
        exe = tmp/"convert_materials"
        subprocess.run(["g++","-std=c++17","-O2",str(root/"scripts/convert_materials.cpp"),"-lassimp","-o",str(exe)],check=True)
        for src, spec in manifest.items():
            prefix = tmp/Path(spec["parts"][0]["file"]).stem.rsplit("_",1)[0]
            subprocess.run([str(exe),str(root/src),str(prefix)],check=True,stdout=subprocess.DEVNULL)
            for part in spec["parts"]:
                obj = tmp/Path(part["file"]).name
                if sha(obj)!=part["sha256"]:
                    raise RuntimeError(f"derived mesh differs: {part['file']}")
                count += 1
                if "lod" in part:
                    dst = tmp/Path(part["lod"]["file"]).name
                    lod(obj,dst)
                    if sha(dst)!=part["lod"]["sha256"]:
                        raise RuntimeError(f"LOD differs: {part['lod']['file']}")
                    count += 1
    print(f"PASS: reproduced {count} derived OBJ assets")

if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--package-root",type=Path,default=Path(__file__).resolve().parents[1])
    main(p.parse_args().package_root.resolve())
