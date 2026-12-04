#!/usr/bin/env python3
# SPDX-License-Identifier: BSL-1.0
"""Read back the production compute and graphics shaders for both optical profiles."""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path
import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--program", required=True,type=Path)
    parser.add_argument("--shaders", required=True,type=Path)
    parser.add_argument("--samples", required=True,type=Path)
    parser.add_argument("--out", required=True,type=Path)
    args = parser.parse_args()
    output = args.out; output.mkdir(parents=True,exist_ok=True)
    shaders = [args.shaders / n for n in ("distortion.comp.spv","mesh.vert.spv","mesh.frag.spv")]
    results = []
    for model in ("vr700","a081"):
        matched = (1552,1628) if model == "vr700" else (1532,1604)
        for sw,sh in (matched,(1832,1920),(2564,2688)):
            for fixture in ("full","atlas"):
                for pose in ("static","rolling"):
                    prefix = output / f"{model}-{sw}-{fixture}-{pose}"
                    text = subprocess.check_output([args.program.resolve(),*shaders,args.samples / f"{model}-0",prefix,
                        str(sw),str(sh),fixture,pose], text=True,stderr=subprocess.STDOUT)
                    (prefix.with_suffix(".log")).write_text(text)
                    if "validation_errors=0 validation_warnings=0" not in text: raise RuntimeError(text)
                    files=[Path(str(prefix)+f"-{kind}.rgba") for kind in ("compute","mesh")]
                    a,b=[np.memmap(path,dtype=np.uint8,mode="r",shape=(2,1832,1920,4)) for path in files]
                    row=dict(model=model,source_size=[sw,sh],fixture=fixture,pose=pose,compute_rgba_sha256=sha(files[0]),
                             mesh_rgba_sha256=sha(files[1]),validation_errors=0,validation_warnings=0,eyes=[])
                    for eye in range(2):
                        delta=np.abs(a[eye,...,:3].astype(np.int16)-b[eye,...,:3])
                        e=dict(eye=eye,max_u8=delta.max(axis=(0,1)).tolist(),
                               mean_abs_u8=delta.mean(axis=(0,1)).tolist(),
                               p99_u8=np.percentile(delta,99,axis=(0,1)).tolist(),
                               changed_pixels=int(np.count_nonzero(np.any(delta!=0,axis=2))),
                               compared_pixels=1832*1920)
                        if not np.all(b[eye,:,:,3]==255) or not np.any(b[eye,:,:,:3]):
                            raise RuntimeError("opaque, nonblack mesh output required")
                        if fixture=="atlas":
                            active,forbidden=(0,2) if eye==0 else (2,0)
                            e["mesh_neighbor_channel_pixels"]=int(np.count_nonzero(b[eye,:,:,forbidden]))
                            e["compute_neighbor_channel_pixels"]=int(np.count_nonzero(a[eye,:,:,forbidden]))
                            v=b[eye,:,:,active]
                            e["mesh_filtered_border_pixels"]=int(np.count_nonzero((v>0)&(v<255)))
                            e["mesh_fully_black_pixels"]=int(np.count_nonzero(v==0))
                            if e["mesh_neighbor_channel_pixels"] or not e["mesh_filtered_border_pixels"] or not e["mesh_fully_black_pixels"]:
                                raise RuntimeError("mesh sampled the adjacent eye or failed to filter its black edge")
                        row["eyes"].append(e)
                    results.append(row)
    summary=dict(program_sha256=sha(args.program),shaders={p.name:sha(p) for p in shaders},
                 modes={"static":"same pose at scanout start and end","rolling":"2 degree yaw difference between scanout poses"},
                 fixture={"full":"Independent RGB spatial frequencies in each native/oversampled eye image.",
                          "atlas":"Adjacent solid red and blue rectangles occupy one two-eye texture; hardware readback counts forbidden neighboring channels."},
                 comparison="RGBA8 differences are expected between the 128-square bilinear compute LUT and the triangle mesh. Coordinate error against the device polynomial is measured separately.",
                 runs=results)
    (output/"gpu-readback.json").write_text(json.dumps(summary,indent=2)+"\n")
if __name__=="__main__":
    main()
