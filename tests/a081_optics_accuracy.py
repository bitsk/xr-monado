#!/usr/bin/env python3
# SPDX-License-Identifier: BSL-1.0
"""Evaluate physical panel pixel centres against the selected device's RGB warp."""
import argparse
import json
import math
import subprocess
from pathlib import Path

import numpy as np


def export(samples, model, n, root, shape="uniform"):
    prefix = root / (f"{model}-{n}" + ("-edge" if shape == "edge" and n else ""))
    out = subprocess.check_output([samples, model, str(n), str(prefix), *(["edge"] if shape == "edge" and n else [])], text=True)
    return prefix, json.loads(out)


def data(prefix, suffix, dtype, shape):
    return np.memmap(str(prefix) + suffix, dtype=dtype, mode="r", shape=shape)


def coverage(uv, size):
    # Separable linear footprint for a white rectangular source with an opaque black border.
    nearest = np.minimum(uv, 1 - uv)
    return np.clip(nearest[..., 0] * size[0] + 0.5, 0, 1) * np.clip(nearest[..., 1] * size[1] + 0.5, 0, 1)


def collect(report, method, delta, ref_coverage, sample_coverage):
    for ch, name in enumerate("RGB"):
        k = (name, method)
        if k not in report:
            report[k] = dict(max_px=0., max_visible_px=0., sum_squared_px=0.,
                             errors=np.empty(1832*1920, dtype=np.float64), compared_pixels=0, visible_pixels=0, black_to_nonblack=0,
                             nonblack_to_black=0, max_filter_weight_delta=0.)
        entry = report[k]
        error = delta[..., ch]
        a, b = ref_coverage[..., ch], sample_coverage[..., ch]
        entry["max_px"] = max(entry["max_px"], float(error.max()))
        entry["max_visible_px"] = max(entry["max_visible_px"], float(error.max(where=(a > 0) | (b > 0), initial=0)))
        entry["sum_squared_px"] += float(np.square(error).sum(dtype=float))
        start = entry["compared_pixels"]
        entry["errors"][start:start + error.size] = error.ravel()
        entry["compared_pixels"] += error.size
        entry["visible_pixels"] += int(np.count_nonzero(a > 0))
        entry["black_to_nonblack"] += int(((a == 0) & (b > 0)).sum())
        entry["nonblack_to_black"] += int(((a > 0) & (b == 0)).sum())
        entry["max_filter_weight_delta"] = max(entry["max_filter_weight_delta"], float(np.max(np.abs(a - b))))


def measure(model, samples, directory, variants, edge_variants):
    full, base = export(samples, model, 0, directory)
    lut_dim = base["lut_dim"]
    lut = data(full, ".lut", np.float32, (2, lut_dim, lut_dim, 3, 2))
    exact = data(full, ".exact", np.float32, (2, 1832, 1920, 3, 2))
    prod_cells = math.isqrt(base["vertices"] // 2) - 1
    sizes = [(1552, 1628) if model == "vr700" else (1532, 1604), (1832, 1920), (2564, 2688)]
    findings = []
    grids = {(n, "uniform") for n in variants} | {(n, "edge") for n in [prod_cells, *edge_variants]}
    for n, grid_shape in sorted(grids):
        production = n == prod_cells and grid_shape == "edge"
        prefix, meta = (full, base) if production else export(samples, model, n, directory, grid_shape)
        assert (n + 1)**2 * 2 == meta["vertices"] and meta["stride"] == 32
        vertices = data(prefix, ".vertices", np.float32, (meta["vertices"], 8))
        indices = data(prefix, ".indices", np.int32, (sum(meta["index_counts"]),))
        sx = (np.arange(1920)[None, :] + .5) / 1920
        for eye in range(2):
            offset = meta["index_offsets"][eye]
            strip = indices[offset:offset + meta["index_counts"][eye]].reshape(n, 2 * (n + 1) + 2)
            stats = {size: {} for size in sizes}
            axis = vertices[strip[0, 1:2*(n+1):2], 0].astype(float)*.5+.5
            for y in range(0, 1832, 32):
                sy = (np.arange(y, min(y+32, 1832))[:, None] + .5) / 1832
                # u_device_rotation_right takes a physical target pixel into upright eye coordinates.
                u, v = sy, 1 - sx
                gx, gy = np.searchsorted(axis, u, side="right")-1, np.searchsorted(axis, v, side="right")-1
                # Consecutive stripe entries are top-left, bottom-left, top-right, bottom-right.
                idx = 1 + 2*gx
                strip_vertices = [vertices[strip[gy, idx+i]] for i in range(4)]
                tl, bl, tr, br = strip_vertices
                fx = (2*u-1 - tl[..., 0]) / (tr[..., 0] - tl[..., 0])
                fy = (2*v-1 - tl[..., 1]) / (bl[..., 1] - tl[..., 1])
                f = fx[..., None]; g = fy[..., None]
                mesh_uv = np.where((f + g <= 1), tl[..., 2:] * (1-f-g) + tr[..., 2:] * f + bl[..., 2:] * g,
                                   br[..., 2:] * (f+g-1) + tr[..., 2:] * (1-g) + bl[..., 2:] * (1-f))
                shape = (sy.size, 1920, 3, 2)
                methods = {"mesh_vs_polynomial": mesh_uv.reshape(shape)}
                lx, ly = sx*(lut_dim-1), sy*(lut_dim-1)
                i, j = lx.astype(int), ly.astype(int)
                f, g = (lx-i)[...,None,None], (ly-j)[...,None,None]
                grid = lut[eye]
                lookup = ((1-g)*((1-f)*grid[j,i] + f*grid[j,i+1]) + g*((1-f)*grid[j+1,i] + f*grid[j+1,i+1]))
                ref = exact[eye, y:y+sy.size]
                if production:
                    methods["compute_lut_vs_polynomial"] = lookup
                for size in sizes:
                    truth = coverage(ref, size)
                    for method, value in methods.items():
                        d = (value - ref) * size
                        collect(stats[size], method, np.hypot(d[...,0], d[...,1]), truth, coverage(value, size))
                    if production:
                        value = methods["mesh_vs_polynomial"]
                        d = (value - lookup) * size
                        collect(stats[size], "mesh_vs_compute_lut", np.hypot(d[...,0], d[...,1]),
                                coverage(lookup, size), coverage(value, size))
            for size, report in stats.items():
                for (channel, method), result in report.items():
                    result["p99_px"] = float(np.percentile(result.pop("errors"), 99, overwrite_input=True))
                    result["rms_px"] = math.sqrt(result.pop("sum_squared_px")/result["compared_pixels"])
                    findings.append(dict(model=model, eye=eye, channel=channel, source_size=size, method=method,
                                         cells=n, vertex_count=meta["vertices"], triangles_two_eyes=4*n*n,
                                         grid=grid_shape, is_production_mesh=production, **result))
    return findings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True, help="disk-backed result directory")
    parser.add_argument("--model", choices=["a081", "vr700"], required=True)
    parser.add_argument("--edge-cells", nargs="*", type=int, default=[])
    parser.add_argument("--cells", nargs="*", type=int, default=[])
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    rows = measure(args.model, args.samples.resolve(), args.out, args.cells, args.edge_cells)
    (args.out / f"{args.model}-accuracy.json").write_text(json.dumps(rows, indent=2) + "\n")
    for n in sorted({r["cells"] for r in rows}):
        relevant = [r for r in rows if r["cells"] == n and r["method"] == "mesh_vs_polynomial"]
        print(args.model, n, max(r["max_px"] for r in relevant), max(r["max_visible_px"] for r in relevant), flush=True)
    if max(r["max_px"] for r in rows if r["is_production_mesh"] and r["method"] == "mesh_vs_polynomial") > 0.5:
        raise SystemExit("mesh exceeds the half-source-pixel static optical accuracy budget")


if __name__ == "__main__":
    main()
