"""Turns docs/bench_results.json into SVG charts under docs/images (workstation tool).

    python tools/bench_chart.py [results.json] [out_dir]

No third-party packages: the SVG is written by hand.
"""
import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
INK, MUTED, GRID = "#1f2328", "#59636e", "#d8dee4"
A, B = "#2f6fdd", "#e8833a"  # primary / comparison series
FONT = "font-family='Segoe UI, Helvetica, Arial, sans-serif'"


def svg(width, height, body, title, subtitle):
    return (f"<svg xmlns='http://www.w3.org/2000/svg' width='{width}' height='{height}' viewBox='0 0 {width} {height}' {FONT}>"
            f"<rect width='100%' height='100%' fill='white'/>"
            f"<text x='20' y='30' font-size='17' font-weight='600' fill='{INK}'>{title}</text>"
            f"<text x='20' y='50' font-size='12' fill='{MUTED}'>{subtitle}</text>{body}</svg>")


def hbars(rows, unit, title, subtitle, colour=A):
    """rows: [(label, value)]"""
    w, left, top, bar_h, gap = 760, 190, 70, 22, 10
    vmax = max(v for _, v in rows) * 1.15
    h = top + len(rows) * (bar_h + gap) + 30
    body = ""
    for i, (label, v) in enumerate(rows):
        y = top + i * (bar_h + gap)
        bw = (w - left - 90) * v / vmax
        body += (f"<text x='{left - 10}' y='{y + 16}' font-size='13' text-anchor='end' fill='{INK}'>{label}</text>"
                 f"<rect x='{left}' y='{y}' width='{bw:.1f}' height='{bar_h}' rx='3' fill='{colour}'/>"
                 f"<text x='{left + bw + 6:.1f}' y='{y + 16}' font-size='12' fill='{MUTED}'>{v:.2f} {unit}</text>")
    return svg(w, h, body, title, subtitle)


def grouped(categories, series, unit, title, subtitle, log=False):
    """series: [(name, colour, [values])] -> vertical grouped bars."""
    import math
    w, h, left, bottom, top = 760, 360, 70, 300, 75
    n, k = len(categories), len(series)
    vals = [v for _, _, vs in series for v in vs]
    f = (lambda v: math.log10(max(v, 1e-9))) if log else (lambda v: v)
    lo = math.floor(f(min(vals))) if log else 0.0
    hi = math.ceil(f(max(vals))) if log else max(vals) * 1.15
    scale = lambda v: bottom - (f(v) - lo) / (hi - lo) * (bottom - top)
    body = ""
    ticks = range(int(lo), int(hi) + 1) if log else [hi * t / 4 for t in range(5)]
    for t in ticks:
        v = 10 ** t if log else t
        y = scale(v)
        body += (f"<line x1='{left}' x2='{w - 20}' y1='{y:.1f}' y2='{y:.1f}' stroke='{GRID}'/>"
                 f"<text x='{left - 8}' y='{y + 4:.1f}' font-size='11' text-anchor='end' fill='{MUTED}'>{v:g}</text>")
    group_w = (w - left - 30) / n
    bar_w = group_w * 0.7 / k
    for i, c in enumerate(categories):
        gx = left + i * group_w + group_w * 0.15
        for j, (_, colour, vs) in enumerate(series):
            y = scale(vs[i])
            body += f"<rect x='{gx + j * bar_w:.1f}' y='{y:.1f}' width='{bar_w - 2:.1f}' height='{bottom - y:.1f}' rx='2' fill='{colour}'/>"
        body += f"<text x='{gx + group_w * 0.35:.1f}' y='{bottom + 18}' font-size='12' text-anchor='middle' fill='{INK}'>{c}</text>"
    for j, (name, colour, _) in enumerate(series):
        x = w - 220 + j * 110
        body += (f"<rect x='{x}' y='60' width='12' height='12' rx='2' fill='{colour}'/>"
                 f"<text x='{x + 18}' y='71' font-size='12' fill='{INK}'>{name}</text>")
    body += f"<text x='16' y='{(top + bottom) / 2}' font-size='11' fill='{MUTED}' transform='rotate(-90 16 {(top + bottom) / 2})'>{unit}</text>"
    return svg(w, h + 10, body, title, subtitle)


def main():
    src = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "docs" / "bench_results.json"
    out = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / "docs" / "images"
    out.mkdir(parents=True, exist_ok=True)
    r = json.loads(src.read_text(encoding="utf-8-sig"))

    stages = [("animation (layers)", "frame_anim_us"), ("local -> model", "frame_fk_us"), ("lean", "frame_lean_us"),
              ("balance", "frame_balance_us"), ("foot placement", "frame_foot_placement_us"), ("IK rig", "frame_ik_rig_us"),
              ("aim", "frame_aim_us"), ("physics (ragdoll)", "frame_physics_us")]
    rows = [(label, r[key]) for label, key in stages if key in r]
    (out / "bench_frame_cost.svg").write_text(encoding="utf-8", data=hbars(
        rows, "µs", f"One character, every system on: {r.get('frame_total_us', 0):.1f} µs per frame",
        f"= {r.get('frame_total_us', 0) / 16666.7 * 100:.2f}% of a 60 Hz frame on one core; mean over a 3000-frame run"))

    ns = [n for n in (1, 16, 64, 256, 1024) if f"crowd_{n}_serial_ms" in r]
    (out / "bench_crowd.svg").write_text(encoding="utf-8", data=grouped(
        [str(n) for n in ns],
        [("1 thread", B, [r[f"crowd_{n}_serial_ms"] for n in ns]),
         (f"{int(r.get('crowd_worker_threads', 0)) + 1} threads", A, [r[f"crowd_{n}_parallel_ms"] for n in ns])],
        "ms per frame (log scale)", "Crowd scaling: ms per frame by number of characters",
        "Same results bit-for-bit on 1 or many threads (checked every run). Lower is better.", log=True))

    dists = ["0.20", "0.40", "0.60", "0.80", "0.90", "0.97"]
    (out / "bench_ik_convergence.svg").write_text(encoding="utf-8", data=grouped(
        dists,
        [("FABRIK", A, [r[f"ik_fabrik_iterations_at_{d}"] for d in dists]),
         ("CCD", B, [r[f"ik_ccd_iterations_at_{d}"] for d in dists])],
        "iterations to reach 1 mm", "IK convergence: 8-segment chain",
        "x axis: target distance as a fraction of the chain's full length. Lower is better.", log=True))

    mm = sorted(int(k.split("_")[1]) for k in r if k.startswith("mm_") and k.endswith("_simd_us"))
    (out / "bench_simd.svg").write_text(encoding="utf-8", data=grouped(
        ["pose blend"] + [f"MM {n} fr" for n in mm],
        [("SIMD (SSE2)", A, [r["blend_simd_ns_per_pose"] / 1000.0] + [r[f"mm_{n}_simd_us"] for n in mm]),
         ("scalar", B, [r["blend_scalar_ns_per_pose"] / 1000.0] + [r[f"mm_{n}_scalar_us"] for n in mm])],
        "µs (log scale)", "SIMD vs scalar: pose blending and motion-matching search",
        "Pose blend: one 50-bone pose. MM: one search over a database of N frames. Lower is better.", log=True))
    print("wrote", ", ".join(p.name for p in sorted(out.glob("bench_*.svg"))))


if __name__ == "__main__":
    main()
