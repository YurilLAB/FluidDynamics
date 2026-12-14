"""Draws docs/images/quality_gap.svg from docs/quality_baseline.json (workstation tool).

    python tools/quality_chart.py [baseline.json] [out.svg]

Each bar is measured / target on a log scale, so 1x means "meets the target". Targets are the
proposed acceptance values from docs/QUALITY.md (sources in docs/research/).
"""
import json
import math
import pathlib
import sys

from bench_chart import GRID, INK, MUTED, svg

ROOT = pathlib.Path(__file__).resolve().parent.parent
FEET, HANDS, PHYS = "#2f6fdd", "#e8833a", "#c2410c"


def rows(r):
    flat_jolt = 3.0 * r["feet_flat_pelvis_acc_max"]
    return [
        (FEET, "Planted foot slides (walk)", r["feet_flat_skate_p95_cm_s"], 1.0, "cm/s"),
        (FEET, "Planted foot hovers (walk)", r["feet_flat_gap_p95_cm"], 0.5, "cm"),
        (FEET, "Foot sinks into a stair", r["feet_stairs_up_sink_max_cm"], 1.0, "cm"),
        (FEET, "Body jolts on each stair", r["feet_stairs_up_pelvis_acc_max"], flat_jolt, "m/s²"),
        (HANDS, "Palm misses its grip point", r["hand_rail_40mm_horizontal_palm_error_mm"], 2.0, "mm"),
        (HANDS, "Fingers sink into the handle", r["hand_bar_60mm_vertical_finger_penetration_max_mm"], 2.0, "mm"),
        (HANDS, "Wrist bent past its limit", r["hand_rail_40mm_horizontal_wrist_bend_max_deg"], 75.0, "°"),
        (HANDS, "Thumb does not oppose", r["hand_bar_30mm_vertical_thumb_index_separation_deg"], 90.0, "° min"),
        (PHYS, "Ragdoll knee bends backwards", r["ragdoll_collapse_knee_hyperextension_max_deg"], 5.0, "°"),
        (PHYS, "Ragdoll elbow bends sideways", r["ragdoll_collapse_elbow_sideways_max_deg"], 5.0, "°"),
        (PHYS, "Pop as the ragdoll takes over", r["ragdoll_pop_at_limp_deg_per_frame"], 15.0, "°/frame"),
        (PHYS, "Snaps upright (no get-up)", r["ragdoll_recovery_peak_spin_deg_s"], 720.0, "°/s"),
    ]


def chart(data):
    w, left, top, bar_h, gap = 780, 230, 100, 20, 9
    hi = 2.0  # log10(100x)
    x_of = lambda ratio: left + (w - left - 130) * max(0.0, math.log10(max(ratio, 1.0))) / hi
    h = top + len(data) * (bar_h + gap) + 40
    body = ""
    for t in (1, 10, 100):
        x = x_of(t)
        body += (f"<line x1='{x:.1f}' x2='{x:.1f}' y1='{top - 8}' y2='{h - 30}' stroke='{GRID}'/>"
                 f"<text x='{x:.1f}' y='{h - 14}' font-size='11' text-anchor='middle' fill='{MUTED}'>{t}x</text>")
    body += f"<text x='{x_of(1) + 4:.1f}' y='{top - 12}' font-size='11' fill='{INK}'>target</text>"
    for i, (colour, label, measured, target, unit) in enumerate(data):
        y = top + i * (bar_h + gap)
        at_least = unit.endswith(" min")  # target is a minimum: the shortfall is target / measured
        ratio = target / measured if at_least else measured / target
        x1 = x_of(ratio)
        u = unit.replace(" min", "")
        sep = "" if u.startswith("\u00b0") else " "
        num = lambda v: f"{v:,.0f}" if v >= 100 else f"{v:.3g}"
        note = (f"{ratio:.1f}x  (is {num(measured)}{sep}{u}, needs at least {num(target)}{sep}{u})" if at_least else
                f"{ratio:.0f}x  ({num(measured)}{sep}{u} vs {num(target)}{sep}{u})")
        body += (f"<text x='{left - 10}' y='{y + 15}' font-size='13' text-anchor='end' fill='{INK}'>{label}</text>"
                 f"<rect x='{left}' y='{y}' width='{max(x1 - left, 2):.1f}' height='{bar_h}' rx='3' fill='{colour}'/>"
                 f"<text x='{x1 + 6:.1f}' y='{y + 15}' font-size='11' fill='{MUTED}'>{note}</text>")
    legend = [(FEET, "feet"), (HANDS, "hands"), (PHYS, "physical animation")]
    for j, (colour, name) in enumerate(legend):
        x = 20 + j * 80
        body += (f"<rect x='{x}' y='62' width='12' height='12' rx='2' fill='{colour}'/>"
                 f"<text x='{x + 17}' y='73' font-size='12' fill='{INK}'>{name}</text>")
    return svg(w, h, body, "Distance from the AAA target (measured, log scale)",
               "Every bar right of 1x misses its target by that factor. Baseline from bench/fd_quality.")


def main():
    src = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "docs" / "quality_baseline.json"
    out = pathlib.Path(sys.argv[2]) if len(sys.argv) > 2 else ROOT / "docs" / "images" / "quality_gap.svg"
    out.write_text(chart(rows(json.loads(src.read_text(encoding="utf-8-sig")))), encoding="utf-8")
    print(f"wrote {out.name}")


if __name__ == "__main__":
    main()
