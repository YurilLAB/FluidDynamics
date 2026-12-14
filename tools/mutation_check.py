"""Negative control for the test suite (workstation tool, not shipped).

Injects one known defect at a time into the framework, rebuilds the tests and requires the
suite to FAIL. A mutation that still passes means a gap in the tests. Every file is restored
afterwards, whatever happens.

    python tools/mutation_check.py <cmake-build-dir> [--runtime-path <dir with compiler DLLs>]
"""
import argparse
import os
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

MUTATIONS = [
    ("quaternion product sign", "include/fd/core/math.hpp",
     "  return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,",
     "  return {a.w * b.x + a.x * b.w + a.y * b.z + a.z * b.y,"),
    ("two-bone knee bend direction", "src/ik/two_bone.cpp",
     "const Quat r1 = from_axis_angle(axis0, ba_bc_1 - ba_bc_0);",
     "const Quat r1 = from_axis_angle(axis0, ba_bc_0 - ba_bc_1);"),
    ("attachment grip not inverted", "src/attach/attachment.cpp",
     "n.world = pw * n.params.offset * inverse(n.params.grip);",
     "n.world = pw * n.params.offset * n.params.grip;"),
    ("SIMD blend hemisphere test", "src/anim/blend.cpp",
     "qb = simd::flip_sign_if(qb, simd::first(simd::dot4(qa, qb)) < 0.0f);",
     "qb = simd::flip_sign_if(qb, simd::first(simd::dot4(qa, qb)) > 0.0f);"),
    ("XPBD correction direction", "src/physics/ragdoll.cpp",
     "  a.x += n * (wa * dl);",
     "  a.x -= n * (wa * dl);"),
    ("pelvis follows highest foot", "src/procedural/foot_placement.cpp",
     "pelvis_goal = std::min(pelvis_goal, goal);",
     "pelvis_goal = std::max(pelvis_goal, goal);"),
    ("spring integration", "include/fd/procedural/spring.hpp",
     "  x = eydt * (j0 + j1 * dt) + goal;",
     "  x = eydt * (j0 - j1 * dt) + goal;"),
    ("motion search keeps worst", "src/motion/motion_matching.cpp",
     "    if (c < best.cost) best = {f, c};\n  }\n  return best;",
     "    if (c > best.cost || f == 0) best = {f, c};\n  }\n  return best;"),
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("build_dir")
    ap.add_argument("--runtime-path", default="")
    args = ap.parse_args()
    env = dict(os.environ)
    if args.runtime_path:
        env["PATH"] = args.runtime_path + os.pathsep + env.get("PATH", "")
    exe = pathlib.Path(args.build_dir) / "tests" / ("fd_tests.exe" if os.name == "nt" else "fd_tests")
    survivors = 0
    for name, rel, old, new in MUTATIONS:
        path = ROOT / rel
        original = path.read_bytes()
        text = original.decode("utf-8")
        if text.count(old) != 1:
            print(f"[skip] {name}: pattern not found exactly once in {rel}")
            survivors += 1
            continue
        try:
            path.write_bytes(text.replace(old, new).encode("utf-8"))
            build = subprocess.run(["cmake", "--build", args.build_dir, "--target", "fd_tests"],
                                   capture_output=True, text=True, timeout=900)
            if build.returncode != 0:
                print(f"[killed: build fails] {name}")
                continue
            run = subprocess.run([str(exe)], capture_output=True, text=True, timeout=600, env=env)
            last = run.stdout.strip().splitlines()[-1] if run.stdout.strip() else "(no output)"
            if run.returncode != 0:
                print(f"[killed] {name}: {last}")
            else:
                print(f"[SURVIVED] {name}: {last}")
                survivors += 1
        finally:
            path.write_bytes(original)
    subprocess.run(["cmake", "--build", args.build_dir, "--target", "fd_tests"], capture_output=True, timeout=900)
    print(f"{len(MUTATIONS) - survivors}/{len(MUTATIONS)} mutations detected")
    return 1 if survivors else 0


if __name__ == "__main__":
    sys.exit(main())
