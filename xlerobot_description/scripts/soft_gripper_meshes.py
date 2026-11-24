#!/usr/bin/env python3
"""Build the XLeRobot soft gripper's meshes for the URDF from XLeRobot's print file and the stock SO-101 jaws

The robot uses XLeRobot's soft gripper: Fin Ray fingers (TPU) instead of the SO-101 fingers. XLeRobot ships them as a
print layout (`hardware/SO101_soft_fin.stl`: gripper body, moving-jaw bracket and one finger, in mm, no assembly
positions), so the fingers are placed from measurements of the real gripper (2026-11-23):
- the fixed finger spans 4.1 → 10.6 cm along the wrist-roll axis from the roll servo's disc face (Fixed_Jaw frame -y,
  origin at the roll joint), width centered on the axis (z = 0); the stock finger spans 3.9 → 10.6 cm, so the fin's tip
  goes at the stock tip (y = -0.1064)
- Fin Ray profile: straight contact face, thick (21.6 mm) base; the contact faces meet when closed, on the plane where
  the stock fingers meet (x = CLOSE_X in the Fixed_Jaw frame, jaw angle CLOSED_Q)
The moving finger is the fixed one turned 180° about the closing line, expressed in the Moving_Jaw frame at CLOSED_Q.
The gripper body itself isn't modeled: the stock jaw meshes are kept without their fingers.

Writes into ../meshes (meters, each in its link's frame, so the URDF needs no offsets):
  Fin_Ray_fixed.stl, Fin_Ray_moving.stl, Fixed_Jaw_body.stl, Moving_Jaw_body.stl
  Fin_Ray_moving_seg0..2.stl: the moving finger cut into FIN_SEGMENTS pieces along its length, for the MuJoCo twin's
    sprung Fin Ray chain (xlerobot_sim/scripts/build_mjcf.py uses moving_fin_chain() for the joint positions)

    python3 scripts/soft_gripper_meshes.py ~/path/to/XLeRobot/hardware/SO101_soft_fin.stl
"""

import math
import struct
import sys
from pathlib import Path

import numpy as np

MESHES = Path(__file__).resolve().parent.parent / "meshes"
TIP_Y = -0.1064          # finger tip along the roll axis (Fixed_Jaw frame), = stock fixed-jaw tip
CLOSE_X = 0.0075         # plane where the fingers meet when closed (Fixed_Jaw frame x), from the stock jaws
CLOSED_Q = -0.37         # jaw angle when closed (twin_bridge gripper_closed)
FIXED_BODY_MAX = 0.039   # keep the stock fixed jaw up to 3.9 cm along the axis (its finger starts there)
MOVING_BODY_MAX = 0.024  # keep the stock moving jaw within 2.4 cm of its hinge (the bracket; the rest is finger)
FIN_SEGMENTS = 3          # moving finger pieces in the twin's sprung chain
# Jaw_L / Jaw_R joint origin in the Fixed_Jaw frame (URDF)
JAW_XYZ, JAW_RPY = np.array([-0.0202, -0.0244, 0.0]), (3.1415854, -0.0000014, 2.9531853)


def load_stl(path: Path) -> np.ndarray:
    data = path.read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        v = [list(map(float, l.split()[1:4])) for l in data.decode(errors="ignore").splitlines() if l.strip().startswith("vertex")]
        return np.array(v).reshape(-1, 3, 3)
    n = struct.unpack("<I", data[80:84])[0]
    rec = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    return np.frombuffer(data[84:84 + n * 50], dtype=rec)["v"].reshape(-1, 3, 3).astype(float)


def save_stl(path: Path, tri: np.ndarray, name: str) -> None:
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tri), dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    rec["n"], rec["v"] = n, tri.reshape(-1, 9)
    path.write_bytes(name.encode().ljust(80, b" ") + struct.pack("<I", len(tri)) + rec.tobytes())


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def moving_fin_chain(tri: np.ndarray, n: int = FIN_SEGMENTS) -> tuple[list[tuple[np.ndarray, np.ndarray]], float]:
    """Cut the moving finger (Moving_Jaw frame) into n pieces along its length.

    Returns [(triangles, pivot)] from base to tip, where pivot is the piece's base end on the flat contact face (z = 0),
    and the hinge axis sign (along the jaw's z) for which a positive angle bends the piece away from a grasped object.
    """
    v = tri.reshape(-1, 3)
    r = np.linalg.norm(v[:, :2], axis=1)                                   # distance from the jaw hinge
    base, tip = v[r < r.min() + 0.004].mean(0), v[r > r.max() - 0.003].mean(0)
    u = (tip - base)[:2]
    length = float(np.linalg.norm(u))
    u /= length
    perp = np.array([-u[1], u[0]])                                         # z x u
    w = (v[:, :2] - base[:2]) @ perp
    s = (v[:, :2] - base[:2]) @ u
    face_sign = 1.0 if w[s > length - 0.004].mean() > w.mean() else -1.0  # the thin tip lies on the flat contact face
    w_face = w.max() if face_sign > 0 else w.min()
    sc = (tri.mean(1)[:, :2] - base[:2]) @ u
    cuts = np.linspace(0.0, length, n + 1)
    pieces = []
    for k in range(n):
        lo = -np.inf if k == 0 else cuts[k]
        hi = np.inf if k == n - 1 else cuts[k + 1]
        pivot = np.r_[base[:2] + cuts[k] * u + w_face * perp, 0.0]
        pieces.append((tri[(sc >= lo) & (sc < hi)], pivot))
    return pieces, face_sign


def main() -> None:
    src = Path(sys.argv[1] if len(sys.argv) > 1 else "SO101_soft_fin.stl").expanduser()
    tri = load_stl(src)
    c = tri.mean(1)
    # The finger is the layout's wedge: X 50.5–117.7 (tip → base), Y 81.8–106 (straight face at Y ≈ 103.5), Z 0–24 (width)
    fin = tri[(c[:, 0] > 50) & (c[:, 1] > 81) & (tri[:, :, 1].max(1) < 107) & (c[:, 2] < 25)]
    v = fin.reshape(-1, 3)
    x0, y_face, z_mid = v[:, 0].min(), v[:, 1].max() - 2.5, (v[:, 2].min() + v[:, 2].max()) / 2  # tip X, contact face Y, mid width
    # Fixed finger in the Fixed_Jaw frame: length along -y (tip at TIP_Y), contact face on the closing plane, thick side +x
    fixed = np.stack([CLOSE_X + 0.0005 + (y_face - v[:, 1]) / 1000, TIP_Y + (v[:, 0] - x0) / 1000, (v[:, 2] - z_mid) / 1000], 1)
    fixed_tri = fixed.reshape(-1, 3, 3)
    # Moving finger: the fixed one turned 180° about the closing line (x = CLOSE_X, z = 0), then into the Moving_Jaw frame
    turned = np.stack([2 * CLOSE_X - fixed[:, 0], fixed[:, 1], -fixed[:, 2]], 1)
    q = CLOSED_Q
    R = rpy_matrix(*JAW_RPY) @ np.array([[math.cos(q), -math.sin(q), 0], [math.sin(q), math.cos(q), 0], [0, 0, 1]])
    moving_tri = ((turned - JAW_XYZ) @ R).reshape(-1, 3, 3)
    # Stock jaws without their fingers
    fj = load_stl(MESHES / "Fixed_Jaw.stl"); fj_body = fj[-fj.mean(1)[:, 1] < FIXED_BODY_MAX]
    mj = load_stl(MESHES / "Moving_Jaw.stl"); mj_body = mj[np.linalg.norm(mj.mean(1)[:, :2], axis=1) < MOVING_BODY_MAX]
    outputs = [("Fin_Ray_fixed", fixed_tri), ("Fin_Ray_moving", moving_tri), ("Fixed_Jaw_body", fj_body), ("Moving_Jaw_body", mj_body)]
    outputs += [(f"Fin_Ray_moving_seg{k}", t) for k, (t, _) in enumerate(moving_fin_chain(moving_tri)[0])]
    for name, t in outputs:
        save_stl(MESHES / f"{name}.stl", t, f"{name} (soft_gripper_meshes.py)")
        p = t.reshape(-1, 3)
        print(f"{name}.stl: {len(t)} triangles, x {p[:,0].min()*100:5.1f}..{p[:,0].max()*100:5.1f} y {p[:,1].min()*100:6.1f}..{p[:,1].max()*100:6.1f} z {p[:,2].min()*100:5.1f}..{p[:,2].max()*100:5.1f} cm")


if __name__ == "__main__":
    main()
