"""월드 SDF 의 충돌 형상에서 Nav2 지도(pgm + yaml)를 바로 만든다 — 시뮬 평가용 '정답 지도'

SLAM 지도는 탐사 경로 · 오도메트리 오차에 따라 매번 조금씩 달라진다. 노이즈 조건별 비교를 하려면 모든 조건이
같은 지도를 써야 하므로, 월드 파일의 상자 · 원기둥 충돌 형상 중 라이다 높이(기본 0.10–0.25 m)를 지나는 것만
격자에 칠한다. (가구 다리처럼 얇은 원기둥도 포함)

  ros2 run langnav_py world_map --world <house.world> --models <models 폴더> --out <maps/house>
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

import numpy as np


def pose_of(e):
    p = e.find("pose")
    return [float(v) for v in p.text.split()] if p is not None and p.text else [0.0] * 6


def compose(base, p):
    """(x, y, z, yaw) 에 자식 pose 를 합침 (롤 · 피치는 이 월드에 없음)"""
    x, y, z, th = base
    return (x + math.cos(th) * p[0] - math.sin(th) * p[1],
            y + math.sin(th) * p[0] + math.cos(th) * p[1],
            z + p[2], th + p[5])


def shapes(model, base, models_dir, out):
    for inc in model.findall("include"):
        uri = inc.findtext("uri", "")
        if uri.startswith("model://"):
            name = uri[len("model://"):]
            sdf = os.path.join(models_dir, name, "model.sdf")
            if os.path.exists(sdf):
                sub = ET.parse(sdf).getroot().find("model")
                shapes(sub, compose(base, pose_of(inc)), models_dir, out)
    for link in model.findall("link"):
        lb = compose(base, pose_of(link))
        for col in link.findall("collision"):
            x, y, z, th = compose(lb, pose_of(col))
            g = col.find("geometry")
            box, cyl = g.find("box"), g.find("cylinder")
            if box is not None:
                sx, sy, sz = (float(v) for v in box.findtext("size").split())
                out.append(("box", x, y, z - sz / 2, z + sz / 2, th, sx, sy))
            elif cyl is not None:
                r, ln = float(cyl.findtext("radius")), float(cyl.findtext("length"))
                out.append(("cyl", x, y, z - ln / 2, z + ln / 2, th, r, r))
    for sub in model.findall("model"):
        shapes(sub, compose(base, pose_of(sub)), models_dir, out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True)
    ap.add_argument("--models", required=True)
    ap.add_argument("--out", required=True, help="확장자 없는 출력 경로")
    ap.add_argument("--res", type=float, default=0.05)
    ap.add_argument("--zmin", type=float, default=0.10)
    ap.add_argument("--zmax", type=float, default=0.25)
    ap.add_argument("--margin", type=float, default=0.5)
    a = ap.parse_args()

    world = ET.parse(a.world).getroot().find("world")
    found = []
    for m in world.findall("model"):
        if m.get("name") in ("ground_plane",):
            continue
        shapes(m, compose((0, 0, 0, 0), pose_of(m)), a.models, found)
    found = [s for s in found if s[3] <= a.zmax and s[4] >= a.zmin]
    if not found:
        raise SystemExit("라이다 높이의 충돌 형상이 없음")

    # 범위: 형상 외곽 + 여유
    xs, ys = [], []
    for kind, x, y, _, _, th, sx, sy in found:
        rr = math.hypot(sx, sy) / 2 if kind == "box" else sx
        xs += [x - rr, x + rr]
        ys += [y - rr, y + rr]
    x0, y0 = min(xs) - a.margin, min(ys) - a.margin
    w = int(math.ceil((max(xs) + a.margin - x0) / a.res))
    h = int(math.ceil((max(ys) + a.margin - y0) / a.res))
    gx, gy = np.meshgrid(x0 + (np.arange(w) + 0.5) * a.res, y0 + (np.arange(h) + 0.5) * a.res)
    occ = np.zeros((h, w), bool)
    for kind, x, y, _, _, th, sx, sy in found:
        dx, dy = gx - x, gy - y
        if kind == "box":
            u = math.cos(th) * dx + math.sin(th) * dy
            v = -math.sin(th) * dx + math.cos(th) * dy
            occ |= (np.abs(u) <= sx / 2 + a.res / 2) & (np.abs(v) <= sy / 2 + a.res / 2)
        else:
            occ |= np.hypot(dx, dy) <= sx + a.res / 2

    img = np.where(occ, 0, 254).astype(np.uint8)[::-1]   # pgm 은 위쪽 행이 +y
    with open(a.out + ".pgm", "wb") as f:
        f.write(f"P5\n# langnav world_map\n{w} {h}\n255\n".encode())
        f.write(img.tobytes())
    with open(a.out + ".yaml", "w") as f:
        f.write(f"image: {os.path.basename(a.out)}.pgm\nmode: trinary\nresolution: {a.res}\n"
                f"origin: [{x0:.3f}, {y0:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    print(f"형상 {len(found)}개 → {w}x{h} 격자, 원점 ({x0:.2f}, {y0:.2f}) → {a.out}.yaml")


if __name__ == "__main__":
    main()
