#!/usr/bin/env python3
"""
将PCD点云投影为PNG图像（可选BEV俯视图或相机视图）。

用法:
  # BEV俯视图（默认，最直观）
  python3 pcd_to_png.py pcd_xxx.pcd -o pcd_xxx.png

  # 批量转换
  for f in ~/synced_output/前视_FRONT/pcd_*.pcd; do
    python3 pcd_to_png.py "$f" -o "${f%.pcd}.png"
  done
"""

import argparse
import struct
import sys
from pathlib import Path

import cv2
import numpy as np


def read_pcd_ascii(path):
    """读取文本格式PCD文件"""
    points = []
    intensities = []
    x_idx = y_idx = z_idx = i_idx = -1
    in_data = False

    with open(path) as f:
        for line in f:
            line = line.strip()
            if line == "DATA ascii":
                in_data = True
                continue
            if not in_data:
                if line.startswith("FIELDS"):
                    fields = line.split()[1:]
                    for j, name in enumerate(fields):
                        if name == 'x': x_idx = j
                        elif name == 'y': y_idx = j
                        elif name == 'z': z_idx = j
                        elif name == 'intensity': i_idx = j
                continue
            parts = line.split()
            if len(parts) < 3:
                continue
            points.append([float(parts[x_idx]), float(parts[y_idx]),
                          float(parts[z_idx])])
            if i_idx >= 0 and i_idx < len(parts):
                intensities.append(float(parts[i_idx]))

    return np.array(points, dtype=np.float32), np.array(intensities) if intensities else None


def project_to_bev(points, intensities=None, resolution=0.1, size=800):
    """投影到BEV俯视图 (X-Y平面)"""
    img = np.zeros((size, size, 3), dtype=np.uint8)

    if len(points) == 0:
        return img

    # 过滤z轴离群值（地面0m到车辆高3m）
    mask = (points[:, 2] > -2) & (points[:, 2] < 3)
    pts = points[mask]
    if intensities is not None:
        intensities = intensities[mask]

    # X前, Y左 → 图像坐标：u=Y逆向, v=X逆向
    # Centered at (size/2, size*0.8) — top area for forward view
    cx, cy = size // 2, int(size * 0.8)

    xs = -pts[:, 1]  # Y-left → image X-right
    ys = -pts[:, 0]  # X-forward → image Y-up

    u = (xs / resolution + cx).astype(int)
    v = (ys / resolution + cy).astype(int)

    valid = (u >= 0) & (u < size) & (v >= 0) & (v < size)
    u, v = u[valid], v[valid]

    if intensities is not None and len(intensities) > 0:
        colors = np.clip(intensities[valid] * 255, 0, 255).astype(np.uint8)
        img[v, u] = np.stack([colors, 255 - colors, 128 - colors // 2], axis=-1)
    else:
        # 按高度着色：低=蓝，高=红
        zs = pts[valid, 2]
        z_norm = np.clip((zs + 1) / 4, 0, 1)
        r = (z_norm * 255).astype(np.uint8)
        g = (128 - np.abs(z_norm - 0.5) * 255).astype(np.uint8)
        b = ((1 - z_norm) * 255).astype(np.uint8)
        img[v, u] = np.stack([b, g, r], axis=-1)

    # 画坐标轴和原点
    cv2.line(img, (cx, 0), (cx, size - 1), (60, 60, 60), 1)
    cv2.line(img, (0, cy), (size - 1, cy), (60, 60, 60), 1)
    cv2.putText(img, "FRONT", (cx - 25, 15), cv2.FONT_HERSHEY_SIMPLEX,
                0.5, (200, 200, 200), 1)

    return img


def main():
    parser = argparse.ArgumentParser(description="PCD→PNG 点云投影")
    parser.add_argument("pcd", help="PCD文件路径")
    parser.add_argument("-o", "--output", help="输出PNG路径（默认同目录同名.png）")
    parser.add_argument("-r", "--resolution", type=float, default=0.1,
                        help="BEV分辨率 m/pixel (默认0.1)")
    parser.add_argument("-s", "--size", type=int, default=800,
                        help="图像尺寸pixel (默认800)")
    args = parser.parse_args()

    pcd_path = Path(args.pcd)
    if args.output:
        out_path = Path(args.output)
    else:
        out_path = pcd_path.with_suffix(".png")

    points, intensities = read_pcd_ascii(pcd_path)
    print(f"读取 {len(points)} 个点 from {pcd_path}")

    img = project_to_bev(points, intensities, args.resolution, args.size)
    cv2.imwrite(str(out_path), img)
    print(f"已保存 {out_path}")


if __name__ == "__main__":
    main()
