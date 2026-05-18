#!/usr/bin/env python3
"""
将6路相机图像拼接为360度全景图。

两种模式:
  A) 几何拼接 (--method geo) — 基于标定好的相机FOV和朝向，精确无畸变拼接
  B) 特征拼接 (--method stitch) — 使用OpenCV特征匹配自动拼接

用法:
  # 拼接6路RGB相机图像
  python3 panorama_360.py ~/synced_output --type cam --ts 40_000000596

  # 拼接6路语义分割图像
  python3 panorama_360.py ~/synced_output --type seg --ts 40_000000596

  # 直接指定6张图
  python3 panorama_360.py --images FRONT.png FRONT_LEFT.png ... BACK_RIGHT.png
"""

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

# 相机配置：yaw角度（正=右转）、水平FOV度
# 来源：carla_sensor_kit_description/config/sensor_kit_calibration.yaml
DIR_ORDER = ["FRONT", "FRONT_LEFT", "FRONT_RIGHT", "BACK_LEFT", "BACK_RIGHT", "BACK"]
DIR_NAME_MAP = {
    "FRONT":       ("前视_FRONT",       0.0, 70.0),
    "FRONT_LEFT":  ("左前_FRONT_LEFT",  -55.0, 70.0),
    "FRONT_RIGHT": ("右前_FRONT_RIGHT",  55.0, 70.0),
    "BACK":        ("后视_BACK",       180.0, 110.0),
    "BACK_LEFT":   ("左后_BACK_LEFT",  -110.0, 70.0),
    "BACK_RIGHT":  ("右后_BACK_RIGHT",  110.0, 70.0),
}


def load_images_by_ts(base_dir, img_type, ts_str):
    """根据时间戳加载6路图像"""
    images = {}
    for direction, (dir_name, yaw, fov) in DIR_NAME_MAP.items():
        folder = Path(base_dir) / dir_name
        if img_type == "cam":
            path = folder / f"cam_{ts_str}.png"
        elif img_type == "seg":
            path = folder / f"seg_{ts_str}.png"
        else:
            path = folder / f"{img_type}_{ts_str}.png"
        if not path.exists():
            print(f"警告: 缺失 {path}")
            continue
        img = cv2.imread(str(path))
        if img is not None:
            images[direction] = img
    return images


def geometric_panorama(images, panorama_height=900):
    """
    基于已知相机朝向和FOV进行几何拼接。
    每张图水平FOV覆盖范围 = [yaw - fov/2, yaw + fov/2]。
    将各相机图像投射到360°全景画布上。
    """
    # 排序：按yaw从小到大（-110, -55, 0, 55, 110, 180）
    ordered = sorted(DIR_NAME_MAP.items(), key=lambda x: x[1][1])

    # 全景宽度 = 6倍原始图像宽度（基于1600px原始宽度）
    if images:
        sample_img = next(iter(images.values()))
        orig_w = sample_img.shape[1]
    else:
        orig_w = 1600
    pano_w = 6 * orig_w
    pano_h = panorama_height
    pixels_per_deg = pano_w / 360.0

    panorama = np.zeros((pano_h, pano_w, 3), dtype=np.uint8)

    for direction, (dir_name, yaw_deg, fov_deg) in ordered:
        if direction not in images:
            continue

        img = images[direction]
        h, w = img.shape[:2]

        # 缩放到统一高度
        if h != pano_h:
            scale = pano_h / h
            new_w = int(w * scale)
            img = cv2.resize(img, (new_w, pano_h))

        # yaw=0 → 全景中心 (180°). 全景坐标: 0°=左, 360°=右
        # 相机yaw映射到全景x坐标: pano_x = (yaw + 180) % 360 → 0~360
        # 相机覆盖范围: [yaw - fov/2, yaw + fov/2]
        center_deg = (yaw_deg + 180) % 360
        half_fov = fov_deg / 2

        # 图像宽度对应的视场角（缩放后）
        img_half_fov = half_fov * (img.shape[1] / w) if w > 0 else half_fov

        x_start = int((center_deg - img_half_fov) * pixels_per_deg) % pano_w
        x_end = int((center_deg + img_half_fov) * pixels_per_deg) % pano_w
        if x_end <= x_start:
            x_end += pano_w

        # Resize image to match the target width
        target_w = x_end - x_start
        if target_w > 0:
            resized = cv2.resize(img, (target_w, pano_h))
            # 直接写入（x_start/x_end已在0~pano_w+范围内）
            if x_end <= pano_w:
                panorama[:, x_start:x_end] = resized
            else:
                # 边界缠绕
                first_w = pano_w - x_start
                panorama[:, x_start:pano_w] = resized[:, :first_w]
                panorama[:, 0:x_end - pano_w] = resized[:, first_w:]

    # 标注方向
    for direction, (dir_name, yaw_deg, fov_deg) in ordered:
        cx = int(((yaw_deg + 180) % 360) * pixels_per_deg) % pano_w
        if 0 <= cx < pano_w:
            cv2.putText(panorama, direction.replace("_", " "),
                       (cx - 40, 25), cv2.FONT_HERSHEY_SIMPLEX,
                       0.5, (0, 255, 255), 1)

    return panorama


def stitch_panorama(images_dict):
    """使用OpenCV特征匹配拼接（适用于重叠区域丰富的场景）"""
    imgs = list(images_dict.values())
    if len(imgs) < 2:
        return imgs[0] if imgs else None

    stitcher = cv2.Stitcher.create(cv2.Stitcher_PANORAMA)
    status, pano = stitcher.stitch(imgs)
    if status != cv2.Stitcher_OK:
        # 回退到扫描模式
        stitcher = cv2.Stitcher.create(cv2.Stitcher_SCANS)
        status, pano = stitcher.stitch(imgs)
    if status != cv2.Stitcher_OK:
        print(f"OpenCV拼接失败 (status={status})，回退到几何拼接")
        return geometric_panorama(images_dict)
    return pano


def main():
    parser = argparse.ArgumentParser(description="6路相机360度全景拼接")
    parser.add_argument("base_dir", nargs="?", default=None,
                        help="synced_output目录路径（--ts模式）")
    parser.add_argument("--type", default="cam",
                        choices=["cam", "seg"], help="图像类型: cam或seg")
    parser.add_argument("--ts", default=None, help="时间戳，如 40_000000596")
    parser.add_argument("--method", default="geo",
                        choices=["geo", "stitch", "both"],
                        help="拼接方法: geo=几何拼接, stitch=特征拼接, both=两者")
    parser.add_argument("--images", nargs=6, default=None,
                        help="6张图像路径（按FRONT/FRONT_LEFT/.../BACK_RIGHT顺序）")
    parser.add_argument("--height", type=int, default=900,
                        help="全景图高度 (默认900)")
    parser.add_argument("-o", "--output", default=None,
                        help="输出路径（默认同目录panorama_*.png）")
    args = parser.parse_args()

    # 加载图像
    if args.images:
        images = {}
        for direction, path in zip(DIR_ORDER, args.images):
            img = cv2.imread(path)
            if img is not None:
                images[direction] = img
    elif args.base_dir and args.ts:
        images = load_images_by_ts(args.base_dir, args.type, args.ts)
    else:
        print("错误: 请指定 --images 或 base_dir + --ts")
        sys.exit(1)

    print(f"已加载 {len(images)}/6 路图像")

    if args.method == "geo" or args.method == "both":
        pano_geo = geometric_panorama(images, args.height)
        out_geo = args.output or f"panorama_360_{args.type}_{args.ts}_geo.png"
        cv2.imwrite(out_geo, pano_geo)
        print(f"几何拼接已保存: {out_geo} ({pano_geo.shape[1]}x{pano_geo.shape[0]})")

    if args.method == "stitch" or args.method == "both":
        pano_stitch = stitch_panorama(images)
        if pano_stitch is not None:
            out_stitch = args.output or f"panorama_360_{args.type}_{args.ts}_stitch.png"
            cv2.imwrite(out_stitch, pano_stitch)
            print(f"特征拼接已保存: {out_stitch} ({pano_stitch.shape[1]}x{pano_stitch.shape[0]})")


if __name__ == "__main__":
    main()
