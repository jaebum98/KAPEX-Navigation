"""Project a PCD point cloud onto the KAPEX L8 occupancy grid."""

import argparse
import math
from pathlib import Path

import numpy as np
import open3d as o3d
import yaml


RESOLUTION = 0.05
WIDTH, HEIGHT = 2048, 2048
ORIGIN_X, ORIGIN_Y = -51.2, -51.2


def write_map(prefix, pixels):
    pgm_path = prefix.with_name(f"{prefix.name}.pgm")
    yaml_path = prefix.with_name(f"{prefix.name}.yaml")
    metadata = {
        "image": pgm_path.name,
        "mode": "trinary",
        "resolution": RESOLUTION,
        "origin": [ORIGIN_X, ORIGIN_Y, 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
    }
    yaml_data = yaml.safe_dump(metadata, sort_keys=False)
    header = f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii")
    prefix.parent.mkdir(parents=True, exist_ok=True)

    created_files = []
    try:
        with pgm_path.open("xb") as pgm_file:
            created_files.append(pgm_path)
            pgm_file.write(header)
            pgm_file.write(pixels.tobytes())
        with yaml_path.open("x", encoding="utf-8") as yaml_file:
            created_files.append(yaml_path)
            yaml_file.write(yaml_data)
    except (OSError, KeyboardInterrupt):
        for path in created_files:
            path.unlink(missing_ok=True)
        raise

    return pgm_path, yaml_path


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("pcd_file", type=Path, help="input PCD file")
    parser.add_argument("output_prefix", type=Path, help="output path without .pgm or .yaml")
    parser.add_argument("--floor-z", type=float, default=0.0, help="floor Z coordinate (m)")
    parser.add_argument("--floor-tolerance", type=float, default=0.05, help="floor Z tolerance (m)")
    parser.add_argument("--obstacle-min-height", type=float, default=0.20, help="minimum height above floor (m)")
    parser.add_argument("--obstacle-max-height", type=float, default=0.60, help="maximum height above floor (m)")
    args = parser.parse_args()

    heights = (args.floor_z, args.floor_tolerance, args.obstacle_min_height, args.obstacle_max_height)
    if not all(map(math.isfinite, heights)):
        parser.error("floor and obstacle heights must be finite")
    if args.floor_tolerance < 0 or not 0 <= args.obstacle_min_height <= args.obstacle_max_height:
        parser.error("use a nonnegative floor tolerance and 0 <= obstacle minimum <= obstacle maximum")

    pcd_path = args.pcd_file.expanduser()
    prefix = args.output_prefix.expanduser()
    if not prefix.name:
        parser.error("output_prefix must include a file name")
    if not pcd_path.is_file():
        raise SystemExit(f"PCD 파일을 찾을 수 없습니다: {pcd_path}")

    cloud = o3d.io.read_point_cloud(str(pcd_path))
    points = np.asarray(cloud.points)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) == 0:
        raise SystemExit("PCD에 유효한 XYZ 좌표가 없습니다.")

    grid_xy = (points[:, :2] - [ORIGIN_X, ORIGIN_Y]) / RESOLUTION
    inside = ((grid_xy >= 0) & (grid_xy < [WIDTH, HEIGHT])).all(axis=1)
    col, grid_y = np.floor(grid_xy[inside]).astype(np.int64).T
    row = HEIGHT - 1 - grid_y
    above_floor = points[inside, 2] - args.floor_z
    floor = np.abs(above_floor) <= args.floor_tolerance
    obstacle = (above_floor >= args.obstacle_min_height) & (above_floor <= args.obstacle_max_height)
    if not (floor.any() or obstacle.any()):
        raise SystemExit("격자 범위와 Z 높이 조건에 맞는 점이 없습니다.")

    pixels = np.full((HEIGHT, WIDTH), 205, dtype=np.uint8)
    pixels[row[floor], col[floor]] = 255
    pixels[row[obstacle], col[obstacle]] = 0

    try:
        pgm_path, yaml_path = write_map(prefix, pixels)
    except FileExistsError as error:
        raise SystemExit(f"출력 파일이 이미 있습니다: {error.filename}") from None
    except OSError as error:
        raise SystemExit(f"출력 파일을 저장할 수 없습니다: {error}") from None

    print(pgm_path)
    print(yaml_path)
    print(f"격자 안의 점: {inside.sum():,}/{len(points):,}")
    print(
        f"셀 수 | 자유: {(pixels == 255).sum():,}, "
        f"점유: {(pixels == 0).sum():,}, 미관측: {(pixels == 205).sum():,}"
    )


if __name__ == "__main__":
    main()
