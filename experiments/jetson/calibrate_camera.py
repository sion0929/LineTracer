"""카메라 캘리브레이션 도구.

`intrinsics` 서브커맨드는 640x480 체커보드 사진 여러 장에서 OpenCV로 렌즈 내부 파라미터를
구한다. 체커보드의 안쪽 코너(예: 9x6)를 찾고 `cornerSubPix`로 정밀화한 뒤 `calibrateCamera`를
돌려 초점거리, 주점, 왜곡 계수를 얻는다. 사용 가능한 사진이 8장보다 적으면 실패한다.

`mount` 서브커맨드는 바닥에 평평하게 놓인 체커보드 한 장으로 카메라의 장착 위치와 자세를
구한다. 첫 안쪽 코너가 차축 전방 `board-x`, 좌측 `board-y`에 있고 보드의 행(row)은 로봇의
x축(전방), 열(column)은 +y(좌측) 방향을 따라 놓였다고 가정한다. `intrinsics`로 얻은 내부
파라미터와 `solvePnP`를 써서
차축 기준 카메라 전방 오프셋(`cam_x`), 바닥 위 높이(`cam_h`), 카메라 피치(`pitch`, 위쪽이
양수)를 계산하고, 참고용으로 yaw/roll을 출력한다. 입력 calib.yaml의 기존 키는 그대로 둔다.

YAML 키의 의미: `fx`는 초점거리(픽셀, fy도 같은 값으로 쓴다), `cx`/`cy`는 주점(픽셀),
`dist`는 OpenCV 왜곡 계수 k1, k2, p1, p2, k3, `cam_h`는 바닥에서 본 카메라 높이(m),
`cam_x`는 차축에서 전방으로 떨어진 거리(m), `pitch`는 카메라가 위를 보는 각도(rad, 위가 +),
`rms`/`n_images`는 내부 파라미터 보정의 재투영 오차와 사용한 사진 수이다.
"""
import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

IMAGE_SIZE = (640, 480)
IMAGE_SUFFIXES = {'.bmp', '.jpeg', '.jpg', '.png', '.tif', '.tiff'}


def parse_board(text):
    parts = str(text).lower().replace('×', 'x').split('x')
    if len(parts) != 2:
        raise ValueError(f'board must look like 9x6: {text!r}')
    cols, rows = int(parts[0]), int(parts[1])
    if cols < 2 or rows < 2:
        raise ValueError(f'board needs at least 2x2 inner corners: {text!r}')
    return cols, rows


def board_points(board, square, board_x=0.0, board_y=0.0):
    """Inner corner (row, col) -> robot frame (x forward, y left, z up). Rows run along +x."""
    cols, rows = board
    return np.array([(board_x + r * square, board_y + c * square, 0.0)
                     for r in range(rows) for c in range(cols)], np.float32)


def find_corners(gray, board):
    cols, rows = board
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCorners(gray, (cols, rows), flags=flags)
    if not ok:
        # older OpenCV (4.6 on the Jetson / ros:jazzy) misses strongly foreshortened floor
        # boards with the classic detector; the sector-based one finds them
        ok, corners = cv2.findChessboardCornersSB(gray, (cols, rows), flags=cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            return None
        return corners.reshape(-1, 2)          # already sub-pixel accurate
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    # A board seen low on the floor can be only a few pixels per row; a large window
    # jumps to the neighbouring corner, so keep it small.
    corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
    return corners.reshape(-1, 2)


def load_calib(path):
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f)
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise ValueError(f'{path}: expected a YAML mapping')
    return data


def save_calib(path, data):
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False, default_flow_style=False)


def calibrate_intrinsics(images_dir, board, square, out):
    paths = sorted(p for p in Path(images_dir).iterdir()
                   if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)
    objp = board_points(board, square)
    objpoints, imgpoints = [], []
    for path in paths:
        img = cv2.imread(str(path))
        if img is None:
            continue
        if (img.shape[1], img.shape[0]) != IMAGE_SIZE:
            img = cv2.resize(img, IMAGE_SIZE)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners = find_corners(gray, board)
        if corners is None:
            continue
        objpoints.append(objp)
        imgpoints.append(corners)
    if len(objpoints) < 8:
        raise ValueError(f'only {len(objpoints)} usable images in {images_dir} '
                         f'(at least 8 required)')
    rms, matrix, dist, _, _ = cv2.calibrateCamera(
        objpoints, imgpoints, IMAGE_SIZE, None, None)
    data = {
        'fx': float((matrix[0, 0] + matrix[1, 1]) / 2.0),
        'cx': float(matrix[0, 2]),
        'cy': float(matrix[1, 2]),
        'dist': [float(v) for v in np.ravel(dist)[:5]],
        'rms': float(rms),
        'n_images': len(objpoints),
    }
    save_calib(out, data)
    return data


def estimate_mount(image, calib, board, square, board_x, board_y):
    gray = image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if (gray.shape[1], gray.shape[0]) != IMAGE_SIZE:
        gray = cv2.resize(gray, IMAGE_SIZE)
    corners = find_corners(gray, board)
    if corners is None:
        raise ValueError('checkerboard not found in the image')
    fx = float(calib['fx'])
    cx = float(calib['cx'])
    cy = float(calib['cy'])
    matrix = np.array([[fx, 0.0, cx], [0.0, fx, cy], [0.0, 0.0, 1.0]], np.float64)
    dist = calib.get('dist')
    dist = np.asarray(dist, dtype=np.float64).reshape(-1) if dist else None
    objp = board_points(board, square, board_x, board_y)
    ok, rvec, tvec = cv2.solvePnP(objp, corners, matrix, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError('solvePnP failed')
    try:
        rvec, tvec = cv2.solvePnPRefineLM(objp, corners, matrix, dist, rvec, tvec)
    except cv2.error:
        pass
    rotation, _ = cv2.Rodrigues(rvec)
    center = (-rotation.T @ tvec).reshape(-1)
    axis = rotation.T @ np.array([0.0, 0.0, 1.0])
    pitch = math.asin(float(np.clip(axis[2], -1.0, 1.0)))
    yaw = math.atan2(float(axis[1]), float(axis[0]))
    camera_x = rotation.T @ np.array([1.0, 0.0, 0.0])
    roll = math.atan2(float(camera_x[2]), math.hypot(float(camera_x[0]),
                                                    float(camera_x[1])))
    projected, _ = cv2.projectPoints(objp, rvec, tvec, matrix, dist)
    mount_rms = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - corners) ** 2,
                                             axis=1))))
    return {
        'cam_h': float(center[2]),
        'cam_x': float(center[0]),
        'pitch': float(pitch),
        'yaw': float(yaw),
        'roll': float(roll),
        'mount_rms': mount_rms,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description='Camera calibration for the line follower.')
    sub = parser.add_subparsers(dest='command', required=True)

    p_intr = sub.add_parser('intrinsics', help='checkerboard lens calibration')
    p_intr.add_argument('--images', required=True, help='directory of 640x480 board images')
    p_intr.add_argument('--board', default='9x6', help='inner corners, columns x rows')
    p_intr.add_argument('--square', type=float, default=0.025, help='square size [m]')
    p_intr.add_argument('--out', required=True, help='output calib.yaml')

    p_mount = sub.add_parser('mount', help='camera pose from one board on the floor')
    p_mount.add_argument('--image', required=True, help='one image of the board on the floor')
    p_mount.add_argument('--board', default='9x6', help='inner corners, columns x rows')
    p_mount.add_argument('--square', type=float, default=0.025, help='square size [m]')
    p_mount.add_argument('--board-x', type=float, default=0.40,
                         help='first inner corner forward of the axle [m]')
    p_mount.add_argument('--board-y', type=float, default=0.0,
                         help='first inner corner left of the axle [m]')
    p_mount.add_argument('--calib', required=True, help='input calib.yaml with intrinsics')
    p_mount.add_argument('--out', required=True, help='output calib.yaml')

    args = parser.parse_args(argv)
    try:
        board = parse_board(args.board)
        if args.command == 'intrinsics':
            data = calibrate_intrinsics(args.images, board, args.square, args.out)
            print(f'calibrated from {data["n_images"]} images, rms={data["rms"]:.4f} px '
                  f'-> {args.out}')
        else:
            calib = load_calib(args.calib)
            result = estimate_mount(args.image, calib, board, args.square,
                                    args.board_x, args.board_y)
            calib.update({'cam_h': result['cam_h'], 'cam_x': result['cam_x'],
                          'pitch': result['pitch'], 'mount_rms': result['mount_rms']})
            save_calib(args.out, calib)
            print(f'cam_h={result["cam_h"]:.4f} m  cam_x={result["cam_x"]:.4f} m  '
                  f'pitch={result["pitch"]:.4f} rad  (rms={result["mount_rms"]:.3f} px)')
            print(f'yaw={result["yaw"]:.4f} rad  roll={result["roll"]:.4f} rad')
            print(f'wrote {args.out}')
    except (OSError, ValueError, KeyError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
