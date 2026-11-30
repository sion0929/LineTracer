"""카메라 캘리브레이션 도구.

`intrinsics` 서브커맨드는 640x480 체커보드 사진 여러 장에서 OpenCV로 렌즈 내부 파라미터를
구한다. 체커보드의 안쪽 코너(예: 9x6)를 찾고 `cornerSubPix`로 정밀화한 뒤 `calibrateCamera`를
돌려 초점거리, 주점, 왜곡 계수를 얻는다. 사용 가능한 사진이 8장보다 적으면 실패한다.

`mount` 서브커맨드는 바닥에 평평하게 놓인 체커보드 한 장으로 카메라의 장착 위치와 자세를
구한다. 첫 안쪽 코너가 차축 전방 `board-x`, 좌측 `board-y`에 있고 보드의 행(row)은 로봇의
x축(전방), 열(column)은 +y(좌측) 방향을 따라 놓였다고 가정한다. `intrinsics`로 얻은 내부
파라미터와 `solvePnP`를 써서
차축 기준 카메라 전방 오프셋(`cam_x`), 바닥 위 높이(`cam_h`), 카메라 피치와 roll을 계산한다.
저장하는 `pitch`는 **몸체 기준**이다: 바닥 기준으로 잰 피치에서 촬영 순간의 몸체 피치
(`--body-pitch-deg`, `/imu`에서 읽은 값)를 뺀다. 노드는 주행 중 IMU 몸체 피치에 이 값을 더해 카메라
피치를 얻는다. `roll`도 저장하고(0.3°를 넘으면 경고), yaw는 참고용으로만 출력한다. 입력 calib.yaml의
기존 키는 그대로 둔다.

`selfcal` 서브커맨드는 정답 없이 주행 로그만으로 카메라 피치를 보정한다. 인지 로그
(`LF_PERCEPTION_LOG`로 남긴 폴더)의 BEV 선 마스크를 후보 피치 보정값마다 다시 투영해 odom 지도에
쌓고, 같은 선이 같은 칸에 가장 많이 겹치는 보정값을 고른다(피치가 틀리면 같은 선을 다른 거리에서
볼 때 다른 자리에 찍혀 선이 두꺼워진다). 직선만 달린 구간에는 정보가 거의 없으니 코너가 몇 개 있는
주행(약 6 m 이상)을 쓴다. 결과의 `pitch`를 `--calib` 파일에 써서 `--out`으로 저장한다. Isaac 검증 맵
10개에서 ±1° 오차를 30/30회 0.1° 안으로 찾았다(`docs/VERSIONS.md`).

YAML 키의 의미: `fx`는 초점거리(픽셀, fy도 같은 값으로 쓴다), `cx`/`cy`는 주점(픽셀),
`dist`는 OpenCV 왜곡 계수 k1, k2, p1, p2, k3, `cam_h`는 바닥에서 본 카메라 높이(m),
`cam_x`는 차축에서 전방으로 떨어진 거리(m), `pitch`는 몸체에 대해 카메라가 위를 보는 각도(rad, 위가 +),
`roll`은 광축 둘레 회전(rad, vision.apply_roll과 같은 부호), `mount_ground_pitch`/`mount_body_pitch`는
`mount` 때 잰 바닥 기준 피치와 몸체 피치(기록용),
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


def _bev_homography(vision, theta, roll=None):
    """Image -> BEV homography for camera pitch theta and roll (None = vision.MOUNT_ROLL)."""
    roll = vision.MOUNT_ROLL if roll is None else roll
    pts = []
    for x, y in vision._GP:
        xc = x - vision.CAM_X
        zc = xc * math.cos(theta) - vision.CAM_H * math.sin(theta)
        u = vision.CX - vision.FX * y / zc
        v = vision.CY + vision.FX * (xc * math.sin(theta) + vision.CAM_H * math.cos(theta)) / zc
        pts.append(vision.apply_roll(u, v, roll))
    return cv2.getPerspectiveTransform(np.float32(pts), vision._DST)


def pitch_concentration(log, delta, vision, step=0.02, cell=0.005, droll=0.0):
    """How tightly the logged line observations stack in the odom map after re-projecting every
    BEV mask with the camera pitch lowered by delta [rad] and the roll lowered by droll
    (larger = more consistent)."""
    xs = vision.X_FAR - (np.arange(vision.BH) + 0.5) * vision.RES
    ys = vision.Y_HALF - (np.arange(vision.BW) + 0.5) * vision.RES
    gx, gy = np.meshgrid(xs, ys, indexing='ij')
    keys = []
    # one frame per `step` metres driven: standing still (the 20 s start wait) stacks the same view
    # on the same cells for any pitch and drowns the signal
    frames, last = [], -1.0
    flat = log['used'].astype(bool)
    if 'slope' in log:          # log format 2: hill frames are projected on a terrain model, not the plane
        flat &= (np.asarray(log['slope']) == 0) & (np.abs(np.asarray(log['elev'])) < 0.01)
    for i in np.nonzero(flat)[0]:
        if float(log['travel'][i]) - last >= step:
            frames.append(i)
            last = float(log['travel'][i])
    for i in frames:
        theta = float(log['pitch'][i])
        roll = vision.MOUNT_ROLL
        m = _bev_homography(vision, theta - delta, roll - droll) @ np.linalg.inv(_bev_homography(vision, theta, roll))
        size = (vision.BW, vision.BH)
        line = cv2.warpPerspective((log['line'][i] > 0).astype(np.uint8), m, size, flags=cv2.INTER_NEAREST)
        valid = cv2.warpPerspective((log['valid'][i] > 0).astype(np.uint8), m, size, flags=cv2.INTER_NEAREST)
        sel = (line > 0) & (valid > 0)
        x, y, yaw = (float(v) for v in log['pose'][i])
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * gx[sel] - s * gy[sel]
        wy = y + s * gx[sel] + c * gy[sel]
        keys.append(np.round(wy / cell).astype(np.int64) * 1_000_003 + np.round(wx / cell).astype(np.int64))
    if not keys:
        return 0.0
    _, hits = np.unique(np.concatenate(keys), return_counts=True)
    hits = hits.astype(np.float64)
    return float((hits * hits).sum() / hits.sum())


def self_calibrate(log, vision, span_deg=2.0, step=0.02, window=1.0, min_frames=20, axis='pitch', pitch_fix=0.0,
                   roll_fix=0.0):
    """Pitch (axis='pitch') or roll (axis='roll', with the pitch correction pitch_fix applied) correction
    [rad]: true camera angle = logged angle - correction.

    The drive is cut into `window`-metre pieces; each piece votes for the correction that stacks
    its line observations best (0.25 deg grid over +-span_deg, then 0.1 deg around it) and the
    median vote is returned. One piece can be misleading (turning slowly through a corner keeps
    lines at the same distance and favoured ~0 in Isaac closed-loop logs); the median is not."""
    used = log['used'].astype(bool)
    travel = np.asarray(log['travel'], float)
    t_max = float(travel[used].max()) if used.any() else 0.0
    votes = []
    for a in np.arange(0.0, t_max, window):
        piece = dict(log)
        piece['used'] = used & (travel > a) & (travel <= a + window)
        if int(piece['used'].sum()) < min_frames:
            continue

        def score(deg, piece=piece):
            if axis == 'roll':
                return pitch_concentration(piece, pitch_fix, vision, step, droll=math.radians(deg))
            return pitch_concentration(piece, math.radians(deg), vision, step, droll=roll_fix)
        # candidates are offset by half a step so none is exactly 0: at 0 the warp is the identity
        # and keeps every mask pixel while every other candidate is resampled
        grid = np.arange(-span_deg + 0.125, span_deg, 0.25)
        scores = np.array([score(d) for d in grid])
        k = int(np.argmax(scores))
        # weight = how much the best stands out from the candidates 0.75 deg either side (a piece
        # with only straight lines, or one whose score just slopes one way, has no clear peak)
        side = [scores[j] for j in (k - 3, k + 3) if 0 <= j < len(grid)]
        weight = scores[k] - max(side) if len(side) == 2 else 0.0
        if weight <= 0:
            continue
        best = max(np.arange(grid[k] - 0.15, grid[k] + 0.15 + 1e-9, 0.1), key=score)
        votes.append((best, weight))
    if not votes:
        raise ValueError('not enough driving with corners in the log for pitch self-calibration')
    votes.sort()
    cum = np.cumsum([w for _, w in votes])
    median = votes[int(np.searchsorted(cum, cum[-1] / 2.0))][0]      # weighted median
    return math.radians(round(float(median), 2))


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
    p_mount.add_argument('--body-pitch-deg', type=float, default=0.33,
                         help='robot body pitch from /imu while the board image was taken [deg] '
                              '(the stored pitch is relative to the body; 0.33 = the Isaac rest pitch)')
    p_mount.add_argument('--out', required=True, help='output calib.yaml')

    p_self = sub.add_parser('selfcal', help='camera pitch from a driving perception log (no board)')
    p_self.add_argument('--log', required=True, help='perception log folder (LF_PERCEPTION_LOG)')
    p_self.add_argument('--calib', default='', help='calib.yaml used while logging (its pitch is corrected)')
    p_self.add_argument('--out', required=True, help='output calib.yaml')
    p_self.add_argument('--max-travel', type=float, default=0.0, help='use only the first metres (0 = all)')

    args = parser.parse_args(argv)
    try:
        if args.command == 'selfcal':
            calib = load_calib(args.calib) if args.calib else {}
            import os
            if args.calib:
                os.environ['LF_CAMERA_CALIB'] = args.calib
            sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'line_follower'))
            from line_follower import vision
            from line_follower.perception.log import load
            _, log = load(args.log)
            if args.max_travel:
                log = dict(log)
                log['used'] = log['used'] & (log['travel'] <= args.max_travel)
            if not log['used'].any():
                raise ValueError(f'no usable frames in {args.log}')
            # pitch and roll alternately, twice (a roll error biases the pitch search and back)
            delta, droll = 0.0, 0.0
            for _ in range(2):
                delta = self_calibrate(log, vision, roll_fix=droll)
                droll = self_calibrate(log, vision, axis='roll', pitch_fix=delta)
            old, old_roll = float(calib.get('pitch', 0.0)), float(calib.get('roll', 0.0))
            calib['pitch'] = old - delta
            calib['roll'] = old_roll - droll
            calib['pitch_selfcal_correction'] = delta
            calib['roll_selfcal_correction'] = droll
            save_calib(args.out, calib)
            print(f'pitch correction {math.degrees(delta):+.2f} deg: pitch {old:.4f} -> {calib["pitch"]:.4f} rad, '
                  f'roll correction {math.degrees(droll):+.2f} deg: roll {old_roll:.4f} -> {calib["roll"]:.4f} rad '
                  f'({int(log["used"].sum())} frames) -> {args.out}')
            return 0
        board = parse_board(args.board)
        if args.command == 'intrinsics':
            data = calibrate_intrinsics(args.images, board, args.square, args.out)
            print(f'calibrated from {data["n_images"]} images, rms={data["rms"]:.4f} px '
                  f'-> {args.out}')
        else:
            calib = load_calib(args.calib)
            image = cv2.imread(args.image)
            if image is None:
                raise ValueError(f'cannot read image {args.image}')
            result = estimate_mount(image, calib, board, args.square,
                                    args.board_x, args.board_y)
            body = math.radians(args.body_pitch_deg)
            # vision.MOUNT_PITCH is relative to the body: the node adds the live IMU body pitch
            calib.update({'cam_h': result['cam_h'], 'cam_x': result['cam_x'],
                          'pitch': result['pitch'] - body, 'roll': result['roll'],
                          'mount_ground_pitch': result['pitch'], 'mount_body_pitch': body,
                          'mount_rms': result['mount_rms']})
            save_calib(args.out, calib)
            print(f'cam_h={result["cam_h"]:.4f} m  cam_x={result["cam_x"]:.4f} m  '
                  f'pitch={result["pitch"]:.4f} rad  (rms={result["mount_rms"]:.3f} px)')
            print(f'yaw={result["yaw"]:.4f} rad  roll={result["roll"]:.4f} rad ({math.degrees(result["roll"]):+.2f} deg)')
            print(f'stored pitch relative to the body: {calib["pitch"]:.4f} rad (body pitch {args.body_pitch_deg:.2f} deg)')
            if abs(math.degrees(result['roll'])) > 0.3:
                print('warning: roll above 0.3 deg - straighten the mount (1 deg moves lines 16-20 cm at 1.3 m, 0.8 m aside)')
            print(f'wrote {args.out}')
    except (OSError, ValueError, KeyError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
