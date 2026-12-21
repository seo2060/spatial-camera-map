"""책상 위 작업 공간: 기준 마커 3개(위치를 앎), 무늬 매트의 점, 상자 5개의 윗면 꼭짓점."""
import numpy as np

# 손목 카메라 내부 행렬 (640×480, 수평 화각 약 74°)
CAM_K = np.array([[420.0, 0.0, 320.0],
                  [0.0, 420.0, 240.0],
                  [0.0, 0.0, 1.0]])

ANCHORS = {0: np.array([0.14, -0.20, 0.0]),   # 위치를 자로 재어 둔 기준 마커 → 지도 좌표계 = 로봇 받침 좌표계
           1: np.array([0.14, 0.20, 0.0]),
           2: np.array([0.42, 0.00, 0.0])}

# 상자: (중심 x, 중심 y, 가로, 세로, 높이, 회전°)
BOXES = [(0.22, -0.12, 0.05, 0.04, 0.06, 15),
         (0.30, 0.10, 0.06, 0.05, 0.10, -20),
         (0.36, -0.06, 0.04, 0.04, 0.04, 40),
         (0.20, 0.06, 0.05, 0.05, 0.08, 0),
         (0.40, 0.14, 0.05, 0.04, 0.05, 30)]


def box_corners(b):
    x, y, w, l, h, yaw = b
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    pts = []
    for dx, dy in [(-w / 2, -l / 2), (w / 2, -l / 2), (w / 2, l / 2), (-w / 2, l / 2)]:
        pts.append([x + c * dx - s * dy, y + s * dx + c * dy, h])
    return np.array(pts)


def make_scene(seed=3):
    rng = np.random.default_rng(seed)
    lm = dict(ANCHORS)
    k = 100
    for x in np.arange(0.12, 0.445, 0.04):
        for y in np.arange(-0.22, 0.225, 0.04):
            p = np.array([x, y, 0.0]) + np.r_[rng.uniform(-0.012, 0.012, 2), 0]
            if any(abs(p[0] - b[0]) < 0.045 and abs(p[1] - b[1]) < 0.045 for b in BOXES):
                continue   # 상자 밑에 가려진 점은 없음
            if min(np.linalg.norm(p - a) for a in ANCHORS.values()) < 0.02:
                continue
            lm[k] = p
            k += 1
    targets = {}
    for i, b in enumerate(BOXES):
        cs = box_corners(b)
        for j in range(4):
            lm[200 + 4 * i + j] = cs[j]
        targets[i] = [200 + 4 * i + j for j in range(4)]
    return lm, targets
