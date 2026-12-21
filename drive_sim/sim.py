"""자율주행 시뮬레이션 한 판: 인지 → 자기 위치 추정(SLAM) → 추적 → 판단 → 제어.

sim = Simulation(); sim.step() 을 반복하면 20 Hz 로 진행한다. frame() 은 뷰어로 보낼 상태.

한 스텝의 순서 (시간 t → t+dt):
  1. 다른 차, 보행자, 돌발 상황이 움직인다
  2. 판단과 제어: 지금(t)의 추정 위치로 조향·가속을 정한다 (AEB, 차로 변경 포함)
  3. 우리 차가 움직인다 (노면 마찰 μ 의 한계 안에서)
  4. 센서: 움직인 뒤(t+dt)를 측정 → 예측(오도메트리) → 갱신(GPS, 카메라, LiDAR)
"""
from collections import deque

import numpy as np

from world import World, LANES
from agents import Ego, Car, Controller, idm, KMH
from sensors import Sensors, to_world
from estimators import EKF, LaneMapper, Tracker, wrap
from events import Scenario
from lidar import Lidar, OccupancyGrid, ScanMatcher, box_segments
from pf import MCL

DT = 0.05
LANE_BINS = np.arange(0, 71, 10)


class Simulation:
    LOC_SOURCES = ('slam_gps', 'slam', 'gps', 'odom', 'lidar', 'fusion', 'pf')

    def __init__(self, seed=0, world=None, loc='slam_gps', set_kmh=50.0, n_cars=14, gps_sigma=2.0,
                 dynamic_landmarks=False, filter_dynamic=True, record=False, est_scale=True, pole_spacing=22.0,
                 lane_fusion=True, lidar=(), pf=False, pf_inject=True, events=None, cam_latency=0.0,
                 cam_jitter=0.0, latency_comp=True, react=0.3, gps_monitor=False, adaptive=False,
                 lane_stats=False, aeb=True, s_start=20.0, v_init=0.0):
        self.w = world or World(seed=seed, pole_spacing=pole_spacing)
        rd = self.w.road
        self.rng = np.random.default_rng(seed + 7)
        self.sens = Sensors(self.w, seed=seed + 1, gps_sigma=gps_sigma)
        s0 = s_start
        x0, y0 = rd.point(s0, LANES[1])
        h0 = rd.pose(s0)[2]
        self.ego = Ego(x0, y0, h0, v=v_init)
        self.s_true = s0
        self.dist = 0.0
        # 다른 차: 우리 차로(1)에 2대, 옆 차로와 반대 방향에 여러 대
        self.cars = []
        lanes = [1, 1] + [(0, 2, 3)[k % 3] for k in range(n_cars - 2)]
        for k, lane in enumerate(lanes):
            if lane == 1:
                s, v0 = (s0 - 40, 13.0) if k == 0 else (s0 + 300, 16.5)
            else:
                s, v0 = s0 + 15 + k * rd.L / n_cars + self.rng.uniform(-10, 10), self.rng.uniform(10.5, 13.5)
            self.cars.append(Car(k, lane, s % rd.L, v0, rd))
        # ---- 자기 위치 추정: 여러 방법을 같은 센서 데이터로 동시에 (운전에 쓰는 것은 loc 하나) ----
        self.lane_fusion = lane_fusion
        kw = dict(use_lane=lane_fusion)
        gm = dict(gps_monitor=gps_monitor)
        ad = dict(adaptive=adaptive, est_scale=est_scale, filter_dynamic=filter_dynamic)
        self.est = {
            'odom': EKF(x0, y0, h0, use_lm=False, use_gps=False, name='odom', **kw),
            'gps': EKF(x0, y0, h0, use_lm=False, use_gps=True, name='gps', **kw, **gm),
            'slam': EKF(x0, y0, h0, use_lm=True, use_gps=False, name='slam', **kw, **ad),
            'slam_gps': EKF(x0, y0, h0, use_lm=True, use_gps=True, name='slam_gps', **kw, **gm, **ad),
        }
        # LiDAR: 'lidar' = 오도메트리 + 스캔 정합 (자기 격자 지도), 'fusion' = 랜드마크 + GPS + 차선 + LiDAR
        self.lidar = Lidar(seed=seed + 3) if lidar else None
        self.grids, self.sm_last = {}, {}
        self.matcher = ScanMatcher()
        for name in lidar:
            if name == 'lidar':
                self.est['lidar'] = EKF(x0, y0, h0, use_lm=False, use_gps=False, use_lidar=True, name='lidar', **kw)
            elif name == 'fusion':
                self.est['fusion'] = EKF(x0, y0, h0, use_lm=True, use_gps=True, use_lidar=True, name='fusion',
                                         **kw, **gm, **ad)
            self.grids[name] = OccupancyGrid()
        self.pf = MCL(self.w, x0, y0, h0, seed=seed, inject=pf_inject) if pf else None
        if self.pf:
            self.est['pf'] = self.pf
        self.loc = loc
        self.dynamic_landmarks = dynamic_landmarks
        self.ctrl = Controller(rd, lane=1)
        self.tracker = Tracker()
        self.mapper = LaneMapper()
        self.scn = Scenario(events, rd)
        self.set_kmh = set_kmh
        self.limit = 50.0
        self.t = 0.0
        self.k = 0
        self.light = None
        self.light_unknown = False
        self.lead = None
        self.lat_err = 0.0
        self.d_true = LANES[1]
        self.gps_ok = False
        self.new_map = []
        self.log = [] if record else None
        self.stops = []
        self._stopped_at = None
        self.offroad = False
        self._dets = []
        # 지연과 시각 맞춤
        self.cam_latency, self.cam_jitter, self.latency_comp = cam_latency, cam_jitter, latency_comp
        self.cam_buf = []
        self.hist = {k: deque(maxlen=200) for k in self.est} if cam_latency > 0 else None
        self.arrivals = {k: deque(maxlen=60) for k in ('odom', 'gps', 'camera', 'lidar')}
        self.latency_log = {k: deque(maxlen=60) for k in ('odom', 'gps', 'camera', 'lidar')}
        # 돌발 상황 대응
        self.react = react                      # 인지-판단 지연 (s): 물체가 이만큼 보여야 반응
        self.aeb = aeb
        self.objs = {}                          # 인지한 보행자·라바콘: key → dict
        self.aeb_on = False
        self.min_ttc = np.inf
        self.max_decel = 0.0
        self.lane_change_log = []
        self.cone_min_gap = np.inf
        self.blind_light_events = 0
        self.ped_first = None
        # 분석
        self.lane_stats = {k: np.zeros((len(LANE_BINS) - 1, 2)) for k in self.est} if lane_stats else None
        self.occ_snap = None
        self.lidar_scan = None
        self.occ_sent = None

    # ---------------------------------------------------------------
    def est_pose(self):
        if self.loc == 'truth':     # 실험용: 참 위치로 운전 (모든 추정법이 같은 주행 데이터를 받게)
            return np.array([self.ego.x, self.ego.y, self.ego.th])
        return np.asarray(self.est[self.loc].pose)

    def _lead_and_stop(self, s_est, pose):
        """앞차(추적 결과)와 정지선(지도 + 추정 위치)까지의 간격."""
        rd = self.w.road
        d_me = self.ctrl.d_cur
        gap, dv, lead = None, 0.0, None
        for cid, tr in self.tracker.tracks.items():
            if not tr['fwd']:
                continue
            so, do = rd.project(tr['X'][0], tr['X'][1], s_est)
            if abs(do - d_me) > 1.8:
                continue
            ahead = rd.ds(s_est, so)
            if 0 < ahead < 80:
                g = ahead - 4.7
                h = rd.pose(so)[2]
                v_lead = tr['X'][2] * np.cos(h) + tr['X'][3] * np.sin(h)
                if gap is None or g < gap:
                    gap, dv, lead = g, self.ego.v - v_lead, cid
        stop = None
        v = self.ego.v
        if self.light and self.light['state'] != 'green':
            L = self.w.lights[self.light['k']]
            d = rd.ds(s_est, L['stop_s']) - 2.4
            if d < 85 and (self.light['state'] == 'red' or d > v * v / (2 * 3.0)):
                stop = d
        elif self.light_unknown:
            # 카메라가 신호를 못 볼 때: 지도에 정지선이 있으면 멈출 준비 (편하게 멈출 수 있을 때만)
            for L in self.w.lights:
                d = rd.ds(s_est, L['stop_s']) - 2.4
                if 0 < d < 70 and d > v * v / (2 * 3.0):
                    stop = d if stop is None else min(stop, d)
        return gap, dv, lead, stop

    def _obstacles(self, s_c):
        """인지한 보행자·라바콘 → (멈춰야 할 간격, 우리 차로를 막는 라바콘까지 거리, TTC)."""
        rd, v = self.w.road, self.ego.v
        d_me = self.ctrl.d_cur
        stop, blocked, ttc = None, None, np.inf
        for o in self.objs.values():
            if self.t - o['first'] < self.react or self.t - o['last'] > 1.0:
                continue
            so, do = rd.project(o['wx'], o['wy'], s_c)
            ahead = rd.ds(s_c, so)
            if ahead > rd.L / 2:
                ahead -= rd.L
            gap = ahead - 2.35 - 1.5
            if o['kind'] == 'ped':
                if ahead < -2 or ahead > 70:
                    continue
                vd = o.get('vd', 0.0)
                band = abs(do - d_me) - 1.6
                if band <= 0:
                    conflict = True
                elif vd * np.sign(d_me - do) > 0.3:          # 우리 차로 쪽으로 걸어오는 중
                    conflict = band / abs(vd) < max(ahead, 0.1) / max(v, 0.5) + 1.5
                else:
                    conflict = False
                if conflict:
                    stop = gap if stop is None else min(stop, gap)
                    if v > 0.5:
                        ttc = min(ttc, max(gap, 0) / v)
            elif o['kind'] == 'cone':
                if abs(do - LANES[1]) < 1.9 and -15 < ahead < 90:
                    blocked = ahead if blocked is None else min(blocked, ahead)
                if abs(do - d_me) < 1.5 and 0 < ahead < 80:
                    stop = gap if stop is None else min(stop, gap)
        return stop, blocked, ttc

    def _lane_safe(self, lane, s_c):
        rd = self.w.road
        for tr in self.tracker.tracks.values():
            if not tr['fwd']:
                continue
            so, do = rd.project(tr['X'][0], tr['X'][1], s_c)
            if abs(do - LANES[lane]) < 1.8:
                rel = rd.ds(s_c, so)
                rel = rel - rd.L if rel > rd.L / 2 else rel
                if -25 < rel < 35:
                    return False
        return True

    # ---------------------------------------------------------------
    def step(self):
        rd, sens, ego, scn = self.w.road, self.sens, self.ego, self.scn
        self.t += DT
        self.k += 1
        # ---- 1. 다른 차와 돌발 상황 ----
        scn.update(self, DT)
        for e in scn.cutin_cars:                     # 끼어들기: 바로 앞 옆 차로에 차가 나타나 우리 차로로 들어온다
            c = Car(100 + len(self.cars), 0, (self.s_true + e.get('ahead', 11.0)) % rd.L, ego.v * 0.8, rd)
            c.v = ego.v * 0.8
            c.change_lane(1, e.get('dur', 2.2))
            self.cars.append(c)
        scn.cutin_cars = []
        self._move_cars(rd, ego)
        # ---- 2. 판단과 제어: 지금(t)의 추정 위치로 ----
        pose = self.est_pose()
        self.ctrl.update(DT)
        delta, s_c, _ = self.ctrl.steer(pose[0], pose[1], pose[2], ego.v)
        gap, dv, self.lead, stop = self._lead_and_stop(s_c, pose)
        ostop, blocked, ttc = self._obstacles(s_c)
        self._plan_lane(blocked, s_c)
        v0 = min(self.set_kmh, self.limit) * KMH
        if scn.blind(self.t):
            v0 = min(v0, max(ego.v, 3.0))           # 아무것도 안 보이면 더 빨리 가지 않는다
        a = idm(ego.v, v0, gap, dv)
        for st in (stop, ostop):
            if st is not None:
                a = min(a, idm(ego.v, v0, max(st, 0.1), ego.v, s0=0.5))
        self.aeb_on = False
        if ostop is not None and ego.v > 0.3:
            need = ego.v ** 2 / (2 * max(ostop, 0.1))   # 멈추려면 필요한 감속 v²/(2s)
            if need > 3.5 and self.aeb:
                a = -9.0                              # 자동 긴급 제동 (실제 감속은 노면 마찰이 정한다)
                self.aeb_on = True
        self.min_ttc = min(self.min_ttc, ttc)
        # ---- 3. 우리 차가 움직인다 ----
        ego.step(a, delta, DT, mu=scn.mu(self.s_true))
        self.max_decel = max(self.max_decel, -ego.a)
        s_new, d_true = rd.project(ego.x, ego.y, self.s_true)
        self.dist += rd.ds(self.s_true, s_new) if rd.ds(self.s_true, s_new) < 50 else 0
        self.s_true = s_new
        self.d_true = d_true
        self.lat_err = d_true - self.ctrl.d_cur
        if d_true < -7.6 or d_true > 0.3:            # 도로 밖이나 중앙선 너머
            self.offroad = True
        if len(scn.cones):
            self._cone_gap(ego)
        # ---- 4. 센서: 움직인 뒤 측정 → 예측과 갱신 ----
        v_m, w_m = sens.odometry(ego.v, ego.omega, slip=scn.slip(self.s_true))
        for e in self.est.values():
            e.predict(v_m, w_m, DT)
        self._arrive('odom', 0.0)
        if self.hist is not None:
            for k_, e in self.est.items():
                self.hist[k_].append((self.t, np.array(e.pose)))
        if self.k % 20 == 0:                                       # GPS 1 Hz
            z = sens.gps(ego.x, ego.y, self.s_true, scn.gps_offset())
            self.gps_ok = z is not None
            if z is not None:
                self._arrive('gps', 0.1 + abs(self.rng.normal(0, 0.02)))
            for name, e in self.est.items():
                if name != 'pf':
                    e.gps(z)
        blind = scn.blind(self.t)
        if self.k % 2 == 0:                                        # 카메라 10 Hz
            if blind:
                self.light = None
            else:
                self._camera(rd, sens, ego)
            self.light_unknown = blind
            if blind and any(0 < rd.ds(s_c, L['stop_s']) < 70 for L in self.w.lights):
                self.blind_light_events += 1
        self._deliver_camera(rd)
        if self.lidar is not None and self.k % 4 == 0:            # LiDAR 5 Hz
            self._lidar(rd, ego)
        if self.k % 2 == 0:
            self.tracker.update(self._dets, self.est_pose(), self.t, 2 * DT)
            self._dets = []
        # 지도 변화 감지용: 첫 바퀴 끝의 점유 격자를 저장
        if self.occ_snap is None and self.grids and self.dist >= rd.L:
            name = 'fusion' if 'fusion' in self.grids else next(iter(self.grids))
            self.occ_snap = self.grids[name].L.copy()
        # 정지 위치 기록: 빨간불에 멈췄을 때 앞 범퍼와 정지선의 거리 (참값)
        if ego.v < 0.05 and self.light and self.light['state'] == 'red':
            if self._stopped_at is None:
                L = self.w.lights[self.light['k']]
                d = rd.ds(self.s_true, L['stop_s'])
                d = d - rd.L if d > rd.L / 2 else d
                self._stopped_at = self.light['k']
                self.stops.append(dict(t=self.t, k=self.light['k'], front_to_line=d - 2.35))
        elif ego.v > 1.0:
            self._stopped_at = None
        if self.log is not None and self.k % 2 == 0:
            self.log.append(self._log_row())

    def _move_cars(self, rd, ego):
        by_lane = {}
        for c in self.cars:
            by_lane.setdefault(c.lane, []).append(c)
        for c in self.cars:
            gap, dv = None, 0.0
            for o in by_lane[c.lane]:
                if o is c:
                    continue
                ahead = rd.ds(c.s, o.s) if c.fwd else rd.ds(o.s, c.s)
                if ahead < 80 and (gap is None or ahead - 4.6 < gap):
                    gap, dv = ahead - 4.6, c.v - o.v
            if c.fwd and abs(self.d_true - c.d) < 2.0:
                ahead = rd.ds(c.s, self.s_true)
                if ahead < 80 and (gap is None or ahead - 4.7 < gap):
                    gap, dv = ahead - 4.7, c.v - ego.v
            stop = None
            for k, L in enumerate(self.w.lights):
                st = self.w.light_state(k, self.t)
                if st == 'green':
                    continue
                d = (rd.ds(c.s, L['stop_s']) if c.fwd else rd.ds(L['s'] + 10, c.s)) - 2.3
                if 0 < d < 80 and (st == 'red' or d > c.v * c.v / 6.0):
                    stop = d if stop is None else min(stop, d)
            if c.fwd and c.lane == 1 and len(self.scn.cones):      # 다른 차도 라바콘 앞에서는 멈춘다
                for x, y in self.scn.cones:
                    so, do = rd.project(x, y, c.s)
                    a_ = rd.ds(c.s, so) - 3.0
                    if abs(do - c.d) < 1.8 and 0 < a_ < 60:
                        stop = a_ if stop is None else min(stop, a_)
            c.step(DT, gap, dv, stop)

    def _plan_lane(self, blocked, s_c):
        """공사 구간: 우리 차로가 막혔으면 옆 차로가 비었을 때 차로 변경, 지나가면 돌아온다."""
        if blocked is not None and self.ctrl.lane == 1 and blocked > 6:
            if self._lane_safe(0, s_c):
                self.ctrl.set_lane(0)
                self.lane_change_log.append(dict(t=self.t, to=0, ahead=blocked))
                self.scn.note(self.t, 'plan', f'차로 막힘 {blocked:.0f} m 앞 → 왼쪽 차로로 변경')
        elif blocked is None and self.ctrl.lane == 0:
            if self._lane_safe(1, s_c):
                self.ctrl.set_lane(1)
                self.lane_change_log.append(dict(t=self.t, to=1))
                self.scn.note(self.t, 'plan', '공사 구간 통과 → 원래 차로로')

    def _cone_gap(self, ego):
        q = self.scn.cones - [ego.x, ego.y]
        c_, s_ = np.cos(ego.th), np.sin(ego.th)
        lon = q[:, 0] * c_ + q[:, 1] * s_
        latq = -q[:, 0] * s_ + q[:, 1] * c_
        near = np.abs(lon) < 2.6
        if near.any():
            self.cone_min_gap = min(self.cone_min_gap, float(np.min(np.abs(latq[near])) - 0.95 - 0.22))

    # ---------------------------------------------------------------
    def _arrive(self, name, latency):
        self.arrivals[name].append(self.t + latency)
        self.latency_log[name].append(latency)

    def _camera(self, rd, sens, ego):
        """카메라 인지: 랜드마크, 차선, 차량, 보행자·라바콘, 신호등, 표지판."""
        extra = np.array([c.pose()[:2] for c in self.cars]) if self.dynamic_landmarks else None
        obs = sens.landmarks(ego.x, ego.y, ego.th, extra)
        lz = sens.lane_offset(ego.x, ego.y, ego.th, self.s_true) if self.lane_fusion else None
        if self.cam_latency > 0:
            lat = max(0.0, self.cam_latency + self.rng.normal(0, self.cam_jitter))
            self.cam_buf.append((self.t + lat, self.t, obs, lz))
        else:
            self._apply_camera(obs, lz, rd, None)
            self._arrive('camera', 0.0)
        dets = sens.vehicles(ego.x, ego.y, ego.th, self.cars)
        self._dets = self._dets + dets
        if self.lane_stats is not None:
            self._lane_assign(dets, rd)
        items = [('ped', p['id'], p['x'], p['y']) for p in self.scn.peds if not p['hit']]
        items += [('cone', i, x, y) for i, (x, y) in enumerate(self.scn.cones)]
        if items:
            for o in sens.objects(ego.x, ego.y, ego.th, items, self.scn.segments()):
                self._see_object(o['kind'], o['id'], o['x'], o['y'])
        self.light = sens.traffic_light(self.s_true, self.t)
        lim = sens.speed_sign(self.s_true)
        if lim:
            self.limit = lim
        if self.k % 10 == 0:                                   # 차선 지도 2 Hz
            Q, cls = sens.lane_points(ego.x, ego.y, ego.th)
            Pm = to_world(Q, *self.est['slam_gps'].pose)
            self.new_map += self.mapper.add(Pm, cls, self.t)

    def _see_object(self, kind, oid, qx, qy):
        pose = self.est_pose()
        wx, wy = to_world(np.array([[qx, qy]]), *pose)[0]
        key = (kind, oid)
        o = self.objs.get(key)
        if o is None:
            self.objs[key] = dict(kind=kind, wx=wx, wy=wy, first=self.t, last=self.t, vd=0.0)
            if kind == 'ped' and self.ped_first is None:     # 보행자를 처음 본 순간 (실제 거리, 속도)
                p = next((p for p in self.scn.peds if p['id'] == oid), None)
                if p is not None:
                    self.ped_first = dict(t=self.t, gap=float(self.w.road.ds(self.s_true, p['s']) - 2.35),
                                          v=float(self.ego.v), d=float(p['d']))
            return
        if self.t - o['last'] > 0.04:
            rd = self.w.road
            _, d0 = rd.project(o['wx'], o['wy'], self.ctrl.s_hint)
            _, d1 = rd.project(wx, wy, self.ctrl.s_hint)
            o['vd'] = 0.6 * o['vd'] + 0.4 * (d1 - d0) / (self.t - o['last'])
        o.update(wx=wx, wy=wy, last=self.t)

    def _apply_camera(self, obs, lz, rd, t_cap):
        for name, e in self.est.items():
            ob, z = obs, lz
            if t_cap is not None and self.latency_comp:
                ob, z = self._compensate(name, e, obs, lz, t_cap, rd)
            if name in ('slam', 'slam_gps', 'fusion'):
                e.observe(ob, self.t)
            elif name == 'pf':
                e.observe(ob)
            if z is not None:
                if name == 'pf':
                    e.lane(z, rd, self.s_true)
                else:
                    e.lane(z, rd)

    def _deliver_camera(self, rd):
        if not self.cam_buf:
            return
        keep = []
        for item in self.cam_buf:
            if item[0] <= self.t + 1e-9:
                self._apply_camera(item[2], item[3], rd, item[1])
                self._arrive('camera', self.t - item[1])
            else:
                keep.append(item)
        self.cam_buf = keep

    def _compensate(self, name, e, obs, lz, t_cap, rd):
        """지연 보정: 찍은 순간의 추정 자세로 관측을 세계에 놓고, 지금 자세의 차 좌표로 다시 본다.
        q_now = R(θ_now)ᵀ (p_cap + R(θ_cap) q_cap - p_now)"""
        pc = None
        for t_, p_ in reversed(self.hist[name]):
            if t_ <= t_cap + 1e-9:
                pc = p_
                break
        if pc is None:
            return obs, lz
        pn = np.array(e.pose)
        out = []
        cn, sn = np.cos(pn[2]), np.sin(pn[2])
        for r, b, c in obs:
            wq = to_world(np.array([[r * np.cos(b), r * np.sin(b)]]), *pc)[0] - pn[:2]
            qn = (cn * wq[0] + sn * wq[1], -sn * wq[0] + cn * wq[1])
            out.append((float(np.hypot(*qn)), float(np.arctan2(qn[1], qn[0])), c))
        if lz is not None:
            sc, dc = rd.project(pc[0], pc[1], self.s_true)
            sn_, dn = rd.project(pn[0], pn[1], self.s_true)
            psi_c = wrap(pc[2] - rd.pose(sc)[2])
            psi_n = wrap(pn[2] - rd.pose(sn_)[2])
            lz = np.array([lz[0] + (dn - dc), lz[1] + wrap(psi_n - psi_c)])
        return out, lz

    def _lane_assign(self, dets, rd):
        """차선 분할 + 물체의 차로 배정 (LaneNet 처럼): 추정 자세로 검출을 세계에 놓고 도로의 d 로 차로를 정한다."""
        lanes = np.array(list(LANES.values()))
        keys = list(LANES.keys())
        truth = {c.id: keys[int(np.argmin(np.abs(lanes - c.d)))] for c in self.cars}
        for name, e in self.est.items():
            p = np.array(e.pose)
            for d in dets:
                rng_ = np.hypot(d['x'], d['y'])
                b = np.searchsorted(LANE_BINS, rng_, side='right') - 1
                if d['x'] < 0 or b < 0 or b >= len(LANE_BINS) - 1:
                    continue
                wx, wy = to_world(np.array([[d['x'], d['y']]]), *p)[0]
                _, dd = rd.project(wx, wy, self.s_true)
                lane = keys[int(np.argmin(np.abs(lanes - dd)))]
                self.lane_stats[name][b] += (lane == truth[d['id']], 1)

    # ---------------------------------------------------------------
    def _scene(self):
        """LiDAR 가 볼 장면: 벽 + 차 상자 + 가리개(선분), 기둥 + 보행자 + 라바콘(원)."""
        w = self.w
        segs, kinds, oids = [w.walls], [np.zeros(len(w.walls), int)], [np.full(len(w.walls), -1)]
        for c in self.cars:
            x, y, h = c.pose()
            segs.append(box_segments(x, y, h, Car.LEN, Car.WID))
            kinds.append(np.ones(4, int))
            oids.append(np.full(4, 1000 + c.id))
        occ = self.scn.segments()
        if len(occ):
            segs.append(occ)
            kinds.append(np.zeros(len(occ), int))
            oids.append(np.full(len(occ), -1))
        n = w.n_static_lm
        circ, ck, co = [np.column_stack([w.landmarks[:n], np.full(n, 0.15)])], [np.zeros(n, int)], [np.full(n, -1)]
        C, K = self.scn.circles()
        if len(C):
            circ.append(C)
            ck.append(K)
            co.append(np.array([2000 + p['id'] for p in self.scn.peds] + [3000 + i for i in range(len(self.scn.cones))]))
        return (np.vstack(segs), np.concatenate(kinds), np.concatenate(oids),
                np.vstack(circ), np.concatenate(ck), np.concatenate(co))

    def _lidar(self, rd, ego):
        segs, sk, so, circ, ck, co = self._scene()
        r, kind, oid = self.lidar.scan(ego.x, ego.y, ego.th, segs, sk, circ, ck, so, co)
        self._arrive('lidar', 0.02 + abs(self.rng.normal(0, 0.006)))
        ang = self.lidar.ang
        hit = r < self.lidar.rmax
        Q = np.column_stack([r * np.cos(ang), r * np.sin(ang)])
        self.lidar_scan = (Q[hit], kind[hit])
        mapable = hit & ((kind == 0) | (kind == 3))           # 움직이는 물체(차, 사람)로 분할된 점은 지도에 안 넣는다
        # 스캔 정합 → EKF 갱신 → 그 자세로 지도에 그린다 (레이저 SLAM)
        for name, g in self.grids.items():
            e = self.est[name]
            if g.n_updates % 5 == 0:
                g.refresh()
            if g.n_updates > 10:
                z = self.matcher.match(g, np.array(e.pose), Q[mapable])
                if z is not None and not z['edge']:
                    R = z['cov'] * 2.0 + np.diag([0.03 ** 2, 0.03 ** 2, np.radians(0.15) ** 2])
                    e.pose_meas(z['pose'], R)
                    h = rd.pose(self.s_true)[2]
                    c, s = np.cos(h), np.sin(h)
                    Rr = np.array([[c, s], [-s, c]])
                    Cr = Rr @ z['cov'][:2, :2] @ Rr.T
                    self.sm_last[name] = dict(score=z['score'], sig_lon=float(np.sqrt(Cr[0, 0])),
                                              sig_lat=float(np.sqrt(Cr[1, 1])), t=self.t)
            g.update(np.array(e.pose), r, ang, self.lidar.rmax, keep=mapable)
        # LiDAR 로 본 물체: 차량은 추적기로, 보행자·라바콘은 장애물 목록으로
        for o in np.unique(oid[hit & (oid >= 1000)]):
            m = hit & (oid == o)
            if m.sum() < 2:
                continue
            P = Q[m].mean(0)
            if o < 2000:
                c = next((c for c in self.cars if c.id == o - 1000), None)
                if c is None:
                    continue
                P = P + P / max(np.hypot(*P), 1e-6) * 1.0       # 보이는 면 → 차 중심 쪽으로
                self._dets = self._dets + [dict(id=c.id, x=P[0], y=P[1], yaw=c.pose()[2] - ego.th, fwd=c.fwd)]
            elif o < 3000:
                self._see_object('ped', o - 2000, P[0], P[1])
            else:
                self._see_object('cone', o - 3000, P[0], P[1])

    # ---------------------------------------------------------------
    def errors(self):
        ex, ey = self.ego.x, self.ego.y
        return {k: float(np.hypot(e.X[0] - ex, e.X[1] - ey)) for k, e in self.est.items()}

    def error_parts(self):
        """오차 벡터 e = p̂ - p 를 도로 방향 단위벡터 t 와 왼쪽 법선 n 으로 분해: (e·t, e·n)."""
        h = self.w.road.pose(self.s_true)[2]
        t, n = np.array([np.cos(h), np.sin(h)]), np.array([-np.sin(h), np.cos(h)])
        out = {}
        for k, e in self.est.items():
            ev = np.array(e.X[:2]) - [self.ego.x, self.ego.y]
            out[k] = (float(ev @ t), float(ev @ n))
        return out

    def _log_row(self):
        e = self.errors()
        ep = self.error_parts()
        row = dict(t=self.t, x=self.ego.x, y=self.ego.y, th=self.ego.th, v=self.ego.v, s=self.s_true,
                   lat=self.lat_err, d=self.d_true, gps_ok=self.gps_ok, tunnel=self.w.road.in_tunnel(self.s_true),
                   lap=self.dist / self.w.road.L, a=self.ego.a, aeb=self.aeb_on, blind=self.scn.blind(self.t),
                   mu=self.scn.mu(self.s_true), lane_target=self.ctrl.lane)
        for k, est in self.est.items():
            row[f'{k}_x'], row[f'{k}_y'], row[f'{k}_th'] = np.array(est.X[:3])
            row[f'{k}_err'] = e[k]
            row[f'{k}_lon'], row[f'{k}_lat'] = ep[k]
            row[f'{k}_sig'] = est.pos_sigma()
            if k == 'pf':
                row['pf_neff'] = est.neff
                row['pf_inject'] = est.last_inject
                row[f'{k}_nlm'] = 0
            else:
                row[f'{k}_nlm'] = est.n_lm
                row[f'{k}_nees'] = est.nees(self.ego.x, self.ego.y)
                row[f'{k}_k'] = float(est.X[4])
        for name, sm in self.sm_last.items():
            fresh = self.t - sm['t'] < 0.3
            row[f'{name}_sm_score'] = sm['score'] if fresh else np.nan
            row[f'{name}_sm_lon'] = sm['sig_lon'] if fresh else np.nan
            row[f'{name}_sm_lat'] = sm['sig_lat'] if fresh else np.nan
        return row

    # ---------------------------------------------------------------
    def rates(self):
        """센서별 도착 주기 통계 (rostopic hz 처럼): [Hz, 주기 표준편차 ms, 평균 지연 ms]."""
        out = {}
        for k, q in self.arrivals.items():
            if len(q) > 3:
                d = np.diff(np.array(q))
                out[k] = [round(float(1.0 / max(d.mean(), 1e-6)), 1), round(float(d.std()) * 1000, 1),
                          round(float(np.mean(self.latency_log[k])) * 1000)]
        return out

    def lane_label(self, x, y, s_hint):
        _, d = self.w.road.project(x, y, s_hint)
        if d > 0:
            return 'opp'
        dd = d - self.ctrl.d_cur
        return 'ego' if abs(dd) < 1.75 else ('L' if dd > 0 else 'R')

    def frame(self, full_map=False):
        """뷰어로 보내는 한 장면 (세계 좌표는 지도 좌표 = 추정 기준)."""
        ego, pose = self.ego, self.est_pose()
        rd = self.w.road
        hint = self.ctrl.s_hint or self.s_true
        cars = []
        for cid, tr in self.tracker.tracks.items():
            cars.append([cid, round(tr['X'][0], 2), round(tr['X'][1], 2), round(tr['yaw'], 3),
                         int(cid == self.lead), int(tr['fwd']), self.lane_label(tr['X'][0], tr['X'][1], hint)])
        lights = []
        if self.light:
            L = self.w.lights[self.light['k']]
            lights.append(dict(heads=L['heads'], state=self.light['state'], d=round(rd.ds(hint, L['stop_s']), 1)))
        elif self.light_unknown:
            for L in self.w.lights:
                dd = rd.ds(hint, L['stop_s'])
                if dd < 90:
                    lights.append(dict(heads=L['heads'], state='unknown', d=round(dd, 1)))
        mp = self.new_map
        self.new_map = []
        e = self.errors()
        slam = self.est['slam_gps']
        le = self.est[self.loc] if self.loc in self.est else slam
        C = le.cov2()
        f = dict(t=round(self.t, 2), loc=self.loc,
                 est=[round(float(pose[0]), 3), round(float(pose[1]), 3), round(float(pose[2]), 4)],
                 true=[round(ego.x, 3), round(ego.y, 3), round(ego.th, 4)],
                 v=round(ego.v * 3.6, 1), steer=round(ego.delta, 3), set=self.set_kmh, limit=self.limit,
                 cars=cars, lights=lights, gps=bool(self.gps_ok), tunnel=bool(rd.in_tunnel(self.s_true)),
                 err={k: round(v, 3) for k, v in e.items()}, sig=round(le.pos_sigma(), 3),
                 cov=[round(float(C[0, 0]), 4), round(float(C[0, 1]), 4), round(float(C[1, 1]), 4)],
                 nlm=slam.n_lm, lat=round(self.lat_err, 3), lane=bool(self.lane_fusion),
                 dcur=round(self.ctrl.d_cur, 2), mu=self.scn.mu(self.s_true), blind=bool(self.scn.blind(self.t)),
                 aeb=bool(self.aeb_on), rates=self.rates(),
                 map=[[round(p[0], 2), round(p[1], 2), int(p[3])] for p in mp])
        f['spoof'] = [k for k, x in self.est.items() if getattr(x, 'spoof_t', None) is not None]
        f['objs'] = [[kind, round(o['wx'], 2), round(o['wy'], 2)] for (kind, _), o in self.objs.items()
                     if self.t - o['last'] < 0.6]
        if self.scn.messages:
            f['msg'] = [m for _, m in self.scn.messages]
            self.scn.messages = []
        if self.pf is not None:
            f['pf'] = [[round(float(a), 2), round(float(b), 2), round(float(c), 2)] for a, b, c in self.pf.sample(70)]
            f['neff'] = round(self.pf.neff, 1)
        if self.lidar_scan is not None and self.k % 4 == 0:
            Q, kd = self.lidar_scan
            idx = np.arange(0, len(Q), max(1, len(Q) // 200))
            W = to_world(Q[idx], *pose)
            f['scan'] = [[round(float(a), 1), round(float(b), 1), int(c)] for (a, b), c in zip(W, kd[idx])]
        name = self.loc if self.loc in self.sm_last else (next(iter(self.sm_last)) if self.sm_last else None)
        if name:
            sm = self.sm_last[name]
            f['sm'] = [round(sm['score'], 2), round(sm['sig_lon'], 2), round(sm['sig_lat'], 2)]
        if self.grids and (full_map or self.k % 20 == 0):
            g = self.grids['fusion'] if 'fusion' in self.grids else next(iter(self.grids.values()))
            occ = g.L > 0.6
            if self.occ_sent is None or full_map:
                self.occ_sent = np.zeros_like(occ)
            add = occ & ~self.occ_sent
            rem = self.occ_sent & (g.L < -0.5)
            self.occ_sent |= add
            self.occ_sent &= ~rem
            ia, ja = np.nonzero(add)
            ir, jr = np.nonzero(rem)
            f['occ'] = np.column_stack([g.x0 + (ja + 0.5) * g.res, g.y0 + (ia + 0.5) * g.res]).round(1).tolist()
            f['occ_del'] = np.column_stack([g.x0 + (jr + 0.5) * g.res, g.y0 + (ir + 0.5) * g.res]).round(1).tolist()
        if full_map:
            P = self.mapper.points()
            f['map'] = [[round(p[0], 2), round(p[1], 2), int(p[2])] for p in P]
        return f

    def static(self):
        w = self.w
        S = np.arange(0, w.road.L, 2.0)
        P = np.array([w.road.pose(u) for u in S])
        return dict(lights=[dict(s=L['s'], heads=L['heads']) for L in w.lights],
                    road=P.round(3).tolist(),
                    walls=w.walls.round(2).tolist(),
                    ice=[w.road.points(np.linspace(a, b, 24), LANES[1]).round(1).tolist()
                         for a, b in self.scn.ice_zones()],
                    occluders=self.scn.segments().round(2).tolist(),
                    tunnel=[w.road.points(np.linspace(*w.road.tunnel, 40), np.full(40, d)).round(1).tolist()
                            for d in (-10.5, 10.5)])
