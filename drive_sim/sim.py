"""자율주행 시뮬레이션 한 판: 인지 → 자기 위치 추정(SLAM) → 추적 → 판단 → 제어.

sim = Simulation(); sim.step() 을 반복하면 20 Hz 로 진행한다. frame() 은 뷰어로 보낼 상태.
"""
import numpy as np

from world import World, LANES
from agents import Ego, Car, Controller, idm, KMH
from sensors import Sensors, to_world
from estimators import EKF, LaneMapper, Tracker

DT = 0.05


class Simulation:
    LOC_SOURCES = ('slam_gps', 'slam', 'gps', 'odom')

    def __init__(self, seed=0, world=None, loc='slam_gps', set_kmh=50.0, n_cars=14, gps_sigma=2.0,
                 dynamic_landmarks=False, filter_dynamic=True, record=False, est_scale=True, pole_spacing=22.0,
                 lane_fusion=True):
        self.w = world or World(seed=seed, pole_spacing=pole_spacing)
        rd = self.w.road
        self.rng = np.random.default_rng(seed + 7)
        self.sens = Sensors(self.w, seed=seed + 1, gps_sigma=gps_sigma)
        s0 = 20.0
        x0, y0 = rd.point(s0, LANES[1])
        h0 = rd.pose(s0)[2]
        self.ego = Ego(x0, y0, h0)
        self.s_true = s0
        self.lap_start = s0
        self.dist = 0.0
        # 다른 차: 같은 방향 두 차로와 반대 방향 두 차로
        # 우리 차로(1)에는 2대, 옆 차로와 반대 방향에는 여러 대
        self.cars = []
        lanes = [1, 1] + [(0, 2, 3)[k % 3] for k in range(n_cars - 2)]
        for k, lane in enumerate(lanes):
            if lane == 1:   # 한 대는 우리 뒤, 한 대는 멀리 앞 (더 빠름)
                s, v0 = (s0 - 40, 13.0) if k == 0 else (s0 + 300, 16.5)
            else:
                s, v0 = s0 + 15 + k * rd.L / n_cars + self.rng.uniform(-10, 10), self.rng.uniform(10.5, 13.5)
            self.cars.append(Car(k, lane, s % rd.L, v0, rd))
        # 세 가지 위치 추정을 동시에 돌린다 (제어에 쓰는 것은 loc 하나)
        # lane_fusion: 카메라 차선 측정(옆 위치, 각도)을 네 방법 모두에 더한다
        self.lane_fusion = lane_fusion
        kw = dict(use_lane=lane_fusion)
        self.est = {
            'odom': EKF(x0, y0, h0, use_lm=False, use_gps=False, name='odom', **kw),
            'gps': EKF(x0, y0, h0, use_lm=False, use_gps=True, name='gps', **kw),
            'slam': EKF(x0, y0, h0, use_lm=True, use_gps=False, filter_dynamic=filter_dynamic, name='slam',
                        est_scale=est_scale, **kw),
            'slam_gps': EKF(x0, y0, h0, use_lm=True, use_gps=True, filter_dynamic=filter_dynamic, name='slam_gps',
                            est_scale=est_scale, **kw),
        }
        self.loc = loc
        self.dynamic_landmarks = dynamic_landmarks
        self.ctrl = Controller(rd, lane=1)
        self.tracker = Tracker()
        self.mapper = LaneMapper()
        self.set_kmh = set_kmh
        self.limit = 50.0
        self.t = 0.0
        self.k = 0
        self.light = None
        self.lead = None
        self.lat_err = 0.0
        self.gps_ok = False
        self.new_map = []
        self.log = [] if record else None
        self.stops = []          # 빨간불에 멈춘 위치와 정지선 사이 거리
        self._stopped_at = None
        self.offroad = False

    # ---------------------------------------------------------------
    def est_pose(self):
        if self.loc == 'truth':     # 실험용: 참 위치로 운전 (모든 추정법이 같은 주행 데이터를 받게)
            return np.array([self.ego.x, self.ego.y, self.ego.th])
        return self.est[self.loc].pose

    def _lead_and_stop(self, s_est, pose):
        """앞차(추적 결과)와 정지선(지도 + 추정 위치)까지의 간격."""
        rd = self.w.road
        gap, dv, lead = None, 0.0, None
        for cid, tr in self.tracker.tracks.items():
            if not tr['fwd']:
                continue
            so, do = rd.project(tr['X'][0], tr['X'][1], s_est)
            if abs(do - LANES[1]) > 1.8:
                continue
            ahead = rd.ds(s_est, so)
            if 0 < ahead < 80:
                g = ahead - 4.7
                h = rd.pose(so)[2]
                v_lead = tr['X'][2] * np.cos(h) + tr['X'][3] * np.sin(h)
                if gap is None or g < gap:
                    gap, dv, lead = g, self.ego.v - v_lead, cid
        stop = None
        if self.light and self.light['state'] != 'green':
            L = self.w.lights[self.light['k']]
            d = rd.ds(s_est, L['stop_s']) - 2.4
            v = self.ego.v
            if d < 85 and (self.light['state'] == 'red' or d > v * v / (2 * 3.0)):
                stop = d
        return gap, dv, lead, stop

    def step(self):
        rd, sens, ego = self.w.road, self.sens, self.ego
        self.t += DT
        self.k += 1
        # ---- 다른 차 (참값으로 움직임) ----
        by_lane = {}
        for c in self.cars:
            by_lane.setdefault(c.lane, []).append(c)
        for c in self.cars:
            lane_cars = by_lane[c.lane]
            gap, dv = None, 0.0
            for o in lane_cars:
                if o is c:
                    continue
                ahead = rd.ds(c.s, o.s) if c.fwd else rd.ds(o.s, c.s)
                if ahead < 80 and (gap is None or ahead - 4.6 < gap):
                    gap, dv = ahead - 4.6, c.v - o.v
            if c.lane == 1:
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
            c.step(DT, gap, dv, stop)
        # ---- 판단과 제어: 지금(t)의 추정 위치로 ----
        pose = self.est_pose()
        delta, s_c, lat = self.ctrl.steer(pose[0], pose[1], pose[2], ego.v)
        gap, dv, self.lead, stop = self._lead_and_stop(s_c, pose)
        v0 = min(self.set_kmh, self.limit) * KMH
        a = idm(ego.v, v0, gap, dv)
        if stop is not None:
            a = min(a, idm(ego.v, v0, max(stop, 0.1), ego.v, s0=0.5))
        ego.step(a, delta, DT)
        s_new, d_true = rd.project(ego.x, ego.y, self.s_true)
        self.dist += rd.ds(self.s_true, s_new) if rd.ds(self.s_true, s_new) < 50 else 0
        self.s_true = s_new
        self.lat_err = d_true - LANES[1]
        if abs(self.lat_err) > 3.5:
            self.offroad = True
        # ---- 센서: 차가 t → t+dt 로 움직인 뒤 측정 → 예측(오도메트리)과 갱신 ----
        v_m, w_m = sens.odometry(ego.v, ego.omega)
        for e in self.est.values():
            e.predict(v_m, w_m, DT)
        if self.k % 20 == 0:                                       # GPS 1 Hz
            z = sens.gps(ego.x, ego.y, self.s_true)
            self.gps_ok = z is not None
            for e in self.est.values():
                e.gps(z)
        if self.k % 2 == 0:                                        # 카메라 인지 10 Hz
            extra = None
            if self.dynamic_landmarks:
                extra = np.array([c.pose()[:2] for c in self.cars])
            obs = sens.landmarks(ego.x, ego.y, ego.th, extra)
            for name in ('slam', 'slam_gps'):
                self.est[name].observe(obs, self.t)
            if self.lane_fusion:
                z = sens.lane_offset(ego.x, ego.y, ego.th, self.s_true)
                for e in self.est.values():
                    e.lane(z, rd)
            pose = self.est_pose()
            dets = sens.vehicles(ego.x, ego.y, ego.th, self.cars)
            self.tracker.update(dets, pose, self.t, 2 * DT)
            self.light = sens.traffic_light(self.s_true, self.t)
            lim = sens.speed_sign(self.s_true)
            if lim:
                self.limit = lim
            if self.k % 10 == 0:                                   # 차선 지도 2 Hz
                Q, cls = sens.lane_points(ego.x, ego.y, ego.th)
                Pm = to_world(Q, *self.est['slam_gps'].pose)
                self.new_map += self.mapper.add(Pm, cls, self.t)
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
            ev = e.X[:2] - [self.ego.x, self.ego.y]
            out[k] = (float(ev @ t), float(ev @ n))
        return out

    def _log_row(self):
        e = self.errors()
        ep = self.error_parts()
        row = dict(t=self.t, x=self.ego.x, y=self.ego.y, th=self.ego.th, v=self.ego.v, s=self.s_true,
                   lat=self.lat_err, gps_ok=self.gps_ok, tunnel=self.w.road.in_tunnel(self.s_true),
                   lap=self.dist / self.w.road.L)
        for k, est in self.est.items():
            row[f'{k}_x'], row[f'{k}_y'], row[f'{k}_th'] = est.X[:3]
            row[f'{k}_err'] = e[k]
            row[f'{k}_lon'], row[f'{k}_lat'] = ep[k]
            row[f'{k}_sig'] = est.pos_sigma()
            row[f'{k}_nlm'] = est.n_lm
        return row

    def frame(self, full_map=False):
        """뷰어로 보내는 한 장면 (세계 좌표는 지도 좌표 = 추정 기준)."""
        ego, pose = self.ego, self.est_pose()
        cars = []
        for cid, tr in self.tracker.tracks.items():
            cars.append([cid, round(tr['X'][0], 2), round(tr['X'][1], 2), round(tr['yaw'], 3),
                         int(cid == self.lead), int(tr['fwd'])])
        lights = []
        light_d = None
        if self.light:
            L = self.w.lights[self.light['k']]
            light_d = round(self.w.road.ds(self.ctrl.s_hint or self.s_true, L['stop_s']), 1)
            lights.append(dict(heads=L['heads'], state=self.light['state'], d=light_d))
        mp = self.new_map
        self.new_map = []
        e = self.errors()
        slam = self.est['slam_gps']
        f = dict(t=round(self.t, 2), loc=self.loc,
                 est=[round(pose[0], 3), round(pose[1], 3), round(pose[2], 4)],
                 true=[round(ego.x, 3), round(ego.y, 3), round(ego.th, 4)],
                 v=round(ego.v * 3.6, 1), steer=round(ego.delta, 3), set=self.set_kmh, limit=self.limit,
                 cars=cars, lights=lights, gps=bool(self.gps_ok), tunnel=bool(self.w.road.in_tunnel(self.s_true)),
                 err={k: round(v, 3) for k, v in e.items()}, sig=round(self.est[self.loc if self.loc in self.est else 'slam_gps'].pos_sigma(), 3),
                 nlm=slam.n_lm, lat=round(self.lat_err, 3), lane=bool(self.lane_fusion),
                 map=[[round(p[0], 2), round(p[1], 2), int(p[3])] for p in mp])
        if full_map:
            P = self.mapper.points()
            f['map'] = [[round(p[0], 2), round(p[1], 2), int(p[2])] for p in P]
        return f
