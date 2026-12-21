"""자율주행 SLAM 심화 탐구 — 분석 기법과 돌발 변수.

    python3 experiments_adv.py            # results/ 에 fig7~fig12, results_adv.json, replay_events.json
    python3 experiments_adv.py --replot   # 저장한 주행 결과(.cache_adv.pkl)로 그림만 다시

실험 7  LiDAR 점유 격자 SLAM: 상관 스캔 정합, 터널(복도)에서 생기는 '앞뒤 미결정' — 공분산의 고유값 분석
실험 8  입자 필터 위치 인식(MCL): 유효 입자 수 neff, 위치 납치에서 스스로 회복하는가
실험 9  센서 시각 맞춤: 카메라 지연 τ 가 만드는 앞뒤 오차 ≈ v·τ, 지연 보정의 효과, 도착 간격(Time Diff) 분포
실험 10 차로 배정(LaneNet 처럼)과 필터 일관성: 거리별 배정 정확도, 각도 오차의 지렛대 효과, NEES 검정
실험 11 돌발 변수 ① 보행자 뛰어듦: 속도 · 노면 마찰 · 반응 지연 → 충돌 속도 (물리 모형과 시뮬레이션 비교)
실험 12 돌발 변수 ② 빙판(바퀴 헛돎), 햇빛 눈부심(카메라 상실), GPS 속임, 공사 구간(지도 변화)
"""
import json
import os
import pickle
import sys
import time
from multiprocessing import Pool

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np  # noqa: E402

import experiments as base  # noqa: E402  (그림 양식, 색, 도구 함수)
from experiments import C, save, arr, plt, _shade, _jsonable, LAPS  # noqa: E402
from sim import Simulation  # noqa: E402
from world import World, LANES  # noqa: E402
from events import impact_speed, stopping, MU_DRY  # noqa: E402

OUT = base.OUT
G = 9.81


# =====================================================================================
def run(kw):
    kw = dict(kw)
    laps = kw.pop('laps', LAPS)
    t_max = kw.pop('t_max', 600.0)
    keep_grid = kw.pop('keep_grid', False)
    w = World(seed=kw.get('seed', 0))
    s = Simulation(record=True, world=w, **kw)
    while s.dist < laps * w.road.L and s.t < t_max:
        s.step()
    out = dict(log=s.log, t=s.t, dist=s.dist, offroad=s.offroad, collisions=s.scn.collisions,
               ped_first=s.ped_first, min_ttc=float(s.min_ttc), max_decel=s.max_decel, events=s.scn.log,
               lane_changes=s.lane_change_log, cone_min_gap=float(s.cone_min_gap),
               lane_stats={k: v.tolist() for k, v in s.lane_stats.items()} if s.lane_stats else None,
               stats={k: dict(getattr(e, 'stats', {})) for k, e in s.est.items()},
               spoof_t={k: getattr(e, 'spoof_t', None) for k, e in s.est.items()},
               arrivals={k: list(v) for k, v in s.arrivals.items()}, blind_light=s.blind_light_events,
               stops=s.stops, cones=s.scn.cones.tolist())
    if keep_grid and s.grids:
        g = s.grids['fusion'] if 'fusion' in s.grids else next(iter(s.grids.values()))
        out['grid'] = dict(L=g.L.astype(np.float16), x0=g.x0, y0=g.y0, res=g.res,
                           snap=None if s.occ_snap is None else s.occ_snap.astype(np.float16))
        out['walls'] = w.walls
    if s.pf is not None:
        out['pf_injected'] = s.pf.n_injected
    return out


def rms(x):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else None


# =====================================================================================
def jobs_all(seeds):
    J = {}
    rd = World().road
    for sd in seeds:
        J[('a1', sd)] = dict(seed=sd, loc='truth', lane_fusion=False, lidar=('lidar',), keep_grid=(sd == 0))
        for inj in (True, False):
            J[('a2', sd, inj)] = dict(seed=sd, loc='truth', pf=True, pf_inject=inj, lane_fusion=True, laps=1.6,
                                      events=[dict(type='kidnap', t=70.0, dx=32.0, dy=-24.0,
                                                   targets=['pf', 'slam_gps'])])
        J[('a4', sd)] = dict(seed=sd, loc='truth', lane_fusion=False, lane_stats=True)
        for adp in (False, True):
            J[('ice', sd, adp)] = dict(seed=sd, loc='truth', lane_fusion=False, adaptive=adp,
                                       events=[dict(type='ice', s0=170.0, s1=290.0, mu=0.15, slip=0.08)])
    for tau in (0.0, 0.05, 0.1, 0.2, 0.3):
        for comp in ((True,) if tau == 0 else (True, False)):
            J[('a3', tau, comp)] = dict(seed=0, loc='truth', lane_fusion=True, cam_latency=tau,
                                        cam_jitter=0.01 if tau else 0.0, latency_comp=comp, laps=1)
    for kmh in (20, 30, 40, 50):
        for mu in (0.8, 0.3):
            for react in (0.3, 1.0):
                ev = [dict(type='pedestrian', s=250.0, lap=1, trigger=28.0, speed=2.5)]
                if mu < MU_DRY:
                    ev.append(dict(type='ice', s0=150.0, s1=280.0, mu=mu, slip=0.0))
                J[('ped', kmh, mu, react)] = dict(seed=0, loc='truth', events=ev, s_start=180.0, v_init=kmh / 3.6,
                                                  set_kmh=kmh, react=react, n_cars=2, t_max=13.0)
    for sd in seeds[:2]:
        glare = [dict(type='glare', s=rd.tunnel[1], dur=6.0, lap=1), dict(type='glare', s=rd.starts[6] + 5, dur=6.0, lap=1)]
        J[('glare', sd, 'cam')] = dict(seed=sd, loc='slam_gps', events=glare, laps=1)
        J[('glare', sd, 'lidar')] = dict(seed=sd, loc='fusion', lidar=('fusion',), events=glare, laps=1)
        for mon in (False, True):
            J[('spoof', sd, mon)] = dict(seed=sd, loc='truth', gps_monitor=mon, laps=1,
                                         events=[dict(type='spoof', t0=30.0, rate=0.5, max=50.0, dir=(0.6, 0.8))])
    J[('constr', 0)] = dict(seed=0, loc='fusion', lidar=('fusion',), keep_grid=True,
                            events=[dict(type='construction', s=200.0, len=48.0, lap=2)])
    return J


def scenario_events(rd):
    """뷰어 재생용 종합 돌발 시나리오 (두 바퀴)."""
    return [dict(type='pedestrian', s=480.0, lap=1, trigger=26.0, speed=2.5),
            dict(type='glare', s=rd.tunnel[1], dur=5.0, lap=1),
            dict(type='ice', s0=rd.starts[6] + 20, s1=rd.starts[6] + 110, mu=0.15, slip=0.08),
            dict(type='spoof', t0=150.0, rate=0.5, max=40.0, dir=(0.6, 0.8)),
            dict(type='construction', s=200.0, len=48.0, lap=2),
            dict(type='cutin', s=rd.starts[4] + 20, lap=2),
            dict(type='kidnap', t=60.0, dx=30.0, dy=-20.0, targets=['pf'])]


# =====================================================================================
def main():
    os.makedirs(OUT, exist_ok=True)
    t0 = time.time()
    seeds = [0, 1, 2]
    J = jobs_all(seeds)
    keys = list(J)
    cache = os.path.join(OUT, '.cache_adv.pkl')
    if '--replot' in sys.argv and os.path.exists(cache):
        with open(cache, 'rb') as f:
            R = pickle.load(f)
    else:
        print(f'심화 실험 {len(keys)}판을 병렬로 실행합니다...', flush=True)
        order = sorted(keys, key=lambda k: -(('lidar' in J[k].get('lidar', ())) or ('fusion' in J[k].get('lidar', ()))))
        with Pool(os.cpu_count() or 2) as pool:
            outs = pool.map(run, [J[k] for k in order], chunksize=1)
        R = dict(zip(order, outs))
        with open(cache, 'wb') as f:
            pickle.dump(R, f)
    rd = World().road
    res = {}
    res['e7_lidar'] = fig_lidar(R, seeds, rd)
    res['e8_pf'] = fig_pf(R, seeds)
    res['e9_latency'] = fig_latency(R)
    res['e10_lane_nees'] = fig_lane(R, seeds)
    res['e11_pedestrian'] = fig_ped(R)
    res['e12_events'] = fig_events(R, seeds, rd)
    res['total_time_s'] = time.time() - t0
    with open(os.path.join(OUT, 'results_adv.json'), 'w') as f:
        json.dump(res, f, ensure_ascii=False, indent=1, default=_jsonable)
    print(json.dumps(res, ensure_ascii=False, indent=1, default=_jsonable)[:9000])
    if '--replot' not in sys.argv or '--replay' in sys.argv:
        print('돌발 시나리오 재생 파일을 만듭니다...', flush=True)
        export_events_replay()
    print(f'완료: {time.time() - t0:.0f} 초')


# =====================================================================================
def fig_lidar(R, seeds, rd):
    """실험 7: LiDAR 점유 격자 SLAM 과 터널의 복도 문제."""
    out = {}
    for name in ('odom', 'slam', 'lidar'):
        lon_o, lat_o, lon_t, lat_t = [], [], [], []
        for sd in seeds:
            lg = R[('a1', sd)]['log']
            tun = arr(lg, 'tunnel').astype(bool)
            lo, la = arr(lg, f'{name}_lon'), arr(lg, f'{name}_lat')
            lon_o += list(lo[~tun]); lat_o += list(la[~tun]); lon_t += list(lo[tun]); lat_t += list(la[tun])
        out[name] = dict(open_lon=rms(lon_o), open_lat=rms(lat_o), tunnel_lon=rms(lon_t), tunnel_lat=rms(lat_t),
                         rmse=rms(np.hypot(lon_o + lon_t, lat_o + lat_t)))
    sl, st, so = [], [], []
    for sd in seeds:
        lg = R[('a1', sd)]['log']
        tun = arr(lg, 'tunnel').astype(bool)
        a, b = arr(lg, 'lidar_sm_lon'), arr(lg, 'lidar_sm_lat')
        sl.append(np.nanmean(a[tun] / b[tun]))
        so.append(np.nanmean(a[~tun] / b[~tun]))
        st.append(np.nanmean(arr(lg, 'lidar_sm_score')))
    out['sigma_ratio_lon_over_lat'] = dict(open=float(np.mean(so)), tunnel=float(np.mean(sl)))
    out['match_score_mean'] = float(np.mean(st))
    out['scan_matches'] = R[('a1', 0)]['stats']['lidar']

    fig = plt.figure(figsize=(16, 5.2))
    ax = fig.add_subplot(1, 3, 1)
    g = R[('a1', 0)]['grid']
    Lg = g['L'].astype(float)
    p = 1 - 1 / (1 + np.exp(Lg))
    ext = [g['x0'], g['x0'] + Lg.shape[1] * g['res'], g['y0'], g['y0'] + Lg.shape[0] * g['res']]
    ax.imshow(1 - p, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1, interpolation='nearest')
    lg = R[('a1', 0)]['log']
    ax.plot(arr(lg, 'lidar_x'), arr(lg, 'lidar_y'), color=C['blue'], lw=0.8, label='LiDAR SLAM 경로')
    ax.set_xlim(-230, 230)
    ax.set_ylim(-165, 165)
    ax.set_aspect('equal')
    ax.grid(False)
    ax.set_title('점유 격자 지도 (검정: 물체, 흰색: 빈 공간)')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.legend(frameon=False, fontsize=8, loc='center')
    ax2 = fig.add_subplot(1, 3, 2)
    t = arr(lg, 't')
    tun = arr(lg, 'tunnel').astype(bool)
    _shade(ax2, t, tun, '터널 (평행한 벽)')
    ax2.plot(t, arr(lg, 'lidar_sm_lon'), '.', ms=2, color=C['orange'], label='σ 앞뒤 (도로 방향)')
    ax2.plot(t, arr(lg, 'lidar_sm_lat'), '.', ms=2, color=C['blue'], label='σ 옆 (도로를 가로질러)')
    ax2.set_yscale('log')
    ax2.set_xlabel('시간 (s)')
    ax2.set_ylabel('스캔 정합의 불확실성 σ (m)')
    ax2.set_title('스캔 정합 공분산: 터널에서 앞뒤 방향이 안 정해짐')
    ax2.legend(frameon=False, fontsize=8.5, loc='upper left', markerscale=5)
    ax3 = fig.add_subplot(1, 3, 3)
    names = [('odom', '추측 항법', C['red']), ('slam', '카메라 SLAM', C['aqua']), ('lidar', 'LiDAR SLAM', C['blue'])]
    xs = np.arange(4)
    labels = ['앞뒤\n(터널 밖)', '옆\n(터널 밖)', '앞뒤\n(터널)', '옆\n(터널)']
    for i, (n, lab, col) in enumerate(names):
        v = [out[n]['open_lon'], out[n]['open_lat'], out[n]['tunnel_lon'], out[n]['tunnel_lat']]
        ax3.bar(xs + (i - 1) * 0.27, v, 0.25, color=col, label=lab)
    ax3.set_yscale('log')
    ax3.set_xticks(xs)
    ax3.set_xticklabels(labels, fontsize=9)
    ax3.set_ylabel('위치 오차 RMS (m, 로그)')
    ax3.set_title(f'오차 벡터의 성분 ({len(seeds)}회, GPS·차선 없이)')
    ax3.legend(frameon=False, fontsize=8.5)
    ax3.grid(axis='x', visible=False)
    save(fig, 'fig7_lidar.png')
    return out


def fig_pf(R, seeds):
    """실험 8: 입자 필터와 위치 납치."""
    out = {}
    T_K = 70.0
    for inj in (True, False):
        rec, final = [], []
        for sd in seeds:
            lg = R[('a2', sd, inj)]['log']
            t, e = arr(lg, 't'), arr(lg, 'pf_err')
            after = t > T_K + 0.5
            ok = np.flatnonzero(after & (e < 1.5))
            # 회복 시간: 납치 뒤 오차가 1.5 m 아래로 내려와 그 뒤 10 초 동안 유지된 첫 순간
            tr = None
            for i in ok:
                j = (t >= t[i]) & (t < t[i] + 10)
                if np.all(e[j] < 3.0):
                    tr = float(t[i] - T_K)
                    break
            rec.append(tr)
            final.append(float(np.median(e[t > t[-1] - 20])))
        out['inject' if inj else 'no_inject'] = dict(recovery_s=rec, final_err_median=final)
    pre = [float(rms(arr(R[('a2', sd, True)]['log'], 'pf_err')[arr(R[('a2', sd, True)]['log'], 't') < T_K]))
           for sd in seeds]
    ekf = [float(np.median(arr(R[('a2', sd, True)]['log'], 'slam_gps_err')[arr(R[('a2', sd, True)]['log'], 't') > 150]))
           for sd in seeds]
    out['pf_rmse_before_kidnap'] = pre
    out['ekf_slam_gps_err_late'] = ekf
    out['injected'] = [R[('a2', sd, True)]['pf_injected'] for sd in seeds]
    fig, ax = plt.subplots(1, 2, figsize=(14, 4.2))
    lg = R[('a2', 0, True)]['log']
    lg2 = R[('a2', 0, False)]['log']
    t = arr(lg, 't')
    ax[0].plot(t, arr(lg, 'pf_err'), color=C['violet'], label='입자 필터 + 새 입자 뿌리기 (Augmented MCL)')
    ax[0].plot(arr(lg2, 't'), arr(lg2, 'pf_err'), color=C['ink2'], label='입자 필터 (뿌리기 없음)')
    ax[0].plot(t, arr(lg, 'slam_gps_err'), color=C['blue'], label='EKF-SLAM + GPS (가우스 하나)')
    ax[0].axvline(T_K, color=C['red'], ls='--', lw=1)
    ax[0].text(T_K + 2, 0.045, ' 위치 납치 (40 m)', color=C['red'], fontsize=9)
    ax[0].set_yscale('log')
    ax[0].set_ylim(0.03, 200)
    ax[0].set_xlabel('시간 (s)')
    ax[0].set_ylabel('위치 오차 (m, 로그)')
    ax[0].set_title('납치된 뒤 스스로 회복하는가')
    ax[0].legend(frameon=False, fontsize=8.5, loc='center right')
    ne = arr(lg, 'pf_neff')
    ax[1].plot(t, ne, color=C['violet'], lw=0.5, alpha=0.35)
    ax[1].plot(t, np.convolve(ne, np.ones(25) / 25, 'same'), color=C['violet'], lw=1.6, label='유효 입자 수 neff (2.5 s 평균)')
    inj = arr(lg, 'pf_inject')
    ax[1].bar(t[inj > 0], inj[inj > 0], width=0.3, color=C['orange'], label='새로 뿌린 입자 수')
    ax[1].axhline(200, color=C['ink2'], ls=':', lw=1)
    ax[1].text(t[-1], 195, '재표본 문턱 N/2 ', ha='right', va='top', fontsize=8.5, color=C['ink'])
    ax[1].axvline(T_K, color=C['red'], ls='--', lw=1)
    ax[1].set_xlabel('시간 (s)')
    ax[1].set_ylabel('입자 수 (N = 400)')
    ax[1].set_title('유효 입자 수 neff = 1 / Σ w² 와 입자 뿌리기')
    ax[1].legend(frameon=False, fontsize=8.5, loc='lower right')
    save(fig, 'fig8_pf.png')
    return out


def fig_latency(R):
    """실험 9: 카메라 지연과 시각 맞춤."""
    out = {}
    taus = (0.0, 0.05, 0.1, 0.2, 0.3)
    vbar = None
    for tau in taus:
        for comp in ((True,) if tau == 0 else (True, False)):
            lg = R[('a3', tau, comp)]['log']
            v = arr(lg, 'v')
            mv = v > 3
            lo = arr(lg, 'slam_gps_lon')
            out[f'{tau}_{"comp" if comp else "raw"}'] = dict(lon_mean=float(np.mean(lo[mv])), lon_rmse=rms(lo[mv]),
                                                             err_rmse=rms(arr(lg, 'slam_gps_err')),
                                                             lat_rmse=rms(arr(lg, 'slam_gps_lat')),
                                                             slope=float(np.polyfit(v[mv], lo[mv], 1)[0]))
            if tau == 0:
                vbar = float(np.mean(v[mv]))
    out['v_mean'] = vbar
    fig, ax = plt.subplots(1, 2, figsize=(13.5, 4.1))
    tt = np.array(taus)
    raw = [out['0.0_comp']['lon_mean']] + [out[f'{t}_raw']['lon_mean'] for t in taus[1:]]
    cmp_ = [out[f'{t}_comp']['lon_mean'] for t in taus]
    ax[0].plot(tt * 1000, raw, '-o', color=C['red'], label='보정 없음 (늦게 온 측정을 지금 것으로)')
    ax[0].plot(tt * 1000, cmp_, '-o', color=C['blue'], label='지연 보정 (찍은 순간의 자세로 되돌려 적용)')
    ax[0].plot(tt * 1000, -vbar * tt, ':', color=C['ink'], label=f'이론: -v·τ (평균 속도 v = {vbar:.1f} m/s)')
    ax[0].axhline(0, color=C['ink2'], lw=0.6)
    ax[0].set_xlabel('카메라 지연 τ (ms)')
    ax[0].set_ylabel('앞뒤 오차의 평균 e·t (m)')
    ax[0].set_title('지연 → 추정이 늘 뒤처진다 (EKF-SLAM+GPS+차선)')
    ax[0].legend(frameon=False, fontsize=8.5, loc='lower left')
    arrv = np.array(R[('a3', 0.1, True)]['arrivals']['camera'])
    dt = np.diff(arrv) * 1000
    arrl = np.array(R[('a1', 0)]['arrivals']['lidar'])
    dl = np.diff(arrl) * 1000
    ax[1].hist(dt, bins=25, color=C['aqua'], alpha=0.85, label=f'카메라 (지연 100±10 ms): σ = {dt.std():.1f} ms')
    ax[1].hist(dl, bins=25, color=C['violet'], alpha=0.85, label=f'LiDAR (5 Hz): σ = {dl.std():.1f} ms')
    ax[1].set_xlabel('메시지 도착 간격 Time Diff (ms)')
    ax[1].set_ylabel('개수 (최근 60개)')
    ax[1].set_title('센서 도착 간격의 흔들림 (rostopic hz 처럼)')
    ax[1].legend(frameon=False, fontsize=8.5)
    out['camera_interval_ms'] = dict(mean=float(dt.mean()), sd=float(dt.std()))
    out['lidar_interval_ms'] = dict(mean=float(dl.mean()), sd=float(dl.std()))
    save(fig, 'fig9_latency.png')
    return out


def fig_lane(R, seeds):
    """실험 10: 차로 배정 정확도(거리별)와 NEES 일관성 검정."""
    out = {}
    from sim import LANE_BINS
    mids = (LANE_BINS[:-1] + LANE_BINS[1:]) / 2
    names = [('odom', '추측 항법', C['red']), ('gps', 'GPS + 오도메트리', C['yellow']),
             ('slam', 'EKF-SLAM', C['aqua']), ('slam_gps', 'EKF-SLAM + GPS', C['blue'])]
    acc = {}
    for n, _, _ in names:
        S = np.sum([np.array(R[('a4', sd)]['lane_stats'][n]) for sd in seeds], 0)
        acc[n] = (S[:, 0] / np.maximum(S[:, 1], 1)).tolist()
        th = np.concatenate([np.abs(np.degrees(((arr(R[('a4', sd)]['log'], f'{n}_th') - arr(R[('a4', sd)]['log'], 'th')
                                                + np.pi) % (2 * np.pi) - np.pi))) for sd in seeds])
        out[n] = dict(acc_by_range=acc[n], heading_err_rms_deg=rms(th),
                      lat_err_rms=rms(np.concatenate([arr(R[('a4', sd)]['log'], f'{n}_lat') for sd in seeds])))
    out['range_bins'] = LANE_BINS.tolist()
    # NEES: 정상이면 E[NEES] = 2 (위치 2차원). 여러 판 평균의 95 % 구간으로 검정
    nees = {}
    for n in ('gps', 'slam', 'slam_gps'):
        V = np.concatenate([arr(R[('a4', sd)]['log'], f'{n}_nees') for sd in seeds])
        nees[n] = dict(mean=float(np.mean(V)), median=float(np.median(V)), frac_in_95=float(np.mean(V < 5.99)))
    out['nees'] = nees
    fig, ax = plt.subplots(1, 2, figsize=(14, 4.2))
    for n, lab, col in names:
        ax[0].plot(mids, np.array(acc[n]) * 100, '-o', color=col, label=f'{lab} (각도 오차 {out[n]["heading_err_rms_deg"]:.2f}°)')
    ax[0].set_ylim(0, 102)
    ax[0].set_xlabel('검출한 차까지 거리 (m)')
    ax[0].set_ylabel('차로를 맞게 배정한 비율 (%)')
    ax[0].set_title('멀수록 각도 오차가 옆 오차로 커진다: δy ≈ r·δθ')
    ax[0].legend(frameon=False, fontsize=8.5, loc='lower left')
    for n, lab, col in names[1:]:
        V = arr(R[('a4', 0)]['log'], f'{n}_nees')
        k = 50
        Vm = np.convolve(V, np.ones(k) / k, mode='valid')
        ax[1].plot(arr(R[('a4', 0)]['log'], 't')[k - 1:], Vm, color=col, lw=1.2, label=lab)
    ax[1].axhline(2, color=C['ink'], lw=1)
    ax[1].axhspan(2 * 0.74, 2 * 1.30, color=C['grid'], alpha=0.8, lw=0, label='5 초 평균의 95 % 구간 (일관된 필터)')
    ax[1].set_yscale('log')
    ax[1].set_xlabel('시간 (s)')
    ax[1].set_ylabel('NEES = e·P^(-1)·e (5 초 이동 평균)')
    ax[1].set_title('필터가 자기 오차를 정직하게 아는가 (기대값 2)')
    ax[1].legend(frameon=False, fontsize=8.5, loc='upper left')
    save(fig, 'fig10_lane_nees.png')
    return out


def fig_ped(R):
    """실험 11: 보행자 뛰어듦 — 물리 모형과 시뮬레이션."""
    out = []
    for kmh in (20, 30, 40, 50):
        for mu in (0.8, 0.3):
            for react in (0.3, 1.0):
                o = R[('ped', kmh, mu, react)]
                pf = o['ped_first']
                col = o['collisions']
                th = impact_speed(pf['v'], mu, react + 0.1, pf['gap']) if pf else None
                out.append(dict(kmh=kmh, mu=mu, react=react, seen_gap=pf['gap'] if pf else None,
                                v_seen=pf['v'] if pf else None, impact_kmh=col[0]['v'] * 3.6 if col else 0.0,
                                theory_kmh=th * 3.6 if th is not None else None, min_ttc=o['min_ttc'],
                                max_decel=o['max_decel']))
    fig, ax = plt.subplots(1, 2, figsize=(14, 4.4))
    V = np.linspace(10, 60, 200)
    D = float(np.mean([o['seen_gap'] for o in out]))
    combos = [(0.8, 0.3, C['blue'], '마른 길, 자율주행 반응 0.3 s'), (0.8, 1.0, C['aqua'], '마른 길, 사람 반응 1.0 s'),
              (0.3, 0.3, C['orange'], '젖은·언 길 μ=0.3, 0.3 s'), (0.3, 1.0, C['red'], '젖은·언 길 μ=0.3, 1.0 s')]
    for mu, react, col, lab in combos:
        y = [impact_speed(v / 3.6, mu, react + 0.1, D) * 3.6 for v in V]
        ax[0].plot(V, y, color=col, label=lab)
        pts = [o for o in out if o['mu'] == mu and o['react'] == react]
        ax[0].plot([o['v_seen'] * 3.6 for o in pts], [o['impact_kmh'] for o in pts], 'o', color=col, mfc='white', mew=1.6)
    ax[0].plot([], [], 'o', color=C['ink'], mfc='white', label='시뮬레이션 (AEB 작동)')
    ax[0].axvline(30, color=C['ink2'], ls=':', lw=1)
    ax[0].text(30.5, 50, '어린이 보호구역\n제한 30 km/h', fontsize=8.5, color=C['ink'])
    ax[0].set_xlabel('달리던 속도 (km/h)')
    ax[0].set_ylabel('충돌 속도 (km/h)')
    ax[0].set_title(f'보행자가 {D:.0f} m 앞에서 보였을 때')
    ax[0].legend(frameon=False, fontsize=8.2, loc='upper left')
    speeds = np.array([30, 50])
    for k, (mu, lab) in enumerate(((0.8, 'μ=0.8 (마른 길)'), (0.3, 'μ=0.3 (젖은·언 길)'))):
        for j, (react, hatch) in enumerate(((0.3, None), (1.0, '//'))):
            x = np.arange(2) + (k * 2 + j) * 0.2 - 0.3
            rdist = speeds / 3.6 * (react + 0.1)
            bdist = (speeds / 3.6) ** 2 / (2 * mu * G)
            ax[1].bar(x, rdist, 0.18, color=C['ink2'], hatch=hatch, edgecolor='white', lw=0,
                      label='반응 거리 v·τ' if k == j == 0 else None)
            ax[1].bar(x, bdist, 0.18, bottom=rdist, color=[C['blue'], C['red']][k], hatch=hatch, edgecolor='white',
                      lw=0, label=f'제동 거리 v²/(2μg), {lab}' if j == 0 else None)
    ax[1].axhline(D, color=C['ink'], ls='--', lw=1)
    ax[1].text(1.45, D + 1, f'보인 거리 {D:.0f} m', ha='right', fontsize=8.5)
    ax[1].set_xticks([0, 1])
    ax[1].set_xticklabels(['30 km/h', '50 km/h'])
    ax[1].set_ylabel('멈추는 데 필요한 거리 (m)')
    ax[1].set_title('정지 거리 = 반응 거리 + 제동 거리 (빗금: 반응 1.0 s)')
    ax[1].legend(frameon=False, fontsize=8.2, loc='upper left')
    ax[1].grid(axis='x', visible=False)
    save(fig, 'fig11_pedestrian.png')
    return dict(runs=out, seen_gap_mean=D,
                energy_ratio_50_30=(50 / 30) ** 2)


def fig_events(R, seeds, rd):
    """실험 12: 빙판, 눈부심, GPS 속임, 공사 구간."""
    out = {}
    fig, ax = plt.subplots(2, 2, figsize=(14.5, 9))
    # ---- 빙판: 바퀴 헛돎 → 바퀴 배율 k 의 적응 ----
    ice = {}
    for adp in (False, True):
        lon_in, lon_after, kk = [], [], []
        for sd in seeds:
            lg = R[('ice', sd, adp)]['log']
            s_ = arr(lg, 's')
            lap = arr(lg, 'lap')
            inz = (s_ > 170) & (s_ < 290)
            after = (s_ > 290) & (s_ < 400)
            lon_in.append(rms(arr(lg, 'slam_lon')[inz]))
            lon_after.append(rms(arr(lg, 'slam_lon')[after]))
            kk.append(arr(lg, 'slam_k'))
        ice['adaptive' if adp else 'fixed'] = dict(lon_rmse_on_ice=float(np.mean(lon_in)),
                                                   lon_rmse_after=float(np.mean(lon_after)),
                                                   adapt_events=[R[('ice', sd, adp)]['stats']['slam']['adapt'] for sd in seeds])
    out['ice'] = ice
    a = ax[0, 0]
    for adp, col, lab in ((False, C['red'], '보통 EKF-SLAM'), (True, C['blue'], '혁신 기반 적응 EKF-SLAM')):
        lg = R[('ice', 0, adp)]['log']
        a.plot(arr(lg, 't'), arr(lg, 'slam_lon'), color=col, lw=1.2, label=lab)
    lg = R[('ice', 0, True)]['log']
    s_ = arr(lg, 's')
    _shade(a, arr(lg, 't'), (s_ > 170) & (s_ < 290), '빙판 (바퀴 8 % 헛돎)')
    a.plot(arr(lg, 't'), arr(lg, 'odom_lon') / 10, color=C['ink2'], lw=0.8, ls=':', label='추측 항법 ÷ 10')
    a.axhline(0, color=C['ink2'], lw=0.6)
    a.set_ylim(-16, 6)
    a.set_xlim(0, 125)
    a.text(0.98, 0.70, f"빙판 뒤 100 m 앞뒤 RMS: 보통 {ice['fixed']['lon_rmse_after']:.1f} m → 적응 {ice['adaptive']['lon_rmse_after']:.1f} m",
           transform=a.transAxes, ha='right', fontsize=9, color=C['ink'])
    a.set_xlabel('시간 (s)')
    a.set_ylabel('앞뒤 오차 e·t (m)')
    a.set_title('빙판: 바퀴 속도계가 거짓말할 때 (GPS·차선 없이)')
    a.legend(frameon=False, fontsize=8, loc='upper left', ncol=2)
    # ---- 눈부심: 카메라 6 초 상실 ----
    gl = {}
    for mode in ('cam', 'lidar'):
        dev, err_g, stop_ok = [], [], []
        for sd in seeds[:2]:
            lg = R[('glare', sd, mode)]['log']
            b = arr(lg, 'blind').astype(bool)
            loc = 'slam_gps' if mode == 'cam' else 'fusion'
            dev.append(float(np.max(np.abs(arr(lg, 'lat')[b]))) if b.any() else None)
            e = arr(lg, f'{loc}_err')
            err_g.append(float(np.max(e[b]) - e[np.flatnonzero(b)[0] - 1]) if b.any() else None)
        gl[mode] = dict(max_lat_dev_blind=dev, err_growth_blind=err_g,
                        blind_light_steps=[R[('glare', sd, mode)]['blind_light'] for sd in seeds[:2]])
    out['glare'] = gl
    a = ax[0, 1]
    for mode, col, lab in (('cam', C['orange'], '카메라 + GPS 만 (EKF-SLAM+GPS 로 운전)'),
                           ('lidar', C['blue'], '+ LiDAR 스캔 정합 (융합으로 운전)')):
        lg = R[('glare', 0, mode)]['log']
        a.plot(arr(lg, 't'), arr(lg, f'{"slam_gps" if mode == "cam" else "fusion"}_err'), color=col, lw=1.2, label=lab)
    lg = R[('glare', 0, 'cam')]['log']
    _shade(a, arr(lg, 't'), arr(lg, 'tunnel').astype(bool), '터널 (GPS 없음)', color=C['blue'], alpha=0.08)
    _shade(a, arr(lg, 't'), arr(lg, 'blind').astype(bool), '카메라 눈부심 (6 s × 2번)', color=C['yellow'], alpha=0.3)
    a.set_yscale('log')
    a.set_xlabel('시간 (s)')
    a.set_ylabel('운전에 쓰는 위치의 오차 (m)')
    a.set_title('햇빛 눈부심: 카메라가 꺼지면 무엇이 버티나')
    a.legend(frameon=False, fontsize=8, loc='upper left')
    # ---- GPS 속임 ----
    sp = {}
    for mon in (False, True):
        sp['monitor' if mon else 'no_monitor'] = {
            n: dict(max_err=[float(np.max(arr(R[('spoof', sd, mon)]['log'], f'{n}_err'))) for sd in seeds[:2]],
                    detect_t=[R[('spoof', sd, mon)]['spoof_t'][n] for sd in seeds[:2]])
            for n in ('gps', 'slam_gps')}
    out['spoof'] = sp
    a = ax[1, 0]
    for mon, ls in ((False, '-'), (True, '--')):
        lg = R[('spoof', 0, mon)]['log']
        for n, col, lab in (('gps', C['yellow'], 'GPS+오도메트리'), ('slam_gps', C['blue'], 'EKF-SLAM+GPS')):
            a.plot(arr(lg, 't'), arr(lg, f'{n}_err'), ls=ls, color=col, lw=1.3,
                   label=f'{lab}, {"창 χ² 검사" if mon else "검사 없음"}')
            dt_ = R[('spoof', 0, mon)]['spoof_t'][n]
            if dt_:
                a.plot([dt_], [np.interp(dt_, arr(lg, 't'), arr(lg, f'{n}_err'))], 'v', color=col, ms=9)
    a.axvline(30, color=C['red'], ls=':', lw=1)
    a.text(30.5, 0.93, ' 속임 시작 (0.5 m/s 로 끌고 감)', color=C['red'], fontsize=8.5, transform=a.get_xaxis_transform())
    a.set_yscale('log')
    a.set_xlabel('시간 (s)')
    a.set_ylabel('위치 오차 (m)')
    a.set_title('GPS 속임: ▼ = 속임을 알아챈 순간')
    a.legend(frameon=False, fontsize=7.8, loc='lower right', ncol=2)
    # ---- 공사 구간: 지도 변화 감지 ----
    o = R[('constr', 0)]
    g = o['grid']
    now, snap = g['L'].astype(float), g['snap'].astype(float)
    new = (now > 0.6) & (snap < -0.3)
    gone = (snap > 0.6) & (now < -0.3)
    out['construction'] = dict(new_cells=int(new.sum()), removed_cells=int(gone.sum()), lane_changes=o['lane_changes'],
                               cone_min_gap=o['cone_min_gap'], collisions=o['collisions'], offroad=o['offroad'],
                               cones=len(o['cones']))
    a = ax[1, 1]
    occ = (now > 0.6).astype(float)
    ext = [g['x0'], g['x0'] + now.shape[1] * g['res'], g['y0'], g['y0'] + now.shape[0] * g['res']]
    a.imshow(np.where(occ > 0, 0.25, 1.0), origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1, interpolation='nearest')
    iy, ix = np.nonzero(new)
    a.plot(g['x0'] + (ix + 0.5) * g['res'], g['y0'] + (iy + 0.5) * g['res'], 's', ms=4, color=C['red'], label=f'새로 생긴 물체 (지도 변화, {int(new.sum())} 칸)', zorder=3)
    iy, ix = np.nonzero(gone)
    a.plot(g['x0'] + (ix + 0.5) * g['res'], g['y0'] + (iy + 0.5) * g['res'], 's', ms=2, color=C['aqua'], label='사라진 물체')
    lg = o['log']
    lap = arr(lg, 'lap')
    m2 = lap > 1
    a.plot(arr(lg, 'x')[m2], arr(lg, 'y')[m2], color=C['blue'], lw=1.4, label='2바퀴째 주행 경로 (차로 변경)')
    cz = np.array(o['cones'])[:, :2]
    cx, cy = cz.mean(0)
    a.plot(cz[:, 0], cz[:, 1] - 1.6, '^', ms=5, mfc='none', mec=C['orange'], mew=1.2, label='라바콘 (참 위치, 1.6 m 아래에 표시)')
    span = max(np.ptp(cz[:, 0]), np.ptp(cz[:, 1])) / 2 + 22
    a.set_xlim(cx - span, cx + span)
    a.set_ylim(cy - span * 0.55, cy + span * 0.55)
    a.set_aspect('equal')
    a.grid(False)
    a.set_xlabel('x (m)')
    a.set_ylabel('y (m)')
    a.set_title('공사 구간: 첫 바퀴 지도와 비교해 바뀐 곳 찾기')
    a.legend(frameon=False, fontsize=8, loc='upper left')
    fig.tight_layout()
    save(fig, 'fig12_events.png')
    return out


# =====================================================================================
def export_events_replay(seed=0):
    """돌발 상황 종합 시나리오 재생 파일 (뷰어 ?replay=events)."""
    w = World(seed=seed)
    s = Simulation(seed=seed, world=w, loc='fusion', lidar=('fusion',), pf=True, events=scenario_events(w.road),
                   record=False, gps_monitor=True, adaptive=True)
    frames = []
    first = True
    while s.dist < 2 * w.road.L and s.t < 420:
        s.step()
        if s.k % 2 == 0:
            frames.append(s.frame(full_map=first))
            first = False
    static = s.static()
    static.update(landmarks=s.est['slam_gps'].landmarks().round(2).tolist(), stops=s.stops,
                  events=[(round(t, 1), k, m) for t, k, m in s.scn.log])
    with open(os.path.join(OUT, 'replay_events.json'), 'w') as f:
        json.dump(dict(static=static, frames=frames), f, separators=(',', ':'), default=_jsonable)
    print('재생 프레임', len(frames), '사건', len(s.scn.log))


if __name__ == '__main__':
    main()
