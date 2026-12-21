"""자율주행 SLAM 탐구 — 전체 실험.

    python3 experiments.py           # results/ 에 그림, results.json, drive_log.csv(엑셀용), replay.json(뷰어용)
    python3 experiments.py --quick   # 반복 수를 줄여 빠르게

실험 1  위치 추정 방법 비교: 추측 항법 / GPS+오도메트리 / EKF-SLAM / EKF-SLAM+GPS (같은 주행 데이터)
실험 2  루프 닫힘과 일관성: SLAM 오차와 2σ 범위, 바퀴 배율 상태가 없을 때와 비교
실험 3  움직이는 물체: 차량을 랜드마크로 착각할 때 SLAM 이 어떻게 무너지는가
실험 4  폐루프 주행: 어떤 위치 추정으로 운전하느냐 × 카메라 차선 측정 유무 → 차로 유지 오차와 정지선 정확도
실험 5  랜드마크 밀도: 기둥 간격 11 / 22 / 44 / 88 m
실험 6  오차 벡터 분해: 도로 방향(앞뒤)과 옆 방향 성분, 차선 측정이 고치는 것과 못 고치는 것

    python3 experiments.py --replot  # 주행은 다시 하지 않고 저장된 결과(.cache.pkl)로 그림만 다시
"""
import csv
import json
import os
import pickle
import sys
import time
from multiprocessing import Pool

for _v in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
    os.environ.setdefault(_v, '1')
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, NullFormatter, FixedFormatter
try:
    import koreanize_matplotlib  # noqa: F401
except ImportError:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sim import Simulation  # noqa: E402
from world import World  # noqa: E402

OUT = os.path.join(HERE, 'results')
QUICK = '--quick' in sys.argv
LAPS = 2
C = dict(blue='#257de0', orange='#f47230', aqua='#00b894', yellow='#f2a600', magenta='#ee7fac',
         green='#008a17', violet='#6a4ce2', red='#ec4647', ink='#191919', ink2='#666666', grid='#e6e6e6')
EST = [('odom', '추측 항법 (바퀴+자이로)', C['red']), ('gps', 'GPS + 오도메트리', C['yellow']),
       ('slam', 'EKF-SLAM (GPS 없음)', C['aqua']), ('slam_gps', 'EKF-SLAM + GPS', C['blue'])]
plt.rcParams.update({'axes.edgecolor': C['ink2'], 'axes.labelcolor': C['ink'], 'xtick.color': C['ink2'],
                     'ytick.color': C['ink2'], 'axes.grid': True, 'grid.color': C['grid'], 'grid.linewidth': 0.6,
                     'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 10, 'axes.titlesize': 11,
                     'axes.titleweight': 'bold', 'lines.linewidth': 1.8, 'axes.unicode_minus': False,
                     'figure.dpi': 110, 'savefig.dpi': 150})


def save(fig, name):
    for a in fig.axes:
        for axis, sc in ((a.xaxis, a.get_xscale()), (a.yaxis, a.get_yscale())):
            if sc == 'log' and not isinstance(axis.get_major_formatter(), FixedFormatter):
                axis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'))
                axis.set_minor_formatter(NullFormatter())
    fig.savefig(os.path.join(OUT, name), bbox_inches='tight', facecolor='white')
    plt.close(fig)


def run(kw):
    """한 판 주행. 결과: 기록(10 Hz), 정지 기록, 지도 정보."""
    kw = dict(kw)
    laps = kw.pop('laps', LAPS)
    snap_lap = kw.pop('snap_lap', None)
    s = Simulation(record=True, **kw)
    snap = None
    limit_t = 600
    while s.dist < laps * s.w.road.L and s.t < limit_t:
        s.step()
        if snap_lap and snap is None and s.dist >= snap_lap * s.w.road.L:
            snap = lm_error(s, 'slam')
        if s.offroad and s.loc != 'truth':
            break
    out = dict(log=s.log, stops=s.stops, offroad=s.offroad, dist=s.dist, laps=s.dist / s.w.road.L, t=s.t,
               lm_err={k: lm_error(s, k) for k in ('slam', 'slam_gps')}, snap=snap,
               lm_est=s.est['slam'].landmarks(), lm_true=s.w.landmarks.copy(),
               stats={k: e.stats for k, e in s.est.items()},
               scale={k: float(e.X[4]) for k, e in s.est.items()},
               bias_deg={k: float(np.degrees(e.X[3])) for k, e in s.est.items()},
               true_scale=1 / (1 + s.sens.odo_scale), true_bias_deg=float(np.degrees(s.sens.gyro_bias)))
    return out


def lm_error(s, name):
    """지도의 랜드마크 오차: 각 추정 랜드마크에서 가장 가까운 참 랜드마크까지 (중복 개수도 셈)."""
    L, E = s.w.landmarks, s.est[name].landmarks()
    if not len(E):
        return dict(n=0, mean=None, dup=0)
    d = np.hypot(E[:, None, 0] - L[None, :, 0], E[:, None, 1] - L[None, :, 1])
    j = d.argmin(1)
    return dict(n=int(len(E)), true=int(len(L)), mean=float(d.min(1).mean()), max=float(d.min(1).max()),
                dup=int(len(j) - len(set(j.tolist()))))


def arr(log, key):
    v = [r.get(key, np.nan) for r in log]
    if v and all(isinstance(x, (bool, np.bool_)) for x in v):
        return np.array(v, bool)                 # 터널·눈부심 같은 참/거짓 기록은 그대로 (색인용)
    return np.array(v, dtype=float)


def stats(e):
    e = np.asarray(e)
    return dict(rmse=float(np.sqrt(np.mean(e ** 2))), mean=float(e.mean()), p95=float(np.percentile(e, 95)),
                max=float(e.max()))


# =====================================================================================
def main():
    os.makedirs(OUT, exist_ok=True)
    t0 = time.time()
    seeds = [0, 1] if QUICK else [0, 1, 2]
    jobs = {}
    for sd in seeds:
        # 실험 1·2·3·5 는 SLAM 자체를 보려고 차선 측정을 끄고, 참 위치로 운전한다 (모든 방법이 같은 데이터)
        nl = dict(loc='truth', lane_fusion=False)
        jobs[('e1', sd)] = dict(seed=sd, snap_lap=1.0, **nl)
        jobs[('e2', sd)] = dict(seed=sd, est_scale=False, **nl)
        for flt in (True, False):
            jobs[('e3', sd, flt)] = dict(seed=sd, dynamic_landmarks=True, filter_dynamic=flt, **nl)
        for loc in ('odom', 'gps', 'slam', 'slam_gps'):
            for lf in (False, True):
                jobs[('e4', sd, loc, lf)] = dict(seed=sd, loc=loc, lane_fusion=lf)
        jobs[('e4', sd, 'truth', True)] = dict(seed=sd, loc='truth', lane_fusion=True)   # 기준: 참 위치로 운전
        for sp in (11.0, 22.0, 44.0, 88.0):
            jobs[('e5', sd, sp)] = dict(seed=sd, pole_spacing=sp, **nl)
        jobs[('e6', sd)] = dict(seed=sd, loc='truth', lane_fusion=True)
    keys = list(jobs)
    print(f'주행 {len(keys)}판을 병렬로 실행합니다...', flush=True)
    cache = os.path.join(OUT, '.cache.pkl')
    if '--replot' in sys.argv and os.path.exists(cache):
        with open(cache, 'rb') as f:
            R = pickle.load(f)
    else:
        with Pool(os.cpu_count() or 2) as pool:
            outs = pool.map(run, [jobs[k] for k in keys])
        R = dict(zip(keys, outs))
        with open(cache, 'wb') as f:
            pickle.dump(R, f)
    res = dict(quick=QUICK, seeds=seeds, laps=LAPS)

    # ---------------- 실험 1 ----------------
    e1 = {}
    for name, label, _ in EST:
        all_e = np.concatenate([arr(R[('e1', sd)]['log'], f'{name}_err') for sd in seeds])
        tun = np.concatenate([arr(R[('e1', sd)]['log'], f'{name}_err')[arr(R[('e1', sd)]['log'], 'tunnel')] for sd in seeds])
        e1[name] = dict(label=label, **stats(all_e), tunnel_rmse=float(np.sqrt(np.mean(tun ** 2))),
                        lane_level=float(np.mean(all_e < 0.5)), within_1m=float(np.mean(all_e < 1.0)))
    e1['calibration'] = dict(scale_est=R[('e1', 0)]['scale']['slam'], scale_true=R[('e1', 0)]['true_scale'],
                             bias_est_deg=R[('e1', 0)]['bias_deg']['slam'], bias_true_deg=R[('e1', 0)]['true_bias_deg'])
    e1['map'] = {k: R[('e1', 0)]['lm_err'][k] for k in ('slam', 'slam_gps')}
    res['e1_localization'] = e1
    log = R[('e1', 0)]['log']
    t = arr(log, 't')
    tunnel = arr(log, 'tunnel')
    fig = plt.figure(figsize=(13.5, 5.2))
    ax = fig.add_subplot(1, 2, 1)
    ax.plot(arr(log, 'x'), arr(log, 'y'), color=C['ink'], lw=3, alpha=0.25, label='참 경로')
    for name, label, col in EST:
        ax.plot(arr(log, f'{name}_x'), arr(log, f'{name}_y'), color=col, lw=1.2, label=label)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title('두 바퀴 주행: 추정한 경로 (위에서 본 모습)')
    ax.legend(frameon=False, fontsize=8.5, loc='center')
    ax2 = fig.add_subplot(1, 2, 2)
    for name, label, col in EST:
        ax2.plot(t, arr(log, f'{name}_err'), color=col, lw=1.4, label=label)
    ax2.set_yscale('log')
    ax2.set_ylim(0.02, 300)
    _shade(ax2, t, tunnel, '터널 (GPS 없음)')
    _laps(ax2, log)
    ax2.axhline(0.5, color=C['ink2'], ls=':', lw=1)
    ax2.text(t[-1], 0.55, '차로 수준 0.5 m', ha='right', fontsize=8.5, color=C['ink'])
    ax2.set_xlabel('시간 (s)')
    ax2.set_ylabel('위치 오차 (m, 로그 눈금)')
    ax2.set_title('위치 오차')
    ax2.legend(frameon=False, fontsize=8.5, loc='upper left', ncol=2)
    save(fig, 'fig1_localization.png')

    # ---------------- 실험 2: 루프 닫힘과 일관성 ----------------
    e2 = {}
    for tag, key in (('with_scale', 'e1'), ('no_scale', 'e2')):
        es, inside, lap1, lap2, dup = [], [], [], [], []
        for sd in seeds:
            lg = R[(key, sd)]['log']
            err, sig = arr(lg, 'slam_err'), arr(lg, 'slam_sig')
            es.append(err)
            inside.append(np.mean(err < 2 * sig))
            lp = arr(lg, 'lap')
            lap1.append(np.sqrt(np.mean(err[lp < 1] ** 2)))
            lap2.append(np.sqrt(np.mean(err[lp >= 1] ** 2)))
            dup.append(R[(key, sd)]['lm_err']['slam']['dup'])
        e = np.concatenate(es)
        e2[tag] = dict(**stats(e), within_2sigma=float(np.mean(inside)), lap1_rmse=float(np.mean(lap1)),
                       lap2_rmse=float(np.mean(lap2)), duplicate_landmarks=float(np.mean(dup)),
                       map_err_mean=float(np.mean([R[(key, sd)]['lm_err']['slam']['mean'] for sd in seeds])))
    e2['map_after_lap1'] = R[('e1', 0)]['snap']
    e2['map_after_lap2'] = R[('e1', 0)]['lm_err']['slam']
    # 루프 닫힘 순간: 첫 바퀴 끝 근처에서 필터의 불확실성(σ)이 5 초 사이에 가장 크게 줄어든 곳
    lg = R[('e1', 0)]['log']
    err, sig, lp, tt = arr(lg, 'slam_err'), arr(lg, 'slam_sig'), arr(lg, 'lap'), arr(lg, 't')
    n5 = int(round(5.0 / (tt[1] - tt[0])))
    i0 = np.flatnonzero((lp > 0.8) & (lp < 1.2))
    i0 = i0[i0 + n5 < len(sig)]
    drop = sig[i0] - sig[i0 + n5]
    b = i0[np.argmax(drop)]
    a_ = b + n5
    e2['loop_closure'] = dict(t_before=float(tt[b]), sig_before=float(sig[b]), err_before=float(err[b]),
                              t_after=float(tt[a_]), sig_after=float(sig[a_]), err_after=float(err[a_]))
    res['e2_loop_closure'] = e2
    fig, ax = plt.subplots(1, 2, figsize=(13.5, 4.2))
    for a, key, title in ((ax[0], 'e1', '바퀴 배율을 함께 추정 (이 탐구의 SLAM)'),
                          (ax[1], 'e2', '바퀴 배율을 1 로 고정 (비교)')):
        lg = R[(key, 0)]['log']
        tt, err, sig = arr(lg, 't'), arr(lg, 'slam_err'), arr(lg, 'slam_sig')
        a.fill_between(tt, 0, 2 * sig, color=C['aqua'], alpha=0.18, lw=0, label='필터가 믿는 범위 (2σ)')
        a.plot(tt, err, color=C['aqua'], lw=1.5, label='실제 오차')
        _laps(a, lg)
        _shade(a, tt, arr(lg, 'tunnel'), None)
        a.set_xlabel('시간 (s)')
        a.set_ylabel('SLAM 위치 오차 (m)')
        a.set_title(title)
        a.legend(frameon=False, fontsize=8.5, loc='upper left')
    ymax = max(ax[0].get_ylim()[1], ax[1].get_ylim()[1])
    for a in ax:
        a.set_ylim(0, ymax)
    lc = e2['loop_closure']
    ax[0].annotate(f'루프 닫힘: 처음 본 기둥을 다시 봄\n2σ {2 * lc["sig_before"]:.1f} m → {2 * lc["sig_after"]:.1f} m',
                   (lc['t_after'], 2 * lc['sig_after']), (lc['t_after'] + 12, ymax * 0.55),
                   arrowprops=dict(arrowstyle='->', color=C['ink2']), fontsize=9)
    save(fig, 'fig2_loop_closure.png')

    # ---------------- 실험 3: 움직이는 물체 ----------------
    e3 = {}
    for flt, tag in ((True, 'filtered'), (False, 'naive')):
        es = np.concatenate([arr(R[('e3', sd, flt)]['log'], 'slam_err') for sd in seeds])
        e3[tag] = dict(**stats(es), map=R[('e3', 0, flt)]['lm_err']['slam'],
                       landmarks=float(np.mean([R[('e3', sd, flt)]['lm_err']['slam']['n'] for sd in seeds])))
    res['e3_dynamic'] = e3
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.6), gridspec_kw=dict(width_ratios=[1, 1, 0.9]))
    for a_, flt, col, ttl in ((ax[0], True, C['aqua'], '차량 검출을 지도에서 뺌'),
                              (ax[1], False, C['red'], '차량도 고정 기둥으로 취급')):
        o = R[('e3', 0, flt)]
        T, E = o['lm_true'], o['lm_est']
        a_.scatter(T[:, 0], T[:, 1], s=40, facecolors='none', edgecolors=C['ink2'], lw=0.8, label='참 랜드마크')
        a_.scatter(E[:, 0], E[:, 1], s=9, color=col, label=f'SLAM 지도 ({len(E)}개)')
        a_.set_aspect('equal')
        a_.set_title(ttl)
        a_.set_xlabel('x (m)')
        a_.legend(frameon=False, fontsize=8.5, loc='center')
    ax[0].set_ylabel('y (m)')
    for flt, col, lab in ((True, C['aqua'], '차량 검출을 뺌'), (False, C['red'], '차량도 기둥으로')):
        lg = R[('e3', 0, flt)]['log']
        ax[2].plot(arr(lg, 't'), arr(lg, 'slam_nlm'), color=col, label=lab)
    ax[2].axhline(len(R[('e3', 0, True)]['lm_true']), color=C['ink2'], ls=':', lw=1)
    ax[2].text(2, len(R[('e3', 0, True)]['lm_true']) + 8, '실제 기둥·신호등·표지판 수', fontsize=8.5, color=C['ink'])
    ax[2].set_xlabel('시간 (s)')
    ax[2].set_ylabel('지도의 랜드마크 수')
    ax[2].set_title('지도에 쌓이는 유령 랜드마크')
    ax[2].legend(frameon=False, fontsize=8.5, loc='upper left')
    save(fig, 'fig3_dynamic.png')

    # ---------------- 실험 4: 폐루프 주행 (추정한 위치로 직접 운전), 차선 측정 없이 / 함께 ----------------
    # 정지 위치 오차: 빨간불에 멈춘 '앞 범퍼-정지선 거리'가 참 위치로 운전할 때 멈춘 거리와 얼마나 다른가
    la = np.concatenate([np.abs(arr(R[('e4', sd, 'truth', True)]['log'], 'lat')) for sd in seeds])
    st = [x['front_to_line'] for sd in seeds for x in R[('e4', sd, 'truth', True)]['stops']]
    ref_stop = float(np.mean(st))
    e4 = {'truth': dict(lat_rmse=float(np.sqrt(np.mean(la ** 2))), lat_max=float(la.max()), stops=len(st),
                        stop_dist_mean=ref_stop, stop_dist_sd=float(np.std(st)), stop_err_mean=0.0)}
    for lf, tag in ((False, 'no_lane'), (True, 'lane')):
        e4[tag] = {}
        for name, label, _ in EST:
            lat, stops, off, dist = [], [], 0, []
            for sd in seeds:
                o = R[('e4', sd, name, lf)]
                lat.append(np.abs(arr(o['log'], 'lat')))
                stops += [s['front_to_line'] - ref_stop for s in o['stops']]
                off += int(o['offroad'])
                dist.append(o['dist'])
            la = np.concatenate(lat)
            e4[tag][name] = dict(label=label, lat_rmse=float(np.sqrt(np.mean(la ** 2))), lat_max=float(la.max()),
                                 lane_keep=float(np.mean(la < 0.5)), offroad_runs=off, runs=len(seeds),
                                 mean_distance_m=float(np.mean(dist)), stops=len(stops),
                                 stop_err_mean=float(np.mean(np.abs(stops))) if stops else None,
                                 stop_err_max=float(np.max(np.abs(stops))) if stops else None)
    res['e4_closed_loop'] = e4
    fig, ax = plt.subplots(1, 3, figsize=(17.5, 4.4), gridspec_kw=dict(width_ratios=[1.15, 1, 1], wspace=0.38))
    for lf, col, lab in ((False, C['red'], 'SLAM+GPS 만으로 운전'), (True, C['blue'], 'SLAM+GPS + 카메라 차선 측정')):
        lg = R[('e4', 0, 'slam_gps', lf)]['log']
        ax[0].plot(arr(lg, 't'), arr(lg, 'lat'), color=col, lw=1.2, label=lab)
    ax[0].axhspan(-1.75, 1.75, color=C['grid'], alpha=0.6, lw=0)
    ax[0].text(1, 1.85, '차로 폭 (±1.75 m)', fontsize=8.5, color=C['ink'])
    ax[0].set_ylim(-4, 4)
    ax[0].set_xlabel('시간 (s)')
    ax[0].set_ylabel('차로 중심에서 벗어난 거리 (m)')
    ax[0].set_title('추정한 위치로 직접 운전했을 때')
    ax[0].legend(frameon=False, fontsize=8.5, loc='lower left')
    names = [n for n, _, _ in EST]
    yy = np.arange(4)
    for k, (key, ttl, xl) in enumerate((('lat_rmse', f'차로 유지: 중심 오차 RMS ({len(seeds)}회 × 2바퀴)', '오차 (m, 로그)'),
                                        ('stop_err_mean', '빨간불 정지 위치 오차 (평균)', '참 위치로 운전할 때와의 차이 (m, 로그)'))):
        a_ = ax[k + 1]
        for lf, tag, dy, alpha, lab in ((False, 'no_lane', -0.18, 0.35, '차선 측정 없음'), (True, 'lane', 0.18, 1.0, '차선 측정 함께')):
            for i, n in enumerate(names):
                v = e4[tag][n][key]
                col = [c for m, _, c in EST if m == n][0]
                if v is None:
                    a_.text(0.012, i + dy, '정지 기록 없음', va='center', fontsize=8, color=C['ink2'])
                    continue
                a_.barh(i + dy, v, height=0.34, color=col, alpha=alpha, label=lab if i == 0 else None)
                note = f'{v:.2f}'
                if key == 'lat_rmse' and e4[tag][n]['offroad_runs']:
                    note += f' (이탈 {e4[tag][n]["offroad_runs"]}/{len(seeds)})'
                a_.text(v * 1.12, i + dy, note, va='center', fontsize=8, color=C['ink'])
        if key == 'lat_rmse':
            ref = e4['truth'][key]
            a_.axvline(ref, color=C['ink'], ls='--', lw=1)
            a_.text(ref, 3.42, f'참 위치로 운전 {ref:.2f} ', fontsize=8, color=C['ink'], ha='right')
        a_.set_xscale('log')
        a_.set_xlim(0.01, 300)
        a_.set_yticks(yy)
        a_.set_yticklabels([l for _, l, _ in EST] if k == 0 else [''] * 4)
        a_.invert_yaxis()
        a_.set_xlabel(xl)
        a_.set_title(ttl)
        a_.grid(axis='y', visible=False)
    ax[1].legend(frameon=False, fontsize=8, loc='lower right')
    save(fig, 'fig4_closed_loop.png')

    # ---------------- 실험 6: 오차 벡터를 도로 방향과 옆 방향으로 나누기 ----------------
    e6 = {}
    for tag, key in (('no_lane', 'e1'), ('lane', 'e6')):
        e6[tag] = {}
        for name, label, _ in EST:
            lo = np.concatenate([arr(R[(key, sd)]['log'], f'{name}_lon') for sd in seeds])
            la = np.concatenate([arr(R[(key, sd)]['log'], f'{name}_lat') for sd in seeds])
            e6[tag][name] = dict(label=label, lon_rmse=float(np.sqrt(np.mean(lo ** 2))), lon_max=float(np.abs(lo).max()),
                                 lat_rmse=float(np.sqrt(np.mean(la ** 2))), lat_max=float(np.abs(la).max()))
    res['e6_error_parts'] = e6
    fig, ax = plt.subplots(1, 2, figsize=(14, 4.1), gridspec_kw=dict(width_ratios=[1.35, 1]))
    lg = R[('e6', 0)]['log']
    tt = arr(lg, 't')
    rd = World(seed=0).road
    curve = np.array([rd.curvature(u) != 0 for u in arr(lg, 's')])
    _shade(ax[0], tt, curve, '굽은 길 (곡률 ≠ 0)')
    for name, label, col in EST:
        if name == 'slam':
            continue
        ax[0].plot(tt, arr(lg, f'{name}_lon'), color=col, lw=1.3, label=label + ' + 차선')
    ax[0].axhline(0, color=C['ink2'], lw=0.8)
    ax[0].set_xlabel('시간 (s)')
    ax[0].set_ylabel('앞뒤 오차 e·t (m)')
    ax[0].set_title('차선 측정이 있어도 남는 앞뒤(도로 방향) 오차')
    ax[0].legend(frameon=False, fontsize=8.5, loc='upper left', ncol=2)
    w_ = 0.2
    for i, (name, label, col) in enumerate(EST):
        for j, (tag, comp, hatch, alpha) in enumerate((('no_lane', 'lon', None, 0.35), ('no_lane', 'lat', '//', 0.35),
                                                      ('lane', 'lon', None, 1.0), ('lane', 'lat', '//', 1.0))):
            v = e6[tag][name][f'{comp}_rmse']
            ax[1].bar(i + (j - 1.5) * w_, v, w_ * 0.92, color=col, alpha=alpha, hatch=hatch, edgecolor='white', lw=0)
    ax[1].set_yscale('log')
    ax[1].set_xticks(range(4))
    ax[1].set_xticklabels([l.replace(' (', '\n(') for _, l, _ in EST], fontsize=8.5)
    ax[1].set_ylabel('오차 RMS (m, 로그)')
    ax[1].set_title('앞뒤(민무늬) · 옆(빗금), 흐림=차선 측정 없음')
    ax[1].grid(axis='x', visible=False)
    save(fig, 'fig6_error_parts.png')

    # ---------------- 실험 5: 랜드마크 밀도 ----------------
    sps = (11.0, 22.0, 44.0, 88.0)
    e5 = {}
    for sp in sps:
        es = np.concatenate([arr(R[('e5', sd, sp)]['log'], 'slam_err') for sd in seeds])
        nl = np.mean([R[('e5', sd, sp)]['lm_err']['slam']['true'] for sd in seeds])
        e5[str(sp)] = dict(**stats(es), landmarks=float(nl))
    res['e5_density'] = e5
    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    x = np.array(sps)
    ax.plot(x, [e5[str(s)]['rmse'] for s in sps], '-o', color=C['aqua'], label='RMS 오차')
    ax.plot(x, [e5[str(s)]['max'] for s in sps], '-o', color=C['violet'], label='최대 오차')
    ax.set_xscale('log', base=2)
    ax.set_yscale('log')
    ax.set_xticks(x)
    ax.set_xticklabels([f'{s:.0f} m\n({e5[str(s)]["landmarks"]:.0f}개)' for s in sps])
    ax.set_xlabel('기둥 간격 (지도 전체 랜드마크 수)')
    ax.set_ylabel('SLAM 위치 오차 (m)')
    ax.set_title('랜드마크가 드물어지면 (GPS 없는 SLAM)')
    ax.legend(frameon=False)
    save(fig, 'fig5_density.png')

    # ---------------- 뷰어 재생 파일, 엑셀용 기록 ----------------
    res['total_time_s'] = time.time() - t0
    with open(os.path.join(OUT, 'results.json'), 'w') as f:
        json.dump(res, f, ensure_ascii=False, indent=1, default=_jsonable)
    print('뷰어 재생 파일을 만듭니다...', flush=True)
    export_replay(seed=0)
    print(json.dumps({k: v for k, v in res.items() if k.startswith('e')}, ensure_ascii=False, indent=1)[:6000])
    print(f'완료: {res["total_time_s"]:.0f} 초')


def _shade(ax, t, mask, label, color=None, alpha=0.12):
    if not mask.any():
        return
    edges = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    for k, (a, b) in enumerate(zip(edges[::2], edges[1::2])):
        ax.axvspan(t[a], t[b - 1], color=color or C['ink2'], alpha=alpha, lw=0, label=label if k == 0 else None)


def _laps(ax, log):
    lp = arr(log, 'lap')
    t = arr(log, 't')
    i = np.flatnonzero(np.diff(np.floor(lp)) > 0)
    for j in i:
        if lp[j + 1] >= LAPS:      # 주행 끝
            continue
        ax.axvline(t[j], color=C['ink2'], lw=0.8, ls='--')
        ax.text(t[j], 0.02, f' {int(np.floor(lp[j + 1])) + 1}바퀴째 →', transform=ax.get_xaxis_transform(),
                va='bottom', fontsize=8.5, color=C['ink'])


def _jsonable(o):
    """numpy 값(np.bool_, np.float64 ...)을 JSON 기본형으로."""
    if hasattr(o, 'tolist'):
        return o.tolist()
    raise TypeError(type(o).__name__)


def export_replay(seed=0):
    """뷰어(three.js)용 재생 파일과 엑셀용 CSV. 폐루프 주행: EKF-SLAM+GPS 로 운전."""
    s = Simulation(seed=seed, loc='slam_gps', record=True)
    frames = []
    while s.dist < LAPS * s.w.road.L:
        s.step()
        if s.k % 2 == 0:
            frames.append(s.frame())
    w = s.w
    static = s.static()
    static.update(landmarks=s.est['slam_gps'].landmarks().round(2).tolist(),
                  landmarks_true=w.landmarks.round(2).tolist(), stops=s.stops)
    with open(os.path.join(OUT, 'replay.json'), 'w') as f:
        json.dump(dict(static=static, frames=frames), f, separators=(',', ':'), default=_jsonable)
    keys = ['t', 'x', 'y', 'th', 'v', 's', 'lat', 'gps_ok', 'tunnel', 'lap'] + \
        [f'{k}_{q}' for k in ('odom', 'gps', 'slam', 'slam_gps') for q in ('x', 'y', 'err', 'lon', 'lat', 'sig')]
    with open(os.path.join(OUT, 'drive_log.csv'), 'w', newline='', encoding='utf-8-sig') as f:
        wr = csv.writer(f)
        wr.writerow(keys)
        for r in s.log:
            wr.writerow([round(float(r[k]), 4) if not isinstance(r[k], (bool, np.bool_)) else int(r[k]) for k in keys])


if __name__ == '__main__':
    main()
