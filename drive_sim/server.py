"""실시간 연결: Python 시뮬레이션 ⇄ WebSocket ⇄ 웹 브라우저(three.js 3D 화면).

    pip install websockets
    python3 server.py          # 브라우저로 http://localhost:8000/drive_sim/ 을 연다

Python 이 20 Hz 로 자율주행(인지 → SLAM → 판단 → 제어)을 계산해 10 Hz 로 장면을 보내고,
브라우저는 그것을 그리면서 사용자의 명령(최고 속도, 위치 추정 방법, GPS·차선 측정 끄기, 일시정지)을 Python 으로 보낸다.
"""
import asyncio
import functools
import http.server
import json
import os
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from sim import Simulation, DT  # noqa: E402

try:
    from websockets.asyncio.server import serve, broadcast
except ImportError:
    sys.exit('websockets 가 필요합니다:  pip install websockets')

HTTP_PORT, WS_PORT = 8000, 8770


def _dumps(obj, **kw):
    """numpy 값도 JSON 으로 (np.bool_, np.float64 ...)."""
    return json.dumps(obj, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o), **kw)


class Live:
    def __init__(self, seed=0):
        self.seed = seed
        self.clients = set()
        self.paused = False
        self.speed = 1.0
        self.reset()

    def reset(self):
        self.sim = Simulation(seed=self.seed)

    def static(self):
        w = self.sim.w
        return dict(type='static', lights=[dict(s=L['s'], heads=L['heads']) for L in w.lights])

    def command(self, msg):
        c, v = msg.get('cmd'), msg.get('v')
        s = self.sim
        if c == 'set':
            s.set_kmh = float(min(max(v, 10), 80))
        elif c == 'loc' and v in Simulation.LOC_SOURCES:
            s.loc = v
        elif c == 'lane':
            s.lane_fusion = bool(v)
            for e in s.est.values():
                e.use_lane = bool(v)
        elif c == 'gps':
            s.sens.gps_enabled = bool(v)
        elif c == 'pause':
            self.paused = not self.paused
        elif c == 'speed':
            self.speed = float(min(max(v, 0.25), 8))
        elif c == 'reset':
            self.reset()
            return 'reset'

    async def handler(self, ws):
        self.clients.add(ws)
        await ws.send(_dumps(self.static()))
        await ws.send(_dumps(dict(type='frame', **self.sim.frame(full_map=True))))
        try:
            async for raw in ws:
                try:
                    r = self.command(json.loads(raw))
                except (ValueError, TypeError):
                    continue
                if r == 'reset':
                    broadcast(self.clients, _dumps(dict(type='reset')))
                    broadcast(self.clients, _dumps(self.static()))
        finally:
            self.clients.discard(ws)

    async def loop(self):
        loop = asyncio.get_running_loop()
        t_next = loop.time()
        while True:
            if not self.paused:
                for _ in range(2):              # 0.1 초 = 2 스텝
                    self.sim.step()
                if self.clients:
                    f = self.sim.frame()
                    f['type'] = 'frame'
                    f['paused'] = self.paused
                    broadcast(self.clients, _dumps(f, separators=(',', ':')))
            t_next += 2 * DT / self.speed
            await asyncio.sleep(max(0.0, t_next - loop.time()))
            if loop.time() - t_next > 1.0:      # 계산이 밀리면 따라잡지 않고 다시 맞춘다
                t_next = loop.time()


def start_http():
    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=ROOT)
    handler.log_message = lambda *a: None
    srv = http.server.ThreadingHTTPServer(('0.0.0.0', HTTP_PORT), handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()


async def main():
    live = Live()
    start_http()
    async with serve(live.handler, '0.0.0.0', WS_PORT):
        print(f'뷰어:      http://localhost:{HTTP_PORT}/drive_sim/')
        print(f'WebSocket: ws://localhost:{WS_PORT}   (Ctrl+C 로 종료)')
        await live.loop()


if __name__ == '__main__':
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
