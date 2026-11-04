"""View saved placement RGB-D diagnostics; never open CAN or the camera."""
import argparse
import html
import io
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import binary_erosion
from arm_only_plan_grasp import scene_points
from arm_only_plan_place import depth_support_mask, supported_candidates

HERE = Path(__file__).resolve().parent


def render(capture, grasp):
    with np.load(capture, allow_pickle=False) as scene:
        rgb = np.asarray(scene['rgb']).copy()
        depth = np.asarray(scene['depth_m'])
        points, valid, _ = scene_points(scene)
        roi = valid & (np.abs(points[..., 0]) < .35) & (points[..., 1] > .15) & (points[..., 1] < .65) & (points[..., 2] > -.35) & (points[..., 2] < .35)
        plane = np.zeros(valid.shape, bool)
        candidates = np.empty((0, 3))
        reason = ''
        try:
            plane = depth_support_mask(points, valid)
            candidates, analysis, *_ = supported_candidates(scene, grasp)
        except (RuntimeError, ValueError) as error:
            reason = str(error)
        overlay = rgb.copy()
        overlay[roi] = (.85 * overlay[roi] + .15 * np.array([255, 192, 0])).astype(np.uint8)
        overlay[plane] = (.55 * overlay[plane] + .45 * np.array([0, 225, 190])).astype(np.uint8)
        boundary = roi & ~binary_erosion(roi)
        overlay[boundary] = [255, 192, 0]
        left = Image.fromarray(overlay)
        draw = ImageDraw.Draw(left)
        if len(candidates):
            camera = np.c_[candidates, np.ones(len(candidates))] @ np.linalg.inv(scene['T_camera']).T
            fx, fy, cx, cy = scene['intrinsics']
            for xyz in camera:
                if xyz[2] > .05:
                    u, v = fx * xyz[0] / xyz[2] + cx, fy * xyz[1] / xyz[2] + cy
                    draw.ellipse((u - 4, v - 4, u + 4, v + 4), fill='#86ff56', outline='#13240d')
        # Metric camera depth: black means invalid, not a free surface.
        t = np.clip((depth - .15) / .85, 0, 1)
        colors = np.stack([255 * t, 255 * (1 - np.abs(2 * t - 1)), 255 * (1 - t)], axis=-1)
        colors[~valid] = 0
        right = Image.fromarray(colors.astype(np.uint8))
        canvas = Image.new('RGB', (left.width * 2, left.height))
        canvas.paste(left, (0, 0)); canvas.paste(right, (left.width, 0))
        buffer = io.BytesIO(); canvas.save(buffer, format='PNG')
        return buffer.getvalue(), dict(capture=str(capture), captured_at=float(scene['captured_at']),
            valid_pixels=int(valid.sum()), total_pixels=int(valid.size), plane_pixels=int(plane.sum()),
            candidates=len(candidates), reason=reason,
            status='找到支撑候选；尚未验证逆解和路径' if len(candidates) else '当前观测无有效支撑候选')


PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>放置识别窗口</title>
<style>body{margin:0;background:#0d1117;color:#c9d1d9;font:16px system-ui}main{max-width:1440px;margin:28px auto;padding:0 24px}h1{font-size:26px}small,.muted{color:#9ba9b8}header{display:flex;justify-content:space-between;align-items:center}.badge{border:1px solid #384957;border-radius:18px;padding:7px 14px}#status{font-size:21px;margin:24px 0 12px}.labels{display:grid;grid-template-columns:1fr 1fr;gap:16px;padding:12px 0}img{width:100%;border:1px solid #34404c;border-radius:10px;image-rendering:auto}.stats{display:flex;gap:30px;padding:18px 0}b{color:#fff}.legend{line-height:2}code{font-size:12px;overflow-wrap:anywhere}#reason{padding:14px;background:#18212b;border-radius:8px}button{background:#203344;color:#fff;border:1px solid #45627a;padding:8px 16px;border-radius:7px;cursor:pointer}</style>
<main><header><h1>放置 · 深度识别窗口</h1><span class="badge">观测快照 · 无机械臂控制</span></header>
<p class="muted">每 3 秒检查最新保存的观测。不是实时视频，不连接相机、CAN，不执行运动或松爪。</p>
<div id="status">正在读取观测…</div><div class="labels"><b>RGB + 支撑区域与候选点</b><b>相机深度 · 近处蓝色 → 远处红色</b></div>
<img id="frame" alt="RGB 支撑区域与深度对照"><div class="stats" id="stats"></div>
<div class="legend"><span style="color:#ffc000">■ 黄色：有效深度中的放置侧搜索范围</span>　<span style="color:#00e1be">■ 青色：检测到的近水平支撑面</span><br><span style="color:#86ff56">● 绿色：支撑候选点，尚未通过逆解和路径检查</span>　黑色深度：未知，不当作空闲区域</div>
<p id="reason"></p><p>观测时间：<span id="time"></span></p><code id="path"></code><p><button onclick="update()">刷新最新观测</button></p>
<p class="muted">空白桌面在 RGB 中可见，不代表深度完整。窗口不代替执行前的 PLACE 确认。</p></main>
<script>let revision='';async function update(){try{const r=await fetch('/state.json',{cache:'no-store'});const s=await r.json();if(!r.ok)throw Error(s.error);document.getElementById('status').textContent=s.status;document.getElementById('stats').textContent=`有效深度：${(100*s.valid_pixels/s.total_pixels).toFixed(1)}%　 支撑面像素：${s.plane_pixels}　 候选点：${s.candidates}`;document.getElementById('reason').textContent=s.reason||'几何支撑候选已找到；执行程序还需检查可达性、路径并等待 PLACE。';document.getElementById('path').textContent=s.capture;document.getElementById('time').textContent=new Date(s.captured_at*1000).toLocaleString();if(revision!==s.revision){revision=s.revision;document.getElementById('frame').src='/frame.png?v='+encodeURIComponent(revision)}}catch(e){document.getElementById('status').textContent=e.message}}update();setInterval(update,3000);</script></html>'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8098)
    parser.add_argument('--capture', type=Path, help='pin one saved observation instead of following new runs')
    parser.add_argument('--export', type=Path, help='export the current diagnostic PNG and exit')
    args = parser.parse_args()
    lock = threading.Lock()
    cache = {}

    def refresh():
        with lock:
            capture = args.capture or max((HERE / 'runs').glob('*place*/table_observation.npz'), key=lambda p: p.stat().st_mtime_ns)
            state_path = HERE / 'runs/latest_grab.json'
            grasp_path = Path(json.loads(state_path.read_text())['plan'])
            revision = f'{capture}:{capture.stat().st_mtime_ns}:{grasp_path}:{grasp_path.stat().st_mtime_ns}'
            if cache.get('revision') != revision:
                png, state = render(capture, json.loads(grasp_path.read_text()))
                cache.update(revision=revision, png=png, state=dict(state, revision=revision))
            return cache['png'], cache['state']

    if args.export:
        png, state = refresh()
        args.export.parent.mkdir(parents=True, exist_ok=True)
        args.export.write_bytes(png)
        print(json.dumps(state, ensure_ascii=False, indent=2))
        return

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            try:
                path = self.path.split('?')[0]
                if path == '/':
                    body, mime = PAGE.encode(), 'text/html; charset=utf-8'
                elif path in ('/frame.png', '/state.json'):
                    png, state = refresh()
                    body, mime = (png, 'image/png') if path == '/frame.png' else (json.dumps(state, ensure_ascii=False).encode(), 'application/json; charset=utf-8')
                else:
                    self.send_error(404); return
                self.send_response(200)
            except Exception as error:
                self.send_response(503)
                body, mime = json.dumps(dict(error=str(error))).encode(), 'application/json'
            self.send_header('Content-Type', mime)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers(); self.wfile.write(body)

        def log_message(self, *args):
            pass

    print(f'Placement recognition window: http://127.0.0.1:{args.port}/', flush=True)
    ThreadingHTTPServer(('127.0.0.1', args.port), Handler).serve_forever()


if __name__ == '__main__':
    main()
