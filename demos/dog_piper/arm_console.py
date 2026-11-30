"""Local operator console for the existing split smalldog workflow."""
import argparse
import codecs
import copy
import json
import os
import re
import secrets
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
REMOTE_ROOT = '/home/sunrise/OpenClawPi/demos/dog_piper'
TERMINAL = {'completed', 'failed', 'cancelled', 'interrupted'}
MAINTENANCE = {'enable':'enable', 'can_reset':'can-reset', 'home':'home'}
ACTIONS = {'status', 'check', 'camera', 'grab_preview', 'place_preview', 'grab', 'place', *MAINTENANCE}
MOTION = {'grab', 'place'}
REQUIRES_ACK = MOTION | {'enable', 'home'}
SSH = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=6',
       '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3']
TUNNELS = [(8603, 'sam3'), (8604, 'planner')]
SERVICE_IDLE_S = 8 * 3600


class Console:
    def __init__(self, host, runs):
        if not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.@:-]*', host):
            raise ValueError('invalid SSH host')
        self.host, self.runs = host, Path(runs)
        self.runs.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.jobs, self.active, self.process = [], None, None
        self.edge_status = None
        self.viewer_port = 8611
        self.visualization = None
        self.storage, self.remote_storage, self.remote_protected = None, None, None
        self.link, self.services = None, {}
        # Name resolution alone can stall a new connection for five seconds.
        self.control_path = f'/tmp/openclawpi-ssh-{os.getuid()}-{re.sub("[^A-Za-z0-9]", "_", host)}'
        for path in sorted(self.runs.glob('*/job.json'), key=lambda p: p.stat().st_mtime)[-20:]:
            try:
                job = json.loads(path.read_text())
                if job['state'] not in TERMINAL:
                    job.update(state='interrupted', error='控制台曾重启，请重新核对设备状态')
                self.jobs.append(job)
            except (OSError, ValueError, KeyError):
                continue

    @property
    def ssh(self):
        return [*SSH, '-o', 'ControlMaster=no', '-o', f'ControlPath={self.control_path}']

    def ensure_link(self):
        """One long-lived connection that also carries the service tunnels.

        Every client falls back to its own connection if this one is down.
        Its stdio must stay detached: a master holding a job's pipe never lets it end.
        """
        with self.lock:
            if self.link is not None and self.link.poll() is None:
                return
            forwards = [option for port, _ in TUNNELS for option in ('-R', f'127.0.0.1:{port}:127.0.0.1:{port}')]
            Path(self.control_path).unlink(missing_ok=True)
            self.link = subprocess.Popen([*SSH, '-M', '-N', '-o', 'ExitOnForwardFailure=no', '-o', 'ControlMaster=yes',
                '-o', f'ControlPath={self.control_path}', *forwards, self.host], stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        deadline = time.monotonic() + 7
        while time.monotonic() < deadline and self.link.poll() is None and not Path(self.control_path).exists():
            time.sleep(.05)

    def close_link(self):
        if self.link is not None and self.link.poll() is None:
            self.link.terminate()

    @staticmethod
    def listening(port):
        with socket.socket() as probe:
            probe.settimeout(.05)
            return probe.connect_ex(('127.0.0.1', port)) == 0

    def start_services(self):
        """Start whatever is not already serving; loading continues in the background."""
        commands = dict(sam3=[sys.executable, str(HERE / 'arm_only_sam3_remote.py'), 'serve'],
                        planner=[str(HERE / '.venv/bin/python'), str(HERE / 'arm_only_plan_server.py')])
        directory = self.runs / 'services'
        directory.mkdir(parents=True, exist_ok=True)
        self.ensure_link()
        with self.lock:
            for port, name in TUNNELS:
                current = self.services.get(name)
                if self.listening(port) or (current is not None and current.poll() is None):
                    continue
                with open(directory / f'{name}.log', 'wb') as log:
                    self.services[name] = subprocess.Popen(commands[name], stdin=subprocess.DEVNULL, stdout=log,
                        stderr=subprocess.STDOUT, start_new_session=True, cwd=HERE,
                        env=dict(os.environ, DOG_PIPER_SAM3_IDLE_S=str(SERVICE_IDLE_S)))

    def service_state(self):
        state = {}
        for port, name in TUNNELS:
            process = self.services.get(name)
            if self.listening(port):
                state[name] = 'running'
            elif process is None:
                state[name] = 'stopped'
            elif process.poll() is None:
                state[name] = 'starting'
            else:
                log = self.runs / 'services' / f'{name}.log'
                tail = log.read_text(errors='replace').strip().splitlines()[-1:] if log.is_file() else []
                state[name] = 'failed'
                state[name + '_error'] = tail[0][-300:] if tail else '服务已退出'
        return state

    def maintain_history(self, *, reserve=False):
        from arm_only_retention import collect, LOCAL_BYTES, RESERVE_BYTES, MAX_JOBS
        protected=set(self.remote_protected or ())
        if self.remote_protected is None:
            protected.update(p.parent.name for p in self.runs.glob('*/grab.json'))
        if self.active: protected.add(self.active['id'])
        if self.jobs: protected.add(self.jobs[-1]['id'])
        report=collect(self.runs, max_bytes=LOCAL_BYTES-(RESERVE_BYTES if reserve else 0),
            max_jobs=MAX_JOBS-(1 if reserve else 0), protected_ids=protected,
            state_path=HERE/'runs/latest_grab.json')
        report.update(max_bytes=LOCAL_BYTES,max_jobs=MAX_JOBS)
        self.storage=report
        deleted=set(report['deleted_ids'])
        self.jobs=[job for job in self.jobs if job['id'] not in deleted]
        if reserve and report['over_limit']:
            raise RuntimeError('本机受保护任务占用过多，无法预留 8 MiB；未启动新任务')
        return report

    def show_trajectory(self, action, *, source='workflow', plan=None, job_id=None, empty_run=False):
        from arm_console_trajectory import build_trajectory
        profile = json.loads((HERE.parents[1] / 'skills/dog_arm/observation_poses.json').read_text())
        data = build_trajectory(action, profile, plan, source=source, job_id=job_id, empty_run=empty_run)
        data['revision'] = uuid.uuid4().hex
        with self.lock:
            temporary = self.runs / '.trajectory.tmp'
            temporary.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False))
            temporary.replace(self.runs / 'trajectory.json')
            self.visualization = {k:data[k] for k in ('revision', 'title', 'notice', 'source', 'job_id', 'action')}

    def replay_saved(self, action):
        if action not in {'grab', 'place'}:
            raise ValueError('不支持的规划类型')
        with self.lock:
            if self.active is not None:
                raise RuntimeError('任务进行中，请等待结束后查看历史规划')
            paths = list((HERE / 'runs').glob(f'*/{action}.json')) + list(self.runs.glob(f'*/{action}.json'))
            for path in sorted(set(paths), key=lambda p:p.stat().st_mtime, reverse=True):
                try:
                    plan = json.loads(path.read_text())
                    metadata_path = path.parent / 'job.json'
                    metadata = json.loads(metadata_path.read_text()) if metadata_path.is_file() else {}
                    empty_run = plan.get('empty_run', metadata.get('empty_run', False)) is True
                    self.show_trajectory(action, source='historical', plan=plan, empty_run=empty_run)
                    return
                except (OSError, ValueError, KeyError, TypeError):
                    continue
        raise ValueError('没有可回放的已保存规划；可先查看流程参考动作')

    def command(self, action, name, job_id, empty_run=False):
        if action not in ACTIONS or not re.fullmatch('[0-9a-f]{32}', job_id):
            raise ValueError('不支持的命令')
        if not isinstance(name, str) or len(name) > 256 or any(ord(c) < 32 for c in name):
            raise ValueError('目标名称过长或无效')
        if action in {'camera', 'grab', 'grab_preview'} and not name.strip():
            raise ValueError('请输入目标名称，例如 red cube')
        if empty_run and action not in {'place', 'place_preview'}:
            raise ValueError('空爪演练仅适用于放置')
        run = f'{REMOTE_ROOT}/runs/gui/{job_id}'
        arguments = [f'{REMOTE_ROOT}/run_split_on_smalldog.sh']
        if action in {'status', 'check'}:
            arguments += [action]
        elif action in MAINTENANCE:
            arguments += [MAINTENANCE[action]]
        elif action == 'camera':
            arguments += ['camera', '--object', name.strip(), '--output', f'{run}/observation.npz']
        else:
            arguments += ['grab' if action.startswith('grab') else 'place']
            if action.startswith('grab'):
                arguments += ['--object', name.strip()]
            if empty_run:
                arguments += ['--empty-run']
            if action in MOTION:
                arguments += ['--execute', '--run-dir', run]
        return self.ssh + [self.host, shlex.join(['env', 'PYTHONUNBUFFERED=1', 'DOG_PIPER_GUI=1',
            f'DOG_PIPER_GUI_JOB_ID={job_id}', *arguments])]

    def persist(self, job):
        directory = self.runs / job['id']
        directory.mkdir(parents=True, exist_ok=True)
        temporary = directory / 'job.tmp'
        temporary.write_text(json.dumps(job, ensure_ascii=False, indent=2))
        temporary.replace(directory / 'job.json')

    def log(self, job, text, level='info'):
        with self.lock:
            job['logs'].append(dict(time=time.time(), text=text[:8192], level=level))
            job['logs'] = job['logs'][-800:]
            while len(job['logs'])>1 and sum(len(row['text'].encode()) for row in job['logs'])>256*1024:
                job['logs'].pop(0)

    def start(self, action, name='', *, acknowledge=False, empty_run=False):
        if not isinstance(empty_run, bool):
            raise ValueError('演练选项必须为布尔值')
        job_id = uuid.uuid4().hex
        self.command(action, name, job_id, empty_run)
        if action in REQUIRES_ACK and acknowledge is not True:
            raise ValueError('实际动作需要现场确认')
        name = name.strip() if action in {'camera', 'grab', 'grab_preview'} else ''
        with self.lock:
            if self.active is not None:
                raise RuntimeError('已有任务正在运行，请等待结束或处理放置确认')
            self.maintain_history(reserve=True)
            job = dict(id=job_id, action=action, name=name.strip(), empty_run=empty_run,
                state='queued', phase='', started_at=time.time(), logs=[], images={}, result={}, error='')
            self.jobs.append(job)
            self.jobs = self.jobs[-30:]
            self.active = job
            if action in MOTION:
                self.show_trajectory(action, source='current', job_id=job_id, empty_run=empty_run)
            self.persist(job)
            threading.Thread(target=self._run, args=(job,), daemon=True).start()
            return copy.deepcopy(job)

    def milestone(self, job, name, label):
        """Report response time once per job, measured from the operator's click."""
        latency = job.setdefault('latency', {})
        if name not in latency:
            latency[name] = time.time() - job.get('started_at', time.time())
            self.log(job, f'响应耗时：{label} {latency[name]:.2f} s')

    def consume(self, job, text):
        self.log(job, text.rstrip('\n'), 'error' if re.search(r'Error|failed|失败|超时|未就绪', text) else 'info')
        motion = re.match(r'^move ([a-z_]+)(?:\s|$)', text)
        if motion:
            with self.lock:
                job['phase'] = 'move_' + motion[1]
            if job['action'] in MOTION and not re.match(r'^move home \[0\.0, 0\.0, 0\.0, 0\.0, 0\.0, 0\.0\]', text):
                self.milestone(job, 'first_motion', '下发到开始运动')
        if text.startswith('RGB-D ready'):
            self.milestone(job, 'camera', '下发到相机出图')
        if text.startswith('SAM3 target=') or text.startswith('SAM3 remote'):
            self.milestone(job, 'recognized', '下发到识别完成')
        for line in text.splitlines():
            if not line.startswith('OPENCLAW_EVENT '):
                continue
            try:
                event = json.loads(line.split(' ', 1)[1])
                with self.lock:
                    kind = event.get('type')
                    if kind == 'status':
                        self.edge_status = dict(event['status'], received_at=time.time())
                        job['result'] = event['status']
                    elif kind == 'storage':
                        self.remote_storage=event['storage']
                        self.remote_protected={i for i in self.remote_storage.get('protected_ids',[])
                            if re.fullmatch('[0-9a-f]{32}',i)}
                    elif kind == 'result':
                        job['result'] = event['result']
                    elif kind == 'phase':
                        job['phase'] = event['name']
                    elif kind == 'plan' and job['action'] in MOTION:
                        if event['action'] != job['action']:
                            raise ValueError('规划与当前任务不匹配')
                        self.show_trajectory(job['action'], source='current', plan=event['plan'], job_id=job['id'],
                            empty_run=job.get('empty_run', False))
                        job['plan_received'] = True
                    elif kind == 'place_confirmation' and job['action'] == 'place':
                        remaining = float(event['remaining_s'])
                        if not 0 <= remaining <= 600:
                            raise ValueError('invalid confirmation lifetime')
                        job['confirmation'] = dict(event, expires_at=time.time() + remaining)
                        job['state'] = 'awaiting_confirmation'
                        self.persist(job)
                if event.get('type') == 'place_confirmation':
                    self._sync_artifacts(job)
            except (ValueError, KeyError, TypeError) as error:
                self.log(job, f'事件解析失败：{error}', 'error')

    def confirm(self, job_id, decision):
        if decision not in {'PLACE', 'CANCEL'}:
            raise ValueError('确认值无效')
        with self.lock:
            job = self.active
            if job is None or job['id'] != job_id or job['state'] != 'awaiting_confirmation':
                raise RuntimeError('该任务当前不在等待放置确认')
            if decision == 'PLACE' and time.time() > job['confirmation']['expires_at']:
                raise RuntimeError('桌面观测已过期，请取消并重新观测')
            if self.process is None or self.process.stdin is None:
                raise RuntimeError('任务输入通道已断开')
            self.process.stdin.write((decision + '\n').encode())
            self.process.stdin.flush()
            job['state'] = 'running'
            job['cancel_requested'] = decision == 'CANCEL'
            self.log(job, '已确认放置' if decision == 'PLACE' else '已取消放置，等待板端返回')
            self.persist(job)

    def _run(self, job):
        timer = process = None
        try:
            with self.lock:
                job['state'] = 'running'
            if job['action'] in {'grab_preview', 'place_preview'}:
                action = job['action'].split('_')[0]
                self.show_trajectory(action, empty_run=job['empty_run'])
                job['result'] = dict(hardware_connected=False, visualization='workflow_reference')
                self.log(job, '三维流程参考已更新。目标动作需要本次现场规划；此预览不操作硬件。')
                job['state'] = 'completed'
                return
            self.ensure_link()
            command = self.command(job['action'], job['name'], job['id'], job['empty_run'])
            self.log(job, '任务已发送到 smalldog')
            process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, bufsize=0)
            with self.lock:
                self.process = process
            # Killing SSH mid-motion would only hide a move that keeps running.
            if job['action'] not in MOTION | {'home'}:
                timer = threading.Timer(120., process.terminate)
                timer.daemon = True
                timer.start()
            decoder = codecs.getincrementaldecoder('utf-8')('replace')
            pending = ''
            while True:
                data = os.read(process.stdout.fileno(), 4096)
                if not data:
                    break
                pending += decoder.decode(data)
                while '\n' in pending:
                    line, pending = pending.split('\n', 1)
                    self.consume(job, line)
                if len(pending) > 8192:
                    self.consume(job, pending)
                    pending = ''
            pending += decoder.decode(b'', final=True)
            if pending:
                self.consume(job, pending)
            code = process.wait()
            if code:
                lines = [entry['text'] for entry in job['logs'] if entry['text'] and not entry['text'].startswith('OPENCLAW_EVENT ')]
                # The wrapper's closing line only names a script; the cause is above it.
                causes = [line for line in lines if re.match(r'\w*(Error|Exception): ', line)]
                last = (causes or lines or ['板端任务退出'])[-1]
                reason = '设备正被另一任务占用' if code == 75 else f'{last[-400:]}（代码 {code}）'
                raise RuntimeError(reason)
            if job['action'] in {'camera', 'grab', 'place'}:
                self._sync_artifacts(job)
            with self.lock:
                job['state'] = 'cancelled' if job.get('cancel_requested') else 'completed'
        except Exception as error:
            self.log(job, str(error), 'error')
            with self.lock:
                job.update(state='failed', error=str(error))
        finally:
            if timer:
                timer.cancel()
            if process is not None and job['action'] in {'camera', 'grab', 'place'} and job['state'] == 'failed':
                self._sync_artifacts(job)
            if process is not None and process.poll() is not None:
                process.stdin.close()
                process.stdout.close()
            with self.lock:
                job['finished_at'] = time.time()
                self.persist(job)
                try:
                    self.maintain_history()
                except Exception as error:
                    self.log(job, f'历史清理失败：{error}', 'warning')
                    self.persist(job)
                self.active, self.process = None, None

    def _sync_artifacts(self, job):
        if job['action'] not in {'camera', 'grab', 'place'}:
            return
        stem = 'table_observation' if job['action'] == 'place' else 'observation'
        directory = self.runs / job['id']
        directory.mkdir(parents=True, exist_ok=True)
        command = ['rsync', '-a', '-e', f'ssh -o BatchMode=yes -o ConnectTimeout=6 -o ControlMaster=no -o ControlPath={self.control_path}']
        for name in (f'{stem}.png', f'{stem}_mask.png', f'{stem}.npz', f'{stem}_raw.npz',
                     'grab.json', 'place.json', 'result.json'):
            command.append('--include=' + name)
        command += ['--exclude=*', f'{self.host}:{REMOTE_ROOT}/runs/gui/{job["id"]}/', str(directory) + '/']
        try:
            result = subprocess.run(command, capture_output=True, text=True, timeout=20)
            if result.returncode:
                self.log(job, '图像回传未完成：' + result.stderr.strip()[:500], 'warning')
            self._render_artifacts(directory, stem)
            with self.lock:
                for key, name in [('rgb', f'{stem}.png'), ('mask', f'{stem}_mask.png'),
                                  ('depth', 'depth.png'), ('overlay', 'overlay.png')]:
                    path = directory / name
                    if path.is_file():
                        job['images'][key] = f'/artifacts/{job["id"]}/{name}?v={path.stat().st_mtime_ns}'
        except Exception as error:
            self.log(job, '图像回传失败：' + str(error), 'warning')

    @staticmethod
    def _render_artifacts(directory, stem):
        import numpy as np
        from PIL import Image
        source = directory / f'{stem}.npz'
        if not source.is_file():
            source = directory / f'{stem}_raw.npz'
        if not source.is_file():
            return
        with np.load(source, allow_pickle=False) as scene:
            depth = scene['depth_m']
            valid = np.isfinite(depth) & (depth > .05) & (depth < 1.5)
            value = np.clip((depth - .15) / 1.1, 0, 1)
            colors = np.stack([255 * value, 255 * (1 - np.abs(2 * value - 1)), 255 * (1 - value)], axis=-1)
            colors[~valid] = 0
            Image.fromarray(colors.astype(np.uint8)).save(directory / 'depth.png')
            if 'mask' in scene:
                rgb, mask = scene['rgb'].copy(), scene['mask'].astype(bool)
                rgb[mask] = (.55 * rgb[mask] + .45 * np.array([255, 184, 50])).astype(np.uint8)
                Image.fromarray(rgb).save(directory / 'overlay.png')

    def snapshot(self):
        with self.lock:
            current = self.active or (self.jobs[-1] if self.jobs else None)
            return copy.deepcopy(dict(host=self.host, busy=self.active is not None,
                services=self.service_state(), status=self.edge_status, current=current, visualization=self.visualization,
                storage=dict(local=self.storage, remote=self.remote_storage),
                history=[{k:j.get(k) for k in ('id', 'action', 'name', 'state', 'started_at', 'error')}
                         for j in reversed(self.jobs[-12:])]))


def make_server(console, port=8610):
    token = secrets.token_urlsafe(32)
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(10.)

        def valid_host(self):
            return self.headers.get('Host') in {f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}'}

        def send(self, status, body, mime='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Referrer-Policy', 'no-referrer')
            self.send_header('Content-Security-Policy', f"default-src 'self'; img-src 'self' data:; frame-src http://127.0.0.1:{console.viewer_port}; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if not self.valid_host():
                self.send(403, {'error':'invalid host'}); return
            path = urlsplit(self.path).path
            if path == '/api/state':
                self.send(200, console.snapshot()); return
            if path == '/favicon.ico':
                self.send(204, b''); return
            if path in ('/', '/app.css', '/app.js'):
                name = 'index.html' if path == '/' else path[1:]
                data = (HERE / 'console' / name).read_bytes()
                if path == '/':
                    data = data.replace(b'__CSRF_TOKEN__', token.encode())
                    data = data.replace(b'__VIEWER_PORT__', str(console.viewer_port).encode())
                mime = {'/':'text/html; charset=utf-8', '/app.css':'text/css', '/app.js':'text/javascript'}[path]
                self.send(200, data, mime); return
            match = re.fullmatch(r'/artifacts/([0-9a-f]{32})/([a-z_]+\.png)', path)
            if match:
                image = console.runs / match[1] / match[2]
                if image.is_file():
                    self.send(200, image.read_bytes(), 'image/png'); return
            self.send(404, {'error':'not found'})

        def do_POST(self):
            origin = self.headers.get('Origin')
            expected = f'http://{self.headers.get("Host")}'
            if (not self.valid_host() or (origin and origin != expected)
                    or not secrets.compare_digest(self.headers.get('X-CSRF-Token', ''), token)
                    or self.headers.get('Content-Type') != 'application/json'):
                self.send(403, {'error':'请求校验失败，请刷新本机页面'}); return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 4096 or self.headers.get('Transfer-Encoding'):
                    raise ValueError('请求长度无效')
                data = json.loads(self.rfile.read(length))
                if self.path == '/api/jobs':
                    job = console.start(data['action'], data.get('name', ''),
                        acknowledge=data.get('acknowledge', False), empty_run=data.get('empty_run', False))
                    self.send(202, {'job':job})
                elif self.path == '/api/confirm':
                    console.confirm(data['job_id'], data['decision'])
                    self.send(200, {'ok':True})
                elif self.path == '/api/services':
                    console.start_services()
                    self.send(202, {'ok':True})
                elif self.path == '/api/replay':
                    console.replay_saved(data['action'])
                    self.send(200, {'ok':True})
                else:
                    self.send(404, {'error':'unknown action'})
            except (KeyError, TypeError, ValueError, RuntimeError, OSError) as error:
                self.send(409, {'error':str(error)})

        def log_message(self, *args):
            pass

    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='smalldog')
    parser.add_argument('--port', type=int, default=8610)
    parser.add_argument('--viewer-port', type=int, help='local display-only viewer port (default: port + 1)')
    parser.add_argument('--runs', type=Path, default=HERE / 'runs/console')
    args = parser.parse_args()
    console = Console(args.host, args.runs)
    console.viewer_port = args.viewer_port or args.port + 1
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(('127.0.0.1', console.viewer_port))
        except OSError:
            parser.error(f'三维预览端口 {console.viewer_port} 已被占用，请使用 --viewer-port 选择空闲端口')
    console.show_trajectory('grab')
    server = make_server(console, args.port)
    viewer = subprocess.Popen([str(HERE / '.venv/bin/python'), str(HERE / 'arm_console_view.py'),
        '--snapshot', str(console.runs / 'trajectory.json'), '--port', str(console.viewer_port)])
    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)  # The viewer and link must not outlive the console.
    console.start('status')
    print(f'机械臂控制台：http://127.0.0.1:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        console.close_link()
        viewer.terminate()
        try:
            viewer.wait(timeout=5)
        except subprocess.TimeoutExpired:
            viewer.kill()
            viewer.wait()


if __name__ == '__main__':
    main()
