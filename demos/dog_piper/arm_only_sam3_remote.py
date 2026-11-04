"""Single-frame SAM3 over a loopback HTTP endpoint carried by SSH.

Only lossless RGB and packed masks cross the tunnel. No camera, CAN, depth,
robot command or client-controlled filesystem path is exposed by this service.
"""
import argparse
import base64
import io
import json
import re
import tempfile
import time
import uuid
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import quote, unquote, urlsplit
from urllib.request import ProxyHandler, Request, build_opener

import numpy as np
from PIL import Image

PROTOCOL = 1
DEFAULT_URL = 'http://127.0.0.1:8603'
MAX_IMAGE_BYTES = 2 * 1024 * 1024
MAX_RESPONSE_BYTES = 256 * 1024
MAX_PIXELS = 1280 * 720


def target_name(name):
    if not isinstance(name, str) or not name.strip() or len(name) > 256:
        raise ValueError('a target name of 1–256 characters is required')
    return name.strip()


def validate_rgb(rgb):
    rgb = np.asarray(rgb)
    if (rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3
            or min(rgb.shape[:2]) < 1 or rgb.shape[0] * rgb.shape[1] > MAX_PIXELS):
        raise ValueError('RGB must be an HxWx3 uint8 image of at most 1280x720 pixels')
    return rgb


class RemoteSam3:
    def __init__(self, url=DEFAULT_URL, timeout=10.):
        parsed = urlsplit(url)
        if (parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost')
                or parsed.username or parsed.password or parsed.query or parsed.fragment
                or parsed.path not in ('', '/')):
            raise ValueError('SAM3 URL must be a loopback HTTP address; use an SSH tunnel')
        self.url = url.rstrip('/')
        self.timeout = timeout
        self.metrics = {}
        self.opener = build_opener(ProxyHandler({}))

    def _request(self, path, body=b'', headers=None, timeout=None):
        request = Request(self.url + path, data=body, headers=headers or {}, method='POST')
        try:
            with self.opener.open(request, timeout=self.timeout if timeout is None else timeout) as response:
                data = response.read(MAX_RESPONSE_BYTES + 1)
            if len(data) > MAX_RESPONSE_BYTES:
                raise RuntimeError('oversized SAM3 response')
            result = json.loads(data)
            if not isinstance(result, dict) or result.get('protocol') != PROTOCOL:
                raise RuntimeError('unsupported SAM3 response protocol')
            return result
        except HTTPError as error:
            detail = error.read(2048).decode('utf-8', errors='replace')
            raise RuntimeError(f'SAM3 request failed ({error.code}): {detail}') from error
        except (URLError, TimeoutError, OSError, ValueError) as error:
            raise RuntimeError(f'SAM3 request failed: {error}') from error

    def ready(self):
        response = self._request('/ready', timeout=90.)
        if response.get('ready') is not True:
            raise RuntimeError('remote SAM3 is not ready')

    def segment(self, rgb, name):
        rgb, name = validate_rgb(rgb), target_name(name)
        started = time.monotonic()
        image = io.BytesIO()
        Image.fromarray(rgb).save(image, format='PNG', compress_level=1)
        payload = image.getvalue()
        if len(payload) > MAX_IMAGE_BYTES:
            raise ValueError('RGB PNG exceeds request limit')
        frame_id = uuid.uuid4().hex
        request_started = time.monotonic()
        response = self._request('/segment', payload, {'Content-Type':'image/png',
            'X-Frame-ID':frame_id, 'X-Target':quote(name, safe='')})
        elapsed = time.monotonic() - request_started
        if elapsed > self.timeout:
            raise RuntimeError('SAM3 request failed: response exceeded request deadline')
        if response.get('frame_id') != frame_id or response.get('name') != name:
            raise RuntimeError('SAM3 returned another frame or target')
        if response.get('shape') != list(rgb.shape[:2]):
            raise RuntimeError('SAM3 returned a different image shape')
        try:
            packed = base64.b64decode(response['mask'], validate=True)
            pixels = rgb.shape[0] * rgb.shape[1]
            if len(packed) != (pixels + 7) // 8:
                raise ValueError('invalid packed mask length')
            mask = np.unpackbits(np.frombuffer(packed, dtype=np.uint8), count=pixels).reshape(rgb.shape[:2]).astype(bool)
            score = float(response['score'])
            if not np.isfinite(score) or not .5 <= score <= 1. or int(mask.sum()) < 100:
                raise ValueError('mask or confidence is invalid')
        except (KeyError, TypeError, ValueError) as error:
            raise RuntimeError(f'invalid SAM3 mask response: {error}') from error
        self.metrics = dict(rgb_bytes=len(payload), packed_mask_bytes=len(packed),
            request_s=elapsed, total_s=time.monotonic() - started,
            server_inference_s=response.get('inference_s'))
        return mask, score


class LocalGpu:
    """Adapt the existing private persistent worker without duplicating the model."""
    def ready(self):
        from arm_only_sam3 import ensure_ready
        self.endpoint = ensure_ready()

    def segment(self, rgb, name):
        from arm_only_sam3 import segment
        self.ready()
        with tempfile.TemporaryDirectory(prefix='openclawpi-rgb-') as directory:
            capture = Path(directory) / 'rgb.npz'
            np.savez(capture, rgb=rgb)
            return segment(capture, name, socket_path=self.endpoint)


def make_server(port, ready, infer):
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(10.)

        def reply(self, status, result):
            body = json.dumps(dict(result, protocol=PROTOCOL), allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            self.connection.settimeout(10.)
            try:
                length = int(self.headers.get('Content-Length', '-1'))
                if not 0 <= length <= MAX_IMAGE_BYTES:
                    raise ValueError('invalid or oversized RGB payload')
                if self.headers.get('Transfer-Encoding'):
                    raise ValueError('chunked requests are unsupported')
                body = self.rfile.read(length)
                if len(body) != length:
                    raise ValueError('incomplete RGB payload')
                if self.path == '/ready':
                    if body:
                        raise ValueError('ready request must have an empty body')
                    ready()
                    self.reply(200, dict(ready=True))
                    return
                if self.path != '/segment':
                    self.reply(404, dict(error='unknown endpoint'))
                    return
                frame_id = self.headers.get('X-Frame-ID', '')
                if not re.fullmatch('[0-9a-f]{32}', frame_id):
                    raise ValueError('invalid frame ID')
                name = target_name(unquote(self.headers.get('X-Target', '')))
                with Image.open(io.BytesIO(body)) as image:
                    if image.format != 'PNG' or image.mode != 'RGB' or image.width * image.height > MAX_PIXELS:
                        raise ValueError('expected a bounded lossless RGB PNG')
                    rgb = validate_rgb(np.array(image))
                start = time.monotonic()
                mask, score = infer(rgb, name)
                mask = np.asarray(mask)
                if mask.dtype != bool or mask.shape != rgb.shape[:2]:
                    raise RuntimeError('inference returned an invalid mask shape/type')
                self.reply(200, dict(frame_id=frame_id, name=name, shape=list(mask.shape),
                    mask=base64.b64encode(np.packbits(mask).tobytes()).decode(),
                    score=float(score), inference_s=time.monotonic() - start))
            except (ValueError, OSError) as error:
                self.reply(400, dict(error=str(error)))
            except Exception as error:
                self.reply(503, dict(error=f'{type(error).__name__}: {error}'))

        def log_message(self, *args):
            pass

    return HTTPServer(('127.0.0.1', port), Handler)


def camera_diagnostic(client, name, output):
    """Read-only camera/SAM3 proof; deliberately lacks arm pose and base transform."""
    from arm_only_perception import capture_rgbd
    from arm_only_events import emit

    emit('phase', name='sam3_ready')
    client.ready()
    emit('phase', name='rgbd_capture')
    scene, sync = capture_rgbd()
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output.with_name(output.stem + '_raw.npz'), **scene,
        source='camera_only_sam3_diagnostic', motion_ready=False,
        rgbd_delta_ms=sync['delta_ms'], timestamp_domain=sync['timestamp_domain'])
    Image.fromarray(scene['rgb']).save(output.with_suffix('.png'))
    emit('phase', name='sam3_segment')
    mask, score = client.segment(scene['rgb'], name)
    np.savez_compressed(output, **scene, mask=mask, score=score, object_name=name,
        source='camera_only_sam3_diagnostic', motion_ready=False,
        rgbd_delta_ms=sync['delta_ms'], timestamp_domain=sync['timestamp_domain'])
    Image.fromarray(mask.astype(np.uint8) * 255).save(output.with_name(output.stem + '_mask.png'))
    return dict(score=score, mask_pixels=int(mask.sum()), camera_connected=True,
        motion_ready=False, can_connected=False, **client.metrics)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('serve', 'check', 'segment', 'camera'))
    parser.add_argument('--url', default=DEFAULT_URL)
    parser.add_argument('--port', type=int, default=8603)
    parser.add_argument('--capture', type=Path, help='saved NPZ; never opens camera or CAN')
    parser.add_argument('--object')
    parser.add_argument('--output-mask', type=Path)
    parser.add_argument('--output', type=Path, help='camera-only diagnostic NPZ')
    args = parser.parse_args()
    if args.action == 'serve':
        gpu = LocalGpu()
        gpu.ready()
        server = make_server(args.port, gpu.ready, gpu.segment)
        print(f'SAM3 RGB service ready: http://127.0.0.1:{server.server_port}', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.server_close()
        return
    client = RemoteSam3(args.url)
    if args.action == 'camera':
        if not args.object or args.output is None:
            parser.error('camera requires --object and --output')
        result = camera_diagnostic(client, target_name(args.object), args.output)
        print(json.dumps(result, indent=2))
        from arm_only_events import emit
        emit('result', result=result)
        return
    client.ready()
    if args.action == 'check':
        print(json.dumps(dict(ready=True, hardware_connected=False)))
        from arm_only_events import emit
        emit('result', result=dict(ready=True, hardware_connected=False))
        return
    if args.capture is None or not args.object:
        parser.error('segment requires --capture and --object')
    with np.load(args.capture, allow_pickle=False) as capture:
        mask, score = client.segment(capture['rgb'], args.object)
    if args.output_mask:
        args.output_mask.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(mask.astype(np.uint8) * 255).save(args.output_mask)
    print(json.dumps(dict(score=score, mask_pixels=int(mask.sum()), hardware_connected=False,
        **client.metrics), indent=2))


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError) as error:
        raise SystemExit(str(error)) from None
