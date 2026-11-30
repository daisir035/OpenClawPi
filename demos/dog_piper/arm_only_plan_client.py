"""Edge side of planning: send one observation to the PC, or plan here if none is set.

Stdlib and NumPy only, so the board imports it without loading SciPy or PyBullet.
Only an observation goes up and only joint targets come back; the board still
checks every plan against its own capture, pose and clocks before moving.
"""
import argparse
import json
import os
import struct
import subprocess
import sys
import time
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, Request, build_opener

import numpy as np

HERE = Path(__file__).resolve().parent
PROTOCOL = 1
DEFAULT_URL = 'http://127.0.0.1:8604'
MAX_REQUEST_BYTES = 8 * 1024 * 1024
MAX_RESPONSE_BYTES = 1024 * 1024
PLACE_PHASES = ['observe_release', 'released_retreat', 'untwist', 'home']


def frame(meta, capture_bytes):
    header = json.dumps(meta, ensure_ascii=False).encode()
    return struct.pack('>I', len(header)) + header + capture_bytes


def unframe(body):
    if len(body) < 4:
        raise ValueError('incomplete planning request')
    length = struct.unpack('>I', body[:4])[0]
    if length > 65536 or 4 + length >= len(body):
        raise ValueError('invalid planning request framing')
    return json.loads(body[4:4 + length]), body[4 + length:]


def request(url, path, body=b'', timeout=45.):
    parsed = urlsplit(url)
    if parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost'):
        raise ValueError('planner URL must be a loopback HTTP address; use the SSH tunnel')
    opener = build_opener(ProxyHandler({}))
    try:
        with opener.open(Request(url.rstrip('/') + path, data=body, method='POST'), timeout=timeout) as response:
            data = response.read(MAX_RESPONSE_BYTES + 1)
    except HTTPError as error:
        detail = error.read(4096).decode('utf-8', errors='replace')
        try:
            detail = json.loads(detail)['error']
        except (ValueError, KeyError, TypeError):
            pass
        raise RuntimeError(f'planning failed: {detail}') from None
    except (URLError, TimeoutError, OSError) as error:
        raise RuntimeError(f'PC planner unreachable ({error}); start run_split_from_pc.sh serve and tunnel') from None
    if len(data) > MAX_RESPONSE_BYTES:
        raise RuntimeError('oversized planner response')
    result = json.loads(data)
    if not isinstance(result, dict) or result.get('protocol') != PROTOCOL:
        raise RuntimeError('unsupported planner protocol; deploy matching code')
    return result


def ready(url=None):
    request(url or os.environ.get('DOG_PIPER_PLAN_URL', DEFAULT_URL), '/ready', timeout=10.)


def plan_local(kind, capture, output, grasp_plan, empty_run):
    python = Path(os.environ.get('DOG_PIPER_PLANNER_PYTHON', str(HERE / '.venv/bin/python')))
    if not python.is_file():
        raise RuntimeError(f'planning environment missing: {python}')
    command = [str(python), str(HERE / ('arm_only_plan_grasp.py' if kind == 'grasp' else 'arm_only_plan_place.py')),
               '--capture', str(capture)]
    if kind == 'place':
        command += ['--grasp-plan', str(grasp_plan)] + (['--empty-run'] if empty_run else [])
    subprocess.run(command + ['--output', str(output)], check=True)


def plan(kind, capture, output, *, grasp_plan=None, empty_run=False):
    url = os.environ.get('DOG_PIPER_PLAN_URL')
    if not url:
        plan_local(kind, capture, output, grasp_plan, empty_run)
        return
    from arm_only_events import emit
    capture, output = Path(capture), Path(output)
    payload = capture.read_bytes()
    if len(payload) > MAX_REQUEST_BYTES:
        raise RuntimeError('observation exceeds the planner request limit')
    with np.load(capture, allow_pickle=False) as scene:
        captured_at = float(scene['captured_at'])
    meta = dict(kind=kind, empty_run=empty_run, age_s=time.time() - captured_at)
    if kind == 'place':
        meta['grasp_plan'] = json.loads(Path(grasp_plan).read_text())
    emit('phase', name='plan_remote')
    started = time.monotonic()
    response = request(url, '/plan', frame(meta, payload))
    result = response['plan']
    expected = 'fresh_named_sam3_rgbd' if kind == 'grasp' else 'fresh_depth_table_rgbd'
    if result.get('source') != expected or float(result.get('captured_at', 0)) != captured_at:
        raise RuntimeError('planner returned a plan for another observation')
    result['capture_path'] = str(capture.resolve())
    result['planned_on'] = 'pc'
    if kind == 'place':
        result['grasp_plan'] = str(Path(grasp_plan).resolve())
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    elapsed = time.monotonic() - started
    output.with_name(output.stem + '_timing.json').write_text(json.dumps(
        dict(response.get('timing', {}), round_trip_s=elapsed), indent=2))
    print(f'PC plan: {elapsed:.3f}s round trip, {len(payload)} bytes, search={result.get("grasp_search", result.get("table_analysis"))}', flush=True)
    emit('plan', action='grab' if kind == 'grasp' else 'place', plan=result)


def validate_place_plan(plan, max_age=120.):
    age = time.time() - float(plan["captured_at"])
    if plan.get("mode") != "arm_only_observed_table_place" or plan.get("source") != "fresh_depth_table_rgbd":
        raise ValueError("placement requires a newly observed tabletop plan; fixed points are not accepted")
    if not np.isfinite(age) or not 0 <= age <= max_age:
        raise RuntimeError("table observation expired; keep holding and capture/plan again")
    if [c["phase"] for c in plan.get("collision_checks", [])] != PLACE_PHASES:
        raise ValueError("placement trajectory checks are incomplete")
    for key in ("observation_joints_rad", "release_joints_rad"):
        q = np.asarray(plan[key], dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("invalid placement joints")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('check',))
    parser.add_argument('--url', default=os.environ.get('DOG_PIPER_PLAN_URL', DEFAULT_URL))
    args = parser.parse_args()
    ready(args.url)
    print(json.dumps(dict(planner_ready=True, url=args.url)), flush=True)


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError) as error:
        raise SystemExit(str(error)) from None
