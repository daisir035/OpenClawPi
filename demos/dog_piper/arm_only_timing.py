"""Persist elapsed stage times beside an observation or plan, including failures."""
import json
import sys
import time
from contextlib import contextmanager
from pathlib import Path


class Timings:
    def __init__(self, output):
        output = Path(output)
        self.path = output.with_name(output.stem + "_timing.json")
        self.started = time.perf_counter()
        self.stages = {}
        self.last_failed_stage = None

    @contextmanager
    def stage(self, name):
        from arm_only_events import emit
        emit('phase', name=name)
        start = time.perf_counter()
        try:
            yield
        except BaseException:
            self.last_failed_stage = name
            raise
        finally:
            elapsed = time.perf_counter() - start
            self.stages[name] = self.stages.get(name, 0.) + elapsed
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.write_text(json.dumps(dict(stages_s=self.stages,
                total_s=time.perf_counter() - self.started, last_failed_stage=self.last_failed_stage), indent=2))
            print(f"[Timing] {name}: {elapsed:.3f}s", file=sys.stderr, flush=True)
