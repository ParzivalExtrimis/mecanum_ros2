# Copyright 2026 Aryan Hegde
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The washroom demo's sequence, free of ROS so that it can be tested with a fake navigator."""

from dataclasses import dataclass
import time


@dataclass
class StepResult:
    """How one dock or undock went."""

    name: str
    ok: bool
    attempts: int
    seconds: float


class Sequence:
    """
    Station -> each urinal -> station, once.

    ``nav`` has ``dock(dock_id) -> bool`` and ``undock(dock_type) -> bool``, each blocking until
    the action ends. ``sleep(seconds)`` waits, ``log(text)`` reports.
    """

    def __init__(self, nav, sleep, log, clock=time.monotonic):
        self.nav = nav
        self.sleep = sleep
        self.log = log
        self.clock = clock

    def _step(self, name, action, retries):
        start = self.clock()
        for attempt in range(1, retries + 2):
            self.log(f'{name}: attempt {attempt}')
            if action():
                result = StepResult(name, True, attempt, self.clock() - start)
                break
        else:
            result = StepResult(name, False, retries + 1, self.clock() - start)
        self.log(f"{name}: {'done' if result.ok else 'FAILED'} after {result.attempts} "
                 f'attempt(s), {result.seconds:.1f} s')
        return result

    def run(self, station, urinals, dock_type, start_wait, dwell, retries):
        """Run the sequence and return a StepResult per dock and undock, in order."""
        results = []
        self.log(f'waiting {start_wait:.0f} s on the station')
        self.sleep(start_wait)
        results.append(self._step(f'undock {station}', lambda: self.nav.undock(dock_type),
                                  retries))
        for urinal in urinals:
            docked = self._step(f'dock {urinal}', lambda: self.nav.dock(urinal), retries)
            results.append(docked)
            if not docked.ok:
                self.log(f'skipping {urinal}')
                continue
            self.log(f'at {urinal}: {dwell:.0f} s')
            self.sleep(dwell)
            results.append(self._step(f'undock {urinal}', lambda: self.nav.undock(dock_type),
                                      retries))
        results.append(self._step(f'dock {station}', lambda: self.nav.dock(station), retries))
        return results
