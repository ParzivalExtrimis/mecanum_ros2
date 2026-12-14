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

"""The washroom sequence: station -> urinals -> station, with one retry and skips."""

from mecanum_washroom_demo.sequence import Sequence

URINALS = ['urinal_1', 'urinal_2', 'urinal_3', 'urinal_4']


class FakeNav:
    """Record dock and undock calls; ``fail`` maps a call to how many times it fails first."""

    def __init__(self, fail=None):
        self.calls = []
        self.fail = dict(fail or {})

    def _answer(self, call):
        self.calls.append(call)
        if self.fail.get(call, 0) > 0:
            self.fail[call] -= 1
            return False
        return True

    def dock(self, dock_id):
        return self._answer(('dock', dock_id))

    def undock(self, dock_type):
        return self._answer(('undock', dock_type))


def run(nav):
    sleeps = []
    results = Sequence(nav, sleeps.append, lambda msg: None).run(
        station='station', urinals=URINALS, dock_type='front_dock', start_wait=5.0,
        dwell=5.0, retries=1)
    return results, sleeps


def test_order():
    nav = FakeNav()
    results, sleeps = run(nav)
    expected = [('undock', 'front_dock')]
    for u in URINALS:
        expected += [('dock', u), ('undock', 'front_dock')]
    expected.append(('dock', 'station'))
    assert nav.calls == expected
    assert sleeps == [5.0] * 5
    assert all(r.ok and r.attempts == 1 for r in results)
    assert [r.name for r in results][-1] == 'dock station'


def test_retry_once_then_skip():
    nav = FakeNav(fail={('dock', 'urinal_2'): 99})
    results, sleeps = run(nav)
    assert nav.calls.count(('dock', 'urinal_2')) == 2
    i = nav.calls.index(('dock', 'urinal_2'))
    assert nav.calls[i + 2] == ('dock', 'urinal_3')       # no undock after a failed dock
    assert sleeps == [5.0] * 4                            # no dwell at urinal_2
    failed = [r for r in results if not r.ok]
    assert [(r.name, r.attempts) for r in failed] == [('dock urinal_2', 2)]
    assert results[-1].name == 'dock station' and results[-1].ok


def test_retry_succeeds():
    nav = FakeNav(fail={('dock', 'urinal_1'): 1})
    results, _ = run(nav)
    first = next(r for r in results if r.name == 'dock urinal_1')
    assert first.ok and first.attempts == 2


def test_station_failure_reported():
    nav = FakeNav(fail={('dock', 'station'): 99})
    results, _ = run(nav)
    assert nav.calls.count(('dock', 'station')) == 2
    assert results[-1].name == 'dock station' and not results[-1].ok


def test_failed_undock_from_urinal_still_moves_on():
    nav = FakeNav(fail={('undock', 'front_dock'): 3})    # the station undock and urinal_1's
    results, _ = run(nav)
    assert ('dock', 'urinal_1') in nav.calls and ('dock', 'urinal_2') in nav.calls
    undocks = [r for r in results if r.name.startswith('undock')]
    assert not undocks[0].ok and undocks[0].attempts == 2
    assert results[-1].ok
