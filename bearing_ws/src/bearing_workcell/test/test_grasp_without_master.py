"""Part B's taught poses, seen as seldom as its programs report them, without /cell/state."""
import json
from math import hypot, pi
import subprocess
import sys

import pytest
from std_msgs.msg import String

CODE = """
import json, sys
from math import hypot, pi
from bearing_workcell import web_look
web_look.apply()
from bearing_workcell import twin_cell as T
from bearing_workcell.settings import BENCH
poses = json.loads((web_look.logistics_share()/'config/so101_12pockets_ik_real.json').read_text())['poses']
meta = json.loads((web_look.logistics_share()/'config/so101_12pockets_ik_real.json').read_text())['meta']
rad = lambda name, grip: [(t-2048)*2*pi/4096 for t in (*poses[name][:5], grip)]
closed, opened, free = meta['grip_close'], 2500, meta.get('grip_open_release', 2280)+120
seen_close = sys.argv[1] == 'all'
cell, now, wrong = T.Objects(BENCH['base_yaw_rad']), 0., []
def tick(**state):
    global now
    now += .1
    return cell.update(state, now)
for slot in ('SLOT_A', 'SLOT_B'):
    for i in range(6):
        for _ in range(63): tick(belt='MOVING')
        tick(belt='DONE')
        tick(arm=rad('TRANSIT_HIGH', opened))
        tick(arm=rad('CONV_PICK', opened)); tick()
        if seen_close: tick(arm=rad('CONV_PICK', closed)); tick()
        held = tick(arm=rad('TRANSIT_HIGH', closed))[T.PART]
        jaws = T.jaw_point(rad('TRANSIT_HIGH', closed), BENCH['base_yaw_rad'])
        if hypot(held[0]-jaws[0], held[1]-jaws[1]) > 1e-6: wrong.append((slot, i, 'not held'))
        tick(arm=rad(f'{slot}_P{i}_PLACE', closed)); tick()
        tick(arm=rad(f'{slot}_P{i}_PLACE', free))
        after = tick()
        if after[T.PART] != T.HIDDEN: wrong.append((slot, i, 'left outside'))
print(json.dumps([wrong, sorted(cell.placed)]))
"""


@pytest.mark.parametrize('samples', ['all', 'without the closing one'])
def test_twelve_bearings_are_taken_and_placed(samples):
    done = subprocess.run([sys.executable, '-c', CODE, samples], capture_output=True, text=True, timeout=60)
    wrong, placed = json.loads(done.stdout or pytest.fail(done.stderr))
    assert wrong == [] and len(placed) == 12


def test_a_second_sender_does_not_stop_the_belt():
    from bearing_workcell import field_twin as twin
    state = twin.Observations()

    def say(name):
        state.telemetry(String(data=json.dumps(dict(type='conveyor', state=name))))
        return state.snapshot()['belt']
    assert [say(n) for n in ('IDLE', 'MOVING', 'IDLE', 'DONE', 'IDLE')] == ['IDLE', 'MOVING', 'MOVING', 'DONE', 'IDLE']
