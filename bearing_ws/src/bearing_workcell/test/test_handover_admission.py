from concurrent.futures import ThreadPoolExecutor
from threading import Barrier
from types import SimpleNamespace
from unittest.mock import Mock

from bearing_interfaces.action import HandoverTray
from rclpy.action import GoalResponse

from bearing_workcell import dobot_hil


def test_one_verified_tray_can_be_claimed_only_once(monkeypatch):
    node = Mock()
    node.get_service_names_and_types.return_value = []
    arm = SimpleNamespace(estop=False, interrupted=False)
    trial = SimpleNamespace(guarded=True, node=node, calls={}, call=Mock(), arm=arm)
    monkeypatch.setattr(dobot_hil.DobotHIL, 'pose', Mock())
    monkeypatch.setattr(dobot_hil, 'ActionServer', Mock())
    monkeypatch.setattr(dobot_hil, 'ActionClient', Mock())
    server = dobot_hil.DobotHIL(trial)
    goal = HandoverTray.Goal(command='LOAD_TO_AMR', target_slot='SLOT_A')

    assert server.accept(goal) == GoalResponse.REJECT
    server.before = dobot_hil.SLOT.copy()
    arm.estop = True
    assert server.accept(goal) == GoalResponse.REJECT
    arm.estop = False
    assert server.accept(HandoverTray.Goal(command='LOAD_TO_AMR', target_slot='SLOT_B')) == GoalResponse.REJECT

    barrier = Barrier(2)

    def submit():
        barrier.wait(timeout=2)
        return server.accept(goal)

    with ThreadPoolExecutor(max_workers=2) as pool:
        futures = [pool.submit(submit) for _ in range(2)]
        outcomes = [future.result(timeout=3) for future in futures]
    assert outcomes.count(GoalResponse.ACCEPT) == outcomes.count(GoalResponse.REJECT) == 1
    assert server.accept(goal) == GoalResponse.REJECT
