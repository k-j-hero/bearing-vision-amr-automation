"""Interrupt a real Jetson ROS action before actuator confirmation. No robot or actuator."""
import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
from time import monotonic, sleep

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from bearing_interfaces.action import PickPlace
from bearing_workcell.hil import spinning, usb_environment
from bearing_workcell.hil_action import SERVER, part_height, stopped_belt_goal
from bearing_workcell.hil_plan import JetsonPlanner
from bearing_workcell.pick_action import ENDPOINT, test_goal, wait
from bearing_workcell.settings import CFG, OFFSETS, local_only, timeout

STOP = '/cell/emergency_stop'


@contextmanager
def board(path):
    planner = JetsonPlanner(path)
    if not planner.path.is_socket():
        raise ValueError('Need an active SSH control socket')
    command = planner.remote_python('-u', '-m', 'bearing_workcell.hil_action',
                                    '--serve', '--routes', '--ros-master')
    link, peer = socket.socketpair()
    with link, peer, subprocess.Popen(command, stdin=peer, stdout=peer) as process:
        peer.close()
        try:
            link.settimeout(timeout('pick_place_action'))
            with link.makefile('rb') as stream:
                def receive():
                    line = stream.readline(16384)
                    if not line:
                        raise ConnectionError('COM_TIMEOUT: board disconnected')
                    return json.loads(line)
                ready = receive()
                if (ready['event'] != 'ready' or ready['server'] != SERVER
                        or not ready['ros_master'] or 'Jetson' not in ready['device']):
                    raise ValueError('Unexpected board')
                link.settimeout(timeout('operator_cmd_service'))
                yield receive
        finally:
            link.shutdown(socket.SHUT_WR)
            try:
                process.wait(timeout=timeout('inspect_service'))
            except subprocess.TimeoutExpired:
                process.kill()
        if process.returncode:
            raise RuntimeError('Board server did not close cleanly')


def verify(node, receive):
    def await_response(future):
        return wait(future, monotonic()+timeout('operator_cmd_service'))

    client = ActionClient(node, PickPlace, ENDPOINT)
    stop = node.create_publisher(Bool, STOP, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        if not client.wait_for_server(timeout_sec=timeout('inspect_service')):
            raise TimeoutError('COM_TIMEOUT: simulated action server')
        end = monotonic()+timeout('inspect_service')
        while True:
            owners = [x.node_name for x in node.get_publishers_info_by_topic(ENDPOINT+'/_action/feedback')]
            listeners = [x.node_name for x in node.get_subscriptions_info_by_topic(STOP)]
            if owners == [SERVER] and listeners == [SERVER] and node.count_publishers(STOP) == 1:
                break
            if monotonic() > end:
                raise RuntimeError('Expected isolated USB simulation endpoints')
            sleep(.02)
        x, y, z = OFFSETS['conveyor_pick_zone']
        goal = test_goal(0, [x, y, z+part_height('608ZZ')])
        handle = await_response(client.send_goal_async(goal))
        if not handle.accepted or not stopped_belt_goal(goal):
            raise RuntimeError('Control request was rejected')
        ticket = bytes(handle.goal_id.uuid).hex()
        event = receive()
        if event['event'] != 'execute' or event['ticket'] != ticket:
            raise RuntimeError('Missing active ticket')
        # Never send the SSH confirmation required for movement.
        result = handle.get_result_async()
        start = monotonic()
        stop.publish(Bool(data=True))
        event = receive()
        ack_ms = (monotonic()-start)*1000
        reply = await_response(result)
        if (event != dict(event='interrupt',ticket=ticket) or reply.status != GoalStatus.STATUS_ABORTED
                or reply.result.success or reply.result.fail_code != 'JIG_GRASP_FAIL'):
            raise RuntimeError('Expected an interrupted action')
        if await_response(client.send_goal_async(goal)).accepted:
            raise RuntimeError('Goal accepted after emergency stop')
        print(json.dumps(dict(ticket=ticket, ack_ms=ack_ms, status=reply.status,
                              failure=reply.result.fail_code, rejected_next=True, actuated=False)))
    finally:
        client.destroy()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jetson-plan-socket', type=Path, required=True)
    args = parser.parse_args()
    local_only()
    if CFG['system']['mode'] != 'sim' or CFG['system']['exp_tag'] != 'dev_test':
        raise ValueError('Use the simulation test profile')
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    observer = rclpy.create_node('part_a_usb_stop_test')
    try:
        with board(args.jetson_plan_socket) as receive_event, spinning(observer, multi=True):
            verify(observer, receive_event)
    finally:
        observer.destroy_node()
        rclpy.try_shutdown()
