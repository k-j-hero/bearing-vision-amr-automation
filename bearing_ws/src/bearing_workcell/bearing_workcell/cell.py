"""ROS and loopback Modbus endpoints for the Part A developer bench."""
import asyncio
from threading import Thread

from pymodbus.datastore import ModbusServerContext
from pymodbus.server import ModbusTcpServer
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from .conveyor import GazeboBelt, Registers, run_feeds
from .settings import LOCAL, PORT, UNIT, local_only, timeout


def spin(executor):
    try:
        executor.spin()
    except ExternalShutdownException:
        pass


async def run(node):
    mode = node.declare_parameter('mode', '').value
    compressed = node.declare_parameter('compressed', False).value
    part = node.declare_parameter("part", "608ZZ").value
    if mode not in ('sim', 'mock'):
        raise ValueError('Bench supports sim and mock only')
    trial = node.declare_parameter('trial_picks', 0).value
    route_feed = node.declare_parameter('route_feed', False).value
    spawn_seed = node.declare_parameter('spawn_seed', -1).value
    if mode != 'sim' and spawn_seed != -1:
        raise ValueError('Random belt entry requires simulation')
    registers = Registers()
    loop = asyncio.get_running_loop()
    node.create_subscription(Bool, '/cell/emergency_stop',
                             lambda msg: loop.call_soon_threadsafe(registers.emergency, msg.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    if mode == 'mock':
        from .mock import MockDevices
        MockDevices(node, compressed)
    belt = GazeboBelt(node, part, trial, route_feed=route_feed, spawn_seed=spawn_seed) if mode == 'sim' else None
    server = ModbusTcpServer(ModbusServerContext(slaves={UNIT: registers}, single=False),
                             address=(LOCAL, PORT))
    try:
        if not await asyncio.wait_for(server.listen(), timeout('modbus_io')):
            raise RuntimeError(f'Cannot open {LOCAL}:{PORT}')
        node.get_logger().info(f'{mode} Modbus {LOCAL}:{PORT} unit={UNIT}, compressed={compressed}')
        await run_feeds(node, registers, belt)
    finally:
        await server.shutdown()


def main():
    local_only()
    rclpy.init()
    node = rclpy.create_node('part_a_bench')
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    thread = Thread(target=spin, args=(executor,), daemon=True)
    thread.start()
    try:
        asyncio.run(run(node))
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        thread.join(timeout('modbus_io'))
