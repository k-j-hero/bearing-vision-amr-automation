"""Repeated read-only SIM requests. Keep the discovery and request clocks separate."""
import os
from pathlib import Path
from time import monotonic

import numpy as np
import rclpy
from bearing_interfaces.srv import InspectPart

from .evidence import dump, new_run
from .hil import usb_environment
from .settings import timeout


def main():
    if not Path('bearing_ws/src/bearing_workcell').is_dir():
        raise RuntimeError('Run from the project root')
    folder = new_run(Path.cwd(), 'latency')
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node = rclpy.create_node('part_a_sim_latency')
    client = node.create_client(InspectPart, '/cell/inspect')
    data = []
    try:
        begin = monotonic()
        budget = timeout('inspect_service')
        if not client.wait_for_service(timeout_sec=budget):
            raise TimeoutError('COM_TIMEOUT')
        if node.get_node_names().count('jetson_sim_vision') != 1:
            raise RuntimeError('USB simulator missing')
        discovery = (monotonic()-begin)*1000
        for i in range(30):
            start = monotonic()
            future = client.call_async(InspectPart.Request(trigger=True))
            rclpy.spin_until_future_complete(node, future, timeout_sec=budget)
            elapsed = (monotonic()-start)*1000
            if not future.done():
                future.cancel()
                raise TimeoutError('COM_TIMEOUT')
            result = future.result()
            data.append(dict(rtt_ms=elapsed, server_ms=result.step_ms, verdict=result.verdict,
                             part_type=result.part_type, fail_code=result.fail_code))
            if (result.verdict, result.part_type, result.fail_code) != ('OK', '608ZZ', 'NONE'):
                raise RuntimeError(data[-1])
        for k in ['rtt_ms', 'server_ms']:
            print(k, 'min, p50, p95, max', np.round(np.percentile([row[k] for row in data], [0,50,95,100]), 2))
        print('Discovery ms', round(discovery, 2), folder)
    finally:
        dump(folder/'timing.json', dict(discovery_ms=locals().get('discovery'), calls=data))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
