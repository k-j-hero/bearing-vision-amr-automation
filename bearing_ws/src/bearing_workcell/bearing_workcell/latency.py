"""Repeated read-only SIM requests. Keep the discovery and request clocks separate."""
import argparse
import os
from pathlib import Path
from time import monotonic, sleep

import numpy as np
import rclpy
from bearing_interfaces.srv import InspectPart

from .evidence import dump, new_run
from .hil import usb_environment
from .inspection import INSPECT_TARGET_MS
from .settings import CFG, timeout


def check_service(node):
    owners = [(name, ns, types)
              for name, ns in node.get_node_names_and_namespaces()
              for service, types in node.get_service_names_and_types_by_node(name, ns)
              if service == '/cell/inspect']
    if owners != [('jetson_sim_vision', '/', ['bearing_interfaces/srv/InspectPart'])]:
        raise RuntimeError('Expected only the Jetson simulation inspection service')


def summarize(calls):
    if len(calls) != 30 or any(
        (c['part_type'], c['verdict'], c['fail_code']) != ('608ZZ', 'OK', 'NONE')
        or type(c['server_ms']) is not int or type(c['rtt_ms']) not in (int, float)
        or not 0 < c['server_ms'] <= c['rtt_ms'] + .5
        or not c['rtt_ms'] < timeout('inspect_service')*1000 for c in calls
    ):
        raise ValueError('Incomplete or inconsistent service results')
    result = {}
    for key in ('server_ms', 'rtt_ms'):
        later = [c[key] for c in calls[1:]]
        result[key] = dict(first=calls[0][key], later_median=float(np.median(later)),
                           later_p95=float(np.percentile(later, 95)), maximum=max(later+[calls[0][key]]))
    result['within_target'] = result['server_ms']['maximum'] < INSPECT_TARGET_MS
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--one-hz', action='store_true', help='Pace successive service calls at 1 Hz')
    args = parser.parse_args()
    if (not Path('bearing_ws/src/bearing_workcell').is_dir() or CFG['system']['mode'] != 'sim'
            or CFG['system']['exp_tag'] != 'dev_test'):
        raise RuntimeError('Run from the project root')
    folder = new_run(Path.cwd(), 'latency')
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node = rclpy.create_node('part_a_sim_latency')
    client = node.create_client(InspectPart, '/cell/inspect')
    data, summary = [], None
    print('Service timing', folder, flush=True)
    try:
        begin = monotonic()
        budget = timeout('inspect_service')
        if not client.wait_for_service(timeout_sec=budget):
            raise TimeoutError('COM_TIMEOUT')
        check_service(node)
        discovery = (monotonic()-begin)*1000
        for i in range(30):
            if args.one_hz and i:
                sleep(max(0., start + 1. - monotonic()))
            start = monotonic()
            future = client.call_async(InspectPart.Request(trigger=True))
            rclpy.spin_until_future_complete(node, future, timeout_sec=budget)
            elapsed = (monotonic()-start)*1000
            if not future.done() or elapsed >= budget*1000:
                future.cancel()
                raise TimeoutError('COM_TIMEOUT')
            result = future.result()
            data.append(dict(rtt_ms=elapsed, server_ms=result.step_ms, verdict=result.verdict,
                             part_type=result.part_type, fail_code=result.fail_code))
            if (result.verdict, result.part_type, result.fail_code) != ('OK', '608ZZ', 'NONE'):
                raise RuntimeError(data[-1])
        check_service(node)
        summary = summarize(data)
        print('First and subsequent requests', summary, flush=True)
        print('Discovery ms', round(discovery, 2), folder)
        if not summary['within_target']:
            raise SystemExit(f'Inspection must take less than {INSPECT_TARGET_MS} ms')
    finally:
        try:
            dump(folder/'timing.json', dict(discovery_ms=locals().get('discovery'), calls=data,
                                            one_hz=args.one_hz, summary=summary))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
