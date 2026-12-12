"""Read-only USB inspection probe. No robot, conveyor, slot or log commands."""
import argparse
import json
import os
from time import monotonic

from bearing_interfaces.srv import InspectPart
import rclpy

from .hil import usb_environment
from .settings import timeout


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--json", action="store_true")
    parser.add_argument('--expect', choices=['606ZZ', '607ZZ', '608ZZ', 'DUMMY_608', 'UNKNOWN'])
    parser.add_argument('--verdict', choices=['OK', 'NG', 'NONE'])
    parser.add_argument('--return-failures', action='store_true')
    args = parser.parse_args()
    os.environ.update(usb_environment('pc'))
    rclpy.init()
    node = rclpy.create_node('part_a_inspect_probe')
    client = node.create_client(InspectPart, '/cell/inspect')
    try:
        if not client.wait_for_service(timeout_sec=timeout('inspect_service')):
            raise TimeoutError('COM_TIMEOUT: Jetson service unavailable')
        then = monotonic()
        future = client.call_async(InspectPart.Request(trigger=True))
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout('inspect_service'))
        if not future.done():
            future.cancel()
            raise TimeoutError('COM_TIMEOUT')
        reply = future.result()
        if args.json:
            print(json.dumps({k:getattr(reply, k) for k in reply.get_fields_and_field_types()}))
        else:
            print(f"Round trip {(monotonic()-then)*1000:.1f}ms, {reply}", flush=True)
        if (not args.return_failures and reply.fail_code != 'NONE') or (args.expect and reply.part_type != args.expect) or (
                args.verdict and reply.verdict != args.verdict):
            raise RuntimeError('Inspection did not match expected trial')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
