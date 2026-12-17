"""Shared checks for the Part A simulation tools. No ROS graph required."""
from collections import Counter
from datetime import datetime

from audit_trial import check

COLUMNS = ('run_id,exp_tag,jig_ver,mode,record_type,part_type,verdict,total_ms,handover_wait_ms,'
           'recovery_ms,place_err_mm,dock_pos_err_mm,dock_yaw_err_deg,fail_code,timestamp').split(',')
KEYS = set('timestamp run_id exp_tag jig_ver mode state event step_ms fail_code meta'.split())
SCOPE = 'fixed_trays_cycle_only'


def check_counts(counters, cycles=()):
    """B counts every inspected part type, including marked and wrong-size rejects."""
    by_type = counters.get('by_part_type')
    check(isinstance(by_type, dict) and set(by_type) == {'606ZZ', '607ZZ', '608ZZ', 'DUMMY_608'}
          and all(type(n) is int and n >= 0 for n in by_type.values())
          and Counter(by_type) == Counter(row['part'] for row in cycles), 'Part count mismatch')


def idle_abort(event, reason):
    """The controller aborts an idle batch on both ESTOP and node teardown."""
    return (event.get('event') == 'BATCH_ABORT' and event.get('state') == 'WAIT_TRAY'
            and event.get('fail_code') == 'COM_TIMEOUT' and type(event.get('step_ms')) is int
            and event['step_ms'] == 0 and event.get('meta') == dict(reason=reason, slot=None))


def timestamp(record):
    value = datetime.fromisoformat(record['timestamp'])
    check(value.utcoffset() is not None, 'Missing controller timezone')
    return value
