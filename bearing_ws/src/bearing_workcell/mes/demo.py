"""Generate team-format synthetic logs for two FIFO workstations (virtual time)."""

import argparse
import csv
import json
from datetime import datetime, timedelta, timezone
from pathlib import Path


RUN_FIELDS = (
    "run_id", "exp_tag", "jig_ver", "mode", "record_type", "part_type", "verdict",
    "total_ms", "handover_wait_ms", "recovery_ms", "place_err_mm", "dock_pos_err_mm",
    "dock_yaw_err_deg", "fail_code", "timestamp",
)
START = datetime(2026, 12, 12, tzinfo=timezone.utc)


def simulate(tag, inspect_ms, start):
    """One part every 1.2 s. A station handles one part at a time, in arrival order."""
    available = {"INSPECT": 0, "PICK": 0}
    records, events = [], []
    for i in range(30):
        arrival = i * 1200
        queued = arrival
        common = dict(run_id=f"fifo-{tag}-{i+1:03d}", exp_tag=tag, jig_ver="v0_raw", mode="sim")
        for station, duration in (("INSPECT", inspect_ms), ("PICK", 1750)):
            started = max(queued, available[station])
            finished = started + duration
            timestamp = (start + timedelta(milliseconds=finished)).isoformat(timespec="milliseconds")
            events.append(dict(
                **common, timestamp=timestamp, state=station, event=f"{station}_DONE",
                step_ms=duration, fail_code="NONE",
                meta={"queue_wait_ms": started - queued, "synthetic": True},
            ))
            available[station] = finished
            queued = finished
        records.append(dict(
            **common, record_type="CYCLE", part_type=("606ZZ", "607ZZ", "608ZZ")[i % 3],
            verdict="OK", total_ms=finished-arrival, fail_code="NONE", timestamp=timestamp,
        ))
    return records, sorted(events, key=lambda e: e["timestamp"])


def generate(output):
    output.mkdir(parents=True, exist_ok=False)
    with (output / "runs.csv").open("w", encoding="utf-8", newline="") as runs, (
        output / "events.jsonl"
    ).open("w", encoding="utf-8", newline="\n") as events:
        writer = csv.DictWriter(runs, fieldnames=RUN_FIELDS, lineterminator="\n")
        writer.writeheader()
        for tag, duration, start in [
            ("baseline_sim", 140, START), ("dev_test", 2400, START + timedelta(hours=1)),
        ]:
            records, timeline = simulate(tag, duration, start)
            writer.writerows(records)
            for item in timeline:
                events.write(json.dumps(item, ensure_ascii=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New directory for the synthetic snapshot")
    generate(parser.parse_args().output)
