#!/usr/bin/env python3
"""Store-and-Forward Log Shipper Runner Daemon (F-B06) for ③ RPi -> ① MES FastAPI."""

from __future__ import annotations

import argparse
import signal
import threading
from pathlib import Path
from typing import Optional

from bearing_logistics_py.config_loader import load_config
from bearing_logistics_py.log_shipper import HttpIngestTransport, LogShipper
from bearing_logistics_py.mes_bridge import env_ot_token


def run_shipper_loop(
    shipper: LogShipper,
    stop_event: threading.Event,
    poll_interval_s: float = 1.5,
) -> None:
    """Poll log_root until stop_event is set, applying shipper exponential backoff on failures."""
    while not stop_event.is_set():
        stats = shipper.poll_once()
        wait_s = shipper.current_backoff_s() if stats["failed"] else poll_interval_s
        stop_event.wait(timeout=max(0.2, wait_s))


def main(argv: Optional[list[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="Bearing Logistics Store-and-Forward Log Shipper")
    parser.add_argument("--config", default="", help="Optional path to config.yaml")
    parser.add_argument("--log-dir", default="", help="Override system.log_dir")
    parser.add_argument("--mes-url", default="", help="Override network.mes_api_url")
    parser.add_argument("--poll-interval-s", type=float, default=1.5)
    args, _ = parser.parse_known_args(argv)

    cfg = load_config(args.config or None)
    sys_cfg = cfg.get("system", {})
    net = cfg.get("network", {})
    tmo = cfg.get("timeouts_ms", {})

    log_dir = Path(args.log_dir or str(sys_cfg.get("log_dir", "logs/dev")))
    mes_url = args.mes_url or str(net.get("mes_api_url", "http://127.0.0.1:8000"))
    timeout_s = float(tmo.get("ingest_http", 2000)) / 1000.0
    token = env_ot_token()

    transport = HttpIngestTransport(base_url=mes_url, ot_token=token)
    shipper = LogShipper(
        log_root=log_dir,
        cursor_path=log_dir / ".shipper_cursor.json",
        dlq_path=log_dir / ".shipper_dlq.log",
        transport=transport,
        timeout_s=timeout_s,
    )

    stop_event = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop_event.set())

    print(f"[log_shipper] watching {log_dir} -> {mes_url} (timeout={timeout_s}s)", flush=True)
    run_shipper_loop(shipper, stop_event, poll_interval_s=args.poll_interval_s)


if __name__ == "__main__":
    main()
