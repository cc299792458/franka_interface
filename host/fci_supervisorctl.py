#!/usr/bin/env python3
"""CLI for the local FCI supervisor control socket and status file."""

import argparse
import json
import os
from pathlib import Path
import socket
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "command",
        choices=("status", "start", "clear-fault"),
        help="supervisor operation",
    )
    parser.add_argument(
        "--state-dir",
        default=os.environ.get("FCI_SUPERVISOR_STATE_DIR", "/run/fci_ros_supervisor"),
    )
    args = parser.parse_args()
    state_dir = Path(args.state_dir)
    status_path = state_dir / "status.json"
    socket_path = state_dir / "control.sock"

    if args.command == "status":
        try:
            print(status_path.read_text(), end="")
            return 0
        except OSError as exc:
            print("status unavailable: {}".format(exc), file=sys.stderr)
            return 1

    if os.geteuid() != 0:
        print("{} requires root; use sudo".format(args.command), file=sys.stderr)
        return 2
    command = "start" if args.command == "start" else "clear_fault"
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(5.0)
            client.connect(str(socket_path))
            client.sendall(
                (json.dumps({"command": command}) + "\n").encode("utf-8")
            )
            response = b""
            while not response.endswith(b"\n"):
                chunk = client.recv(4096)
                if not chunk:
                    break
                response += chunk
        result = json.loads(response.decode("utf-8"))
    except (OSError, ValueError) as exc:
        print("control request failed: {}".format(exc), file=sys.stderr)
        return 1

    print(json.dumps(result, indent=2, sort_keys=True))
    return 0 if result.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
