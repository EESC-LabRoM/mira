#!/usr/bin/env python3
import argparse
import sys
import time

from pymavlink import mavutil

SHELL_DEVNUM = 10


class MavShell:
    def __init__(self, url: str, baud: int, wait: float = 5.0):
        self.mav = mavutil.mavlink_connection(
            url, baud=baud, autoreconnect=True
        )
        if not self.mav.wait_heartbeat(timeout=wait):
            raise TimeoutError(f"no MAVLink heartbeat on {url}")

    def write(self, text: str):
        data = text.encode()
        for i in range(0, max(len(data), 1), 70):
            chunk = data[i : i + 70]
            buf = list(chunk) + [0] * (70 - len(chunk))
            self.mav.mav.serial_control_send(
                SHELL_DEVNUM,
                mavutil.mavlink.SERIAL_CONTROL_FLAG_EXCLUSIVE
                | mavutil.mavlink.SERIAL_CONTROL_FLAG_RESPOND,
                0,
                0,
                len(chunk),
                buf,
            )

    def read_for(self, duration: float) -> str:
        out = []
        deadline = time.time() + duration
        while time.time() < deadline:
            msg = self.mav.recv_match(
                type="SERIAL_CONTROL",
                blocking=True,
                timeout=max(0.01, deadline - time.time()),
            )
            if msg and msg.count > 0:
                out.append(bytes(msg.data[: msg.count]).decode(errors="replace"))
        return "".join(out)

    def close(self):
        self.mav.mav.serial_control_send(SHELL_DEVNUM, 0, 0, 0, 0, [0] * 70)
        self.mav.close()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("device", default="/dev/ttyACM0", nargs="?")
    parser.add_argument("-b", "--baud", type=int, default=57600)
    parser.add_argument("-r", "--retries", type=int, default=5)
    parser.add_argument("-w", "--wait", type=float, default=5.0)
    parser.add_argument(
        "--activation-source",
        help="RLT_ACTIV_SRC to set first. 3 engages without AUX1.",
    )
    parser.add_argument(
        "--auto-alt", help="RLT_AUTO_ALT [m], the handoff height."
    )
    parser.add_argument(
        "--configure-only", action="store_true", help="Set parameters without EXTERNAL."
    )
    args = parser.parse_args()

    print(f"waiting for MAVLink heartbeat on {args.device}", flush=True)
    shell = MavShell(args.device, args.baud, args.wait)
    try:
        shell.write("\n")
        shell.read_for(0.2)
        for name, value in (
            ("RLT_ACTIV_SRC", args.activation_source),
            ("RLT_AUTO_ALT", args.auto_alt),
        ):
            if value is None:
                continue
            shell.write(f"param set {name} {value}\n")
            shell.read_for(0.3)
            shell.write(f"param show {name}\n")
            shown = [
                line for line in shell.read_for(0.5).splitlines() if name in line
            ]
            reading = shown[-1].split(":")[-1].strip() if shown else ""
            if not reading or float(reading) != float(value):
                print(
                    f"{name} reads {reading!r}, wanted {value}", file=sys.stderr
                )
                return 1
            print(f"{name} = {reading}")
        if args.configure_only:
            return 0

        for attempt in range(1, args.retries + 1):
            shell.write("rl_tools_commander set_mode EXTERNAL\n")
            shell.read_for(0.3)
            shell.write("rl_tools_commander status\n")
            reply = shell.read_for(0.5)
            if "EXTERNAL" in reply:
                print("rl_tools_commander is in EXTERNAL mode")
                return 0
            time.sleep(0.5)

        print("failed to confirm EXTERNAL mode", file=sys.stderr)
        return 1
    finally:
        shell.close()


if __name__ == "__main__":
    sys.exit(main())
