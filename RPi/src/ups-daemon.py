#!/usr/bin/env python3
import configparser
import os
import signal
import subprocess
import sys
import time
from gpiozero import Button, DigitalOutputDevice  # pyright: ignore[reportMissingImports]
# if required install with : sudo apt install -y python3-gpiozero

CONFIG_PATH = "/etc/ups-daemon.conf"
ACK_PIN = 17


def load_config():
    cfg = configparser.ConfigParser()
    cfg.read_dict({
        "ups": {
            "request_pin": "4",
            "active_low": "true",
            "debounce_sec": "0.3",
            "prep_command": "/etc/ups-pre-shutdown.sh",
            "prep_timeout_sec": "120",
            "dry_run_poweroff": "true",
        }
    })
    if os.path.exists(CONFIG_PATH):
        cfg.read(CONFIG_PATH)
    return cfg["ups"]


def run_prep(cmd, timeout_sec):
    if not cmd:
        return
    try:
        subprocess.run(cmd, shell=True, timeout=timeout_sec, check=False)
    except subprocess.TimeoutExpired:
        print(f"ups-daemon: prep command timed out after {timeout_sec}s", flush=True)
    except Exception as exc:
        print(f"ups-daemon: prep command failed: {exc}", flush=True)


def main():
    cfg = load_config()
    pin = cfg.getint("request_pin")
    active_low = cfg.getboolean("active_low")
    debounce = cfg.getfloat("debounce_sec")
    prep_cmd = cfg.get("prep_command").strip()
    prep_timeout = cfg.getint("prep_timeout_sec")
    dry_run_poweroff = cfg.getboolean("dry_run_poweroff")

    if pin == ACK_PIN:
        raise ValueError(f"request_pin must differ from acknowledgment pin {ACK_PIN}")

    running = True

    def stop_handler(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop_handler)
    signal.signal(signal.SIGINT, stop_handler)

    ack_output = DigitalOutputDevice(ACK_PIN, active_high=True, initial_value=False)
    trigger = Button(pin, pull_up=active_low, bounce_time=debounce)

    while running:
        if trigger.is_pressed:
            time.sleep(debounce)
            if trigger.is_pressed:
                print("ups-daemon: shutdown requested, running prep", flush=True)
                run_prep(prep_cmd, prep_timeout)
                os.sync()
                poweroff_cmd = ["systemctl", "poweroff"]
                if dry_run_poweroff:
                    print(
                        f"ups-daemon: TEST MODE: would run {' '.join(poweroff_cmd)}",
                        flush=True,
                    )
                else:
                    subprocess.run(poweroff_cmd, check=False)
                return 0
        time.sleep(0.1)

    return 0


if __name__ == "__main__":
    sys.exit(main())
