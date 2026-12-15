#!/usr/bin/env python3
"""Discover an ESP32 WiFi OTA server on the LAN and upload a firmware image."""

from __future__ import annotations

import argparse
import ast
import http.client
import json
import re
import socket
import sys
import time
from pathlib import Path

DISCOVERY_REQUEST = b"ESP32_OTA_DISCOVER"
DISCOVERY_PREFIX = "ESP32_OTA"
DEFAULT_OTA_TOKEN = "change-me-ota-token"


def load_sdkconfig(project_dir: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    path = project_dir / "sdkconfig"
    if not path.exists():
        return values
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        if key.startswith("CONFIG_"):
            values[key] = value
    return values


def kconfig_string(raw: str | None, default: str = "") -> str:
    if raw is None:
        return default
    try:
        value = ast.literal_eval(raw)
        if isinstance(value, str):
            return value
    except (SyntaxError, ValueError):
        pass
    if len(raw) >= 2 and raw[0] == raw[-1] == '"':
        return raw[1:-1]
    return raw


def kconfig_int(raw: str | None, default: int) -> int:
    try:
        return int(raw) if raw is not None else default
    except ValueError:
        return default


def find_firmware(project_dir: Path, requested: str | None) -> Path:
    if requested:
        path = Path(requested)
        if not path.is_absolute():
            path = project_dir / path
        return path

    build = project_dir / "build"
    description = build / "project_description.json"
    if description.exists():
        try:
            data = json.loads(description.read_text(encoding="utf-8"))
            name = data.get("app_bin")
            if name:
                return build / name
        except (OSError, ValueError):
            pass

    flasher = build / "flasher_args.json"
    if flasher.exists():
        try:
            data = json.loads(flasher.read_text(encoding="utf-8"))
            name = data.get("app", {}).get("file")
            if name:
                return build / name
        except (OSError, ValueError):
            pass

    candidates = sorted(
        path for path in build.glob("*.bin")
        if path.name not in {"bootloader.bin", "partition-table.bin"}
    )
    if candidates:
        return candidates[0]
    raise FileNotFoundError("Could not find the app .bin under build/; build the project first.")


def local_broadcast_targets() -> list[str]:
    targets = ["255.255.255.255"]
    try:
        probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        probe.settimeout(0.2)
        probe.connect(("8.8.8.8", 80))
        local_ip = probe.getsockname()[0]
        probe.close()
        parts = local_ip.split(".")
        if len(parts) == 4:
            targets.append(".".join(parts[:3] + ["255"]))
    except OSError:
        pass
    return list(dict.fromkeys(targets))


def discover(port: int, timeout: float = 1.5, attempts: int = 3):
    targets = local_broadcast_targets()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.settimeout(timeout)
    try:
        for attempt in range(1, attempts + 1):
            for target in targets:
                try:
                    sock.sendto(DISCOVERY_REQUEST, (target, port))
                except OSError as exc:
                    print(f"UDP broadcast to {target}:{port} failed: {exc}")

            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    data, addr = sock.recvfrom(512)
                except socket.timeout:
                    break
                except OSError as exc:
                    print(f"UDP discovery receive error: {exc}")
                    break

                text = data.decode("utf-8", errors="replace").strip()
                if not text.startswith(DISCOVERY_PREFIX):
                    continue

                pieces = text.split()
                http_port = None
                if len(pieces) >= 2 and pieces[1].isdigit():
                    http_port = int(pieces[1])
                print(f"Discovered device at {addr[0]} (reply: {text})")
                return addr[0], http_port, text

            print(f"Discovery attempt {attempt}/{attempts}: no reply")
    finally:
        sock.close()
    return None


def prompt_for_ip(default_port: int):
    try:
        raw = input("Enter the ESP32 IP from the serial monitor (blank to cancel): ").strip()
    except (EOFError, KeyboardInterrupt):
        print()
        return None
    if not raw:
        return None

    raw = raw.replace("http://", "").replace("https://", "")
    raw = raw.split("/", 1)[0]
    if raw.count(":") == 1:
        host, port_text = raw.rsplit(":", 1)
        if port_text.isdigit():
            return host, int(port_text)
    return raw, default_port


def fetch_status(ip: str, port: int, timeout: float = 4.0):
    try:
        conn = http.client.HTTPConnection(ip, port, timeout=timeout)
        conn.request("GET", "/status")
        response = conn.getresponse()
        body = response.read()
        conn.close()
        if response.status != 200:
            return None
        return json.loads(body.decode("utf-8", errors="replace"))
    except (OSError, http.client.HTTPException, ValueError):
        return None


def status_fingerprint(status) -> tuple | None:
    if not isinstance(status, dict):
        return None
    return (
        status.get("version"),
        status.get("date"),
        status.get("time"),
        status.get("partition"),
    )


def print_status(label: str, status) -> None:
    if not status:
        print(f"{label}: no /status response")
        return
    print(
        f"{label}: version={status.get('version')} "
        f"partition={status.get('partition')} "
        f"built={status.get('date')} {status.get('time')} "
        f"ip={status.get('ip')}"
    )


def upload(ip: str, port: int, firmware: Path, token: str) -> bool:
    size = firmware.stat().st_size
    if size <= 0:
        print("Firmware file is empty.", file=sys.stderr)
        return False

    conn = http.client.HTTPConnection(ip, port, timeout=120)
    try:
        conn.putrequest("POST", "/ota", skip_accept_encoding=True)
        conn.putheader("X-OTA-Token", token)
        conn.putheader("Content-Type", "application/octet-stream")
        conn.putheader("Content-Length", str(size))
        conn.putheader("Connection", "close")
        conn.endheaders()

        sent = 0
        with firmware.open("rb") as handle:
            while True:
                chunk = handle.read(64 * 1024)
                if not chunk:
                    break
                conn.send(chunk)
                sent += len(chunk)
                percent = sent * 100 // size
                print(f"\rUploading {percent:3d}% ({sent}/{size} bytes)", end="", flush=True)
        print()

        response = conn.getresponse()
        body = response.read().decode("utf-8", errors="replace")
        print(f"Device answered: HTTP {response.status} {response.reason}")
        if body.strip():
            print(body.strip())
        return response.status == 200
    except (OSError, http.client.HTTPException) as exc:
        print(f"\nUpload failed: {exc}", file=sys.stderr)
        return False
    finally:
        conn.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ip", help="Skip UDP discovery and use this device IP.")
    parser.add_argument("--file", help="Firmware .bin (default: build app .bin).")
    args = parser.parse_args()

    project_dir = Path(__file__).resolve().parent.parent
    config = load_sdkconfig(project_dir)
    token = kconfig_string(config.get("CONFIG_OTA_TOKEN"))
    http_port = kconfig_int(config.get("CONFIG_OTA_HTTP_PORT"), 8080)
    discovery_port = kconfig_int(config.get("CONFIG_OTA_DISCOVERY_PORT"), 3232)

    if not token:
        print("CONFIG_OTA_TOKEN is empty in sdkconfig. Set it in menuconfig first.", file=sys.stderr)
        return 2
    if token == DEFAULT_OTA_TOKEN:
        print("WARNING: the default OTA token is in use. Change it in menuconfig.")

    try:
        firmware = find_firmware(project_dir, args.file)
    except FileNotFoundError as exc:
        print(exc, file=sys.stderr)
        return 2
    if not firmware.exists():
        print(f"Firmware file not found: {firmware}", file=sys.stderr)
        return 2

    if args.ip:
        ip = args.ip
    else:
        found = discover(discovery_port)
        if found:
            ip, discovered_port, _ = found
            if discovered_port:
                http_port = discovered_port
        else:
            print(
                "No device answered UDP discovery. Make sure this PC is connected "
                "to the same 2.4 GHz hotspot as the ESP32."
            )
            prompted = prompt_for_ip(http_port)
            if not prompted:
                print("Cancelled.")
                return 1
            ip, http_port = prompted

    print(f"Device: http://{ip}:{http_port}")
    print(f"Firmware: {firmware} ({firmware.stat().st_size} bytes)")

    old_status = fetch_status(ip, http_port)
    print_status("Current firmware", old_status)

    if not upload(ip, http_port, firmware, token):
        print("OTA upload failed.", file=sys.stderr)
        return 1

    print("Upload accepted. Waiting for the device to reboot and reconnect...")
    time.sleep(3.0)
    new_status = None
    deadline = time.monotonic() + 30.0
    while time.monotonic() < deadline:
        status = fetch_status(ip, http_port, timeout=2.0)
        if status:
            new_status = status
            break
        time.sleep(1.0)

    if new_status:
        print_status("Device is back", new_status)
        if (old_status and status_fingerprint(new_status) == status_fingerprint(old_status)):
            print("Note: the firmware fingerprint is unchanged (same build uploaded again, "
                  "or the device is still running the old image).")
        return 0

    print(
        "The device did not answer /status again within 30 s. "
        "It may have received a new IP or still be reconnecting. Check the serial monitor."
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
