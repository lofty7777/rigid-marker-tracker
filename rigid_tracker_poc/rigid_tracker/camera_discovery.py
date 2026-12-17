"""Find Marker Phone Camera endpoints on the PC's current IPv4 /24 network."""

from __future__ import annotations

import asyncio
import ipaddress
import json
import re
import socket
import subprocess
import threading
import time
from collections import defaultdict
from typing import Any
from urllib.parse import urlparse


_DISCOVERY_LOCK = threading.Lock()


def _local_ipv4_addresses() -> list[str]:
    addresses: set[str] = set()
    try:
        for item in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            address = ipaddress.ip_address(item[4][0])
            if not address.is_loopback and not address.is_link_local:
                addresses.add(str(address))
    except OSError:
        pass
    return sorted(addresses)


def _mac_for_ipv4(host: str) -> str | None:
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        return None
    if address.version != 4 or address.is_loopback or address.is_multicast or address.is_unspecified:
        return None
    try:
        result = subprocess.run(
            ["arp", "-a", host], capture_output=True, text=True, timeout=1.0,
            encoding="utf-8", errors="replace", check=False,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    match = re.search(
        re.escape(host) + r"\s+([0-9a-fA-F]{2}(?:[-:][0-9a-fA-F]{2}){5})\b",
        result.stdout,
    )
    return None if match is None else match.group(1).lower().replace("-", ":")


async def _port_is_open(host: str, port: int, timeout_s: float, semaphore: asyncio.Semaphore) -> tuple[str, int] | None:
    async with semaphore:
        writer: asyncio.StreamWriter | None = None
        try:
            _, writer = await asyncio.wait_for(asyncio.open_connection(host, port), timeout_s)
            return host, port
        except (OSError, asyncio.TimeoutError):
            return None
        finally:
            if writer is not None:
                writer.close()
                try:
                    await writer.wait_closed()
                except (OSError, asyncio.TimeoutError):
                    pass


async def _probe_camera(host: str, port: int, timeout_s: float) -> dict[str, Any] | None:
    writer: asyncio.StreamWriter | None = None
    try:
        reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), timeout_s)
        writer.write(
            f"GET /info HTTP/1.1\r\nHost: {host}:{port}\r\nAccept: application/json, */*\r\nConnection: close\r\n\r\n".encode("ascii")
        )
        await writer.drain()
        raw_headers = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), timeout_s)
        header_text = raw_headers.decode("iso-8859-1", "replace")
        lines = header_text.split("\r\n")
        if len(lines) < 2 or len(lines[0].split()) < 2 or not lines[0].split()[1].startswith("2"):
            return None
        headers = {
            key.strip().lower(): value.strip()
            for line in lines[1:]
            if ":" in line
            for key, value in [line.split(":", 1)]
        }
        content_type = headers.get("content-type", "").lower()
        base = {"host": host, "port": port, "url": f"http://{host}:{port}/video", "info_url": f"http://{host}:{port}/info"}
        if "application/json" in content_type:
            length = max(0, min(16384, int(headers.get("content-length", "0") or 0)))
            body = await asyncio.wait_for(reader.readexactly(length), timeout_s) if length else await asyncio.wait_for(reader.read(4096), timeout_s)
            try:
                info = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                return None
            if info.get("protocol") != "rigid-camera":
                return None
            manufacturer = str(info.get("manufacturer", "")).strip()
            model = str(info.get("model", "")).strip()
            label = model if manufacturer and manufacturer.casefold() in model.casefold() else " ".join(part for part in (manufacturer, model) if part)
            return {
                **base,
                "legacy": False,
                "device_id": str(info.get("device_id", "")),
                "manufacturer": manufacturer,
                "model": model,
                "label": label or "Android 手机",
                "device": str(info.get("device", "")),
                "app_version": str(info.get("app_version", "")),
                "camera_active": bool(info.get("camera_active", False)),
            }
        # Version 1.1 answered every GET with an MJPEG stream. Recognizing its
        # multipart boundary keeps older installed APKs discoverable.
        if "multipart/x-mixed-replace" in content_type and "boundary=rigidframe" in content_type.replace(" ", ""):
            return {
                **base,
                "legacy": True,
                "device_id": "",
                "manufacturer": "",
                "model": "",
                "label": "旧版 Marker Phone Camera",
                "device": "",
                "app_version": "1.1 或更早",
                "camera_active": True,
            }
        return None
    except (OSError, asyncio.TimeoutError, asyncio.IncompleteReadError, asyncio.LimitOverrunError, ValueError):
        return None
    finally:
        if writer is not None:
            writer.close()
            try:
                await writer.wait_closed()
            except (OSError, asyncio.TimeoutError):
                pass


async def _scan(hosts: list[str], ports: list[int], port_timeout_s: float, http_timeout_s: float) -> list[dict[str, Any]]:
    port_semaphore = asyncio.Semaphore(240)
    tcp_results = await asyncio.gather(
        *(_port_is_open(host, port, port_timeout_s, port_semaphore) for host in hosts for port in ports)
    )
    open_endpoints = [item for item in tcp_results if item is not None]
    metadata = await asyncio.gather(*(_probe_camera(host, port, http_timeout_s) for host, port in open_endpoints))
    return [item for item in metadata if item is not None]


def discover_cameras(preferred_urls: list[str] | None = None, *, port_timeout_s: float = 0.35, http_timeout_s: float = 1.2) -> dict[str, Any]:
    """Scan active local /24 networks on App ports 8080..8090 and deduplicate phones."""
    started = time.perf_counter()
    with _DISCOVERY_LOCK:
        local_addresses = _local_ipv4_addresses()
        hosts: list[str] = []
        networks: set[str] = set()
        for local in local_addresses:
            network = ipaddress.ip_network(f"{local}/24", strict=False)
            if str(network) in networks:
                continue
            networks.add(str(network))
            hosts.extend(str(host) for host in network.hosts() if str(host) not in local_addresses)
        cameras = asyncio.run(_scan(hosts, list(range(8080, 8091)), port_timeout_s, http_timeout_s)) if hosts else []

    for camera in cameras:
        camera["mac"] = _mac_for_ipv4(camera["host"])
        try:
            hostname = socket.gethostbyaddr(camera["host"])[0]
            if hostname and not hostname.startswith(camera["host"]) and hostname != socket.gethostname():
                if camera["legacy"]:
                    camera["label"] = f"旧版 App · {hostname}"
                    camera["hostname"] = hostname
                else:
                    friendly = re.sub(r"[-_]+", " ", hostname).strip()
                    model = camera.get("model", "")
                    # Windows local DNS often knows the marketing name while
                    # Build.MODEL on Chinese ROMs is only a regulatory code.
                    if friendly and model.casefold() not in friendly.casefold() and len(friendly) >= 4:
                        manufacturer = camera.get("manufacturer", "").strip()
                        prefix = "" if manufacturer.casefold() in friendly.casefold() else (manufacturer + " " if manufacturer else "")
                        camera["label"] = f"{prefix}{friendly} ({model})" if model else f"{prefix}{friendly}"
                        camera["hostname"] = friendly
        except OSError:
            pass

    preferred_hosts: set[tuple[str, int]] = set()
    for url in preferred_urls or []:
        parsed = urlparse(url)
        if parsed.hostname and parsed.port:
            preferred_hosts.add((parsed.hostname, parsed.port))

    groups: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for camera in sorted(cameras, key=lambda item: (ipaddress.ip_address(item["host"]), item["port"])):
        key = f"id:{camera['device_id']}" if camera["device_id"] else f"mac:{camera['mac']}" if camera["mac"] else f"addr:{camera['host']}:{camera['port']}"
        groups[key].append(camera)

    found: list[dict[str, Any]] = []
    for key, candidates in groups.items():
        preferred = [camera for camera in candidates if (camera["host"], camera["port"]) in preferred_hosts]
        active = [camera for camera in candidates if camera.get("camera_active")]
        chosen = dict((preferred or active or candidates)[0])
        addresses = [f"http://{camera['host']}:{camera['port']}/video" for camera in candidates]
        chosen["id"] = key
        chosen["aliases"] = addresses
        chosen["matches_current"] = [str(index) for index, url in enumerate(preferred_urls or [], start=1) if url in addresses]
        found.append(chosen)
    found.sort(key=lambda camera: (not bool(camera.get("camera_active")), camera["label"].casefold(), ipaddress.ip_address(camera["host"])))
    return {
        "cameras": found,
        "local_addresses": local_addresses,
        "scanned_hosts": len(hosts),
        "ports": [8080, 8090],
        "duration_ms": round((time.perf_counter() - started) * 1000.0, 1),
    }
