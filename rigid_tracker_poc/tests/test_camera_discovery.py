from __future__ import annotations

import asyncio
import json

from rigid_tracker.camera_discovery import _probe_camera


def _probe_with_response(response: bytes) -> dict | None:
    async def run():
        async def handler(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
            await reader.readuntil(b"\r\n\r\n")
            writer.write(response)
            await writer.drain()
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                pass

        server = await asyncio.start_server(handler, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        try:
            return await _probe_camera("127.0.0.1", port, 1.0)
        finally:
            server.close()
            await server.wait_closed()

    return asyncio.run(run())


def test_discovery_reads_phone_model_and_active_state():
    info = {"protocol": "rigid-camera", "protocol_version": 2, "device_id": "phone-a", "manufacturer": "Xiaomi", "model": "Redmi Note 9 Pro", "device": "joyeuse", "app_version": "1.2", "camera_active": True}
    body = json.dumps(info).encode("utf-8")
    response = b"HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\nContent-Length: " + str(len(body)).encode() + b"\r\n\r\n" + body
    camera = _probe_with_response(response)
    assert camera is not None
    assert camera["label"] == "Xiaomi Redmi Note 9 Pro"
    assert camera["manufacturer"] == "Xiaomi" and camera["model"] == "Redmi Note 9 Pro"
    assert camera["device_id"] == "phone-a" and camera["app_version"] == "1.2"
    assert camera["camera_active"] and not camera["legacy"]
    assert camera["url"].endswith("/video")


def test_discovery_recognizes_legacy_mjpeg_and_ignores_other_http_servers():
    legacy = _probe_with_response(b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=rigidframe\r\n\r\n")
    assert legacy is not None and legacy["legacy"] and legacy["app_version"] == "1.1 或更早"
    assert _probe_with_response(b"HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: 2\r\n\r\nok") is None
    assert _probe_with_response(b"HTTP/1.1 404 Not Found\r\nContent-Type: application/json\r\nContent-Length: 0\r\n\r\n") is None
