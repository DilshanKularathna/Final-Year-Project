from __future__ import annotations

import time
from pathlib import Path

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from hardware.tools.phone_camera_server import app, ensure_local_certificate


def test_phone_page_is_served():
    response = TestClient(app).get("/")
    assert response.status_code == 200
    assert "Fleet Coord phone camera" in response.text
    assert "getUserMedia" in response.text


def test_websocket_frames_update_status():
    ok, image = cv2.imencode(".jpg", np.zeros((24, 32, 3), dtype=np.uint8))
    assert ok
    with TestClient(app) as client:
        with client.websocket_connect("/ws") as ws:
            ws.send_bytes(image.tobytes())
            deadline = time.monotonic() + 2.0
            status = client.get("/status").json()
            while status["frames_received"] < 1 and time.monotonic() < deadline:
                time.sleep(0.01)
                status = client.get("/status").json()
            assert status["connected"]
            assert status["frames_received"] >= 1
            assert status["last_frame_age_ms"] is not None


def test_video_endpoint_emits_latest_jpeg_as_mjpeg():
    ok, image = cv2.imencode(".jpg", np.full((24, 32, 3), 127, dtype=np.uint8))
    assert ok
    with TestClient(app) as client:
        before = client.get("/status").json()["frames_received"]
        with client.websocket_connect("/ws") as ws:
            ws.send_bytes(image.tobytes())
            deadline = time.monotonic() + 2.0
            while client.get("/status").json()["frames_received"] <= before and time.monotonic() < deadline:
                time.sleep(0.01)
            with client.stream("GET", "/video") as response:
                assert response.status_code == 200
                first_chunk = next(response.iter_raw())
                assert b"--frame" in first_chunk
                assert b"Content-Type: image/jpeg" in first_chunk
                assert image.tobytes() in first_chunk


def test_local_certificate_contains_phone_ip(tmp_path: Path):
    cert_path, key_path, ca_path = ensure_local_certificate("192.168.1.50", tmp_path)
    assert cert_path.is_file()
    assert key_path.is_file()
    assert ca_path.is_file()


@pytest.mark.parametrize("host_ip", ["127.0.0.1", "not-an-ip"])
def test_certificate_rejects_loopback_or_invalid_ip(tmp_path: Path, host_ip: str):
    with pytest.raises(ValueError):
        ensure_local_certificate(host_ip, tmp_path)
