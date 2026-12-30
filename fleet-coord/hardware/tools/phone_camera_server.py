"""Local HTTPS phone camera page and loopback MJPEG bridge for fleet-coord.

The phone opens the HTTPS page and sends bounded JPEG frames over WebSocket.
OpenCV on this laptop reads the newest frames from http://127.0.0.1:8765/video.
"""

from __future__ import annotations

import argparse
import asyncio
import ipaddress
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

import uvicorn
from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import rsa
from cryptography.x509.oid import NameOID
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, StreamingResponse


TOOLS_DIR = Path(__file__).resolve().parent
FLEET_ROOT = TOOLS_DIR.parents[1]
DEFAULT_CERT_DIR = FLEET_ROOT / ".phone_camera_certs"
PAGE_PATH = TOOLS_DIR / "phone_camera.html"
MAX_JPEG_BYTES = 2_000_000


class LatestFrameHub:
    """Single latest-frame slot; a slow reader never queues old frames."""

    def __init__(self) -> None:
        self.condition = asyncio.Condition()
        self.sequence = 0
        self.jpeg: bytes | None = None
        self.received_at = 0.0
        self.connections = 0
        self.total_frames = 0

    async def publish(self, jpeg: bytes) -> None:
        async with self.condition:
            self.jpeg = jpeg
            self.sequence += 1
            self.total_frames += 1
            self.received_at = time.monotonic()
            self.condition.notify_all()

    async def next_after(self, sequence: int) -> tuple[int, bytes]:
        async with self.condition:
            await self.condition.wait_for(lambda: self.jpeg is not None and self.sequence > sequence)
            assert self.jpeg is not None
            return self.sequence, self.jpeg


hub = LatestFrameHub()
app = FastAPI(title="fleet-coord phone camera", docs_url=None, redoc_url=None)
ca_public_path: Path | None = None


@app.get("/")
async def phone_page() -> FileResponse:
    return FileResponse(PAGE_PATH, media_type="text/html")


@app.get("/camera-ca.cer")
async def camera_ca() -> FileResponse:
    if ca_public_path is None or not ca_public_path.is_file():
        return FileResponse(PAGE_PATH, media_type="text/html")
    return FileResponse(ca_public_path, media_type="application/pkix-cert", filename="fleet-coord-camera-ca.cer")


@app.get("/status")
async def status() -> JSONResponse:
    age_ms = None if hub.received_at == 0 else round((time.monotonic() - hub.received_at) * 1000)
    return JSONResponse({
        "connected": hub.connections > 0,
        "frames_received": hub.total_frames,
        "last_frame_age_ms": age_ms,
    })


@app.websocket("/ws")
async def phone_frames(websocket: WebSocket) -> None:
    await websocket.accept()
    hub.connections += 1
    try:
        while True:
            jpeg = await websocket.receive_bytes()
            if len(jpeg) > MAX_JPEG_BYTES or not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
                await websocket.close(code=1009, reason="Expected a JPEG frame up to 2 MB")
                break
            await hub.publish(jpeg)
    except WebSocketDisconnect:
        pass
    finally:
        hub.connections = max(0, hub.connections - 1)


@app.get("/video")
async def opencv_video() -> StreamingResponse:
    async def frames():
        sequence = 0
        while True:
            sequence, jpeg = await hub.next_after(sequence)
            yield (b"--frame\r\n"
                   b"Content-Type: image/jpeg\r\n"
                   + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                   + jpeg + b"\r\n")

    return StreamingResponse(
        frames(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store, no-cache, must-revalidate, max-age=0"},
    )


def ensure_local_certificate(host_ip: str, cert_dir: Path) -> tuple[Path, Path, Path]:
    """Create a local CA and an IP-SAN server certificate for the phone page."""
    ip = ipaddress.IPv4Address(host_ip)
    if ip.is_loopback:
        raise ValueError("--host-ip must be the laptop's Wi-Fi/LAN address, not 127.0.0.1")
    cert_dir.mkdir(parents=True, exist_ok=True)
    ca_key_path = cert_dir / "phone-camera-ca-key.pem"
    ca_cert_path = cert_dir / "phone-camera-ca.pem"
    ca_public_path = cert_dir / "phone-camera-ca.cer"
    server_key_path = cert_dir / f"phone-camera-{ip}.key.pem"
    server_cert_path = cert_dir / f"phone-camera-{ip}.cert.pem"

    if ca_key_path.exists() and ca_cert_path.exists():
        ca_key = serialization.load_pem_private_key(ca_key_path.read_bytes(), password=None)
        ca_cert = x509.load_pem_x509_certificate(ca_cert_path.read_bytes())
    else:
        ca_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        ca_name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, "fleet-coord local phone camera CA")])
        now = datetime.now(timezone.utc).replace(tzinfo=None)
        ca_cert = (
            x509.CertificateBuilder()
            .subject_name(ca_name)
            .issuer_name(ca_name)
            .public_key(ca_key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - timedelta(minutes=1))
            .not_valid_after(now + timedelta(days=3650))
            .add_extension(x509.BasicConstraints(ca=True, path_length=0), critical=True)
            .add_extension(x509.KeyUsage(
                digital_signature=True, content_commitment=False, key_encipherment=False,
                data_encipherment=False, key_agreement=False, key_cert_sign=True,
                crl_sign=True, encipher_only=False, decipher_only=False), critical=True)
            .sign(ca_key, hashes.SHA256())
        )
        ca_key_path.write_bytes(ca_key.private_bytes(
            serialization.Encoding.PEM,
            serialization.PrivateFormat.PKCS8,
            serialization.NoEncryption(),
        ))
        ca_cert_path.write_bytes(ca_cert.public_bytes(serialization.Encoding.PEM))
    ca_public_path.write_bytes(ca_cert.public_bytes(serialization.Encoding.DER))

    if not (server_key_path.exists() and server_cert_path.exists()):
        server_key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
        server_name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, str(ip))])
        now = datetime.now(timezone.utc).replace(tzinfo=None)
        server_cert = (
            x509.CertificateBuilder()
            .subject_name(server_name)
            .issuer_name(ca_cert.subject)
            .public_key(server_key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - timedelta(minutes=1))
            .not_valid_after(now + timedelta(days=825))
            .add_extension(x509.SubjectAlternativeName([x509.IPAddress(ip)]), critical=False)
            .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
            .sign(ca_key, hashes.SHA256())
        )
        server_key_path.write_bytes(server_key.private_bytes(
            serialization.Encoding.PEM,
            serialization.PrivateFormat.PKCS8,
            serialization.NoEncryption(),
        ))
        server_cert_path.write_bytes(server_cert.public_bytes(serialization.Encoding.PEM))
    return server_cert_path, server_key_path, ca_public_path


async def serve(host_ip: str | None, phone_port: int, view_port: int, cert_dir: Path, tunnel_mode: bool) -> None:
    global ca_public_path
    servers = []
    if not tunnel_mode:
        assert host_ip is not None
        cert_path, key_path, ca_public_path = ensure_local_certificate(host_ip, cert_dir)
        servers.append(uvicorn.Server(uvicorn.Config(
            app, host="0.0.0.0", port=phone_port,
            ssl_certfile=str(cert_path), ssl_keyfile=str(key_path),
            ws_max_size=MAX_JPEG_BYTES, log_level="warning", access_log=False,
        )))
    local_server = uvicorn.Server(uvicorn.Config(
        app,
        host="127.0.0.1",
        port=view_port,
        ws_max_size=MAX_JPEG_BYTES,
        log_level="warning",
        access_log=False,
    ))
    servers.append(local_server)
    if tunnel_mode:
        print("Phone page origin: http://127.0.0.1:" + str(view_port) + "/")
        print("In another PowerShell window run: cloudflared tunnel --url http://127.0.0.1:" + str(view_port))
        print("Open the https://*.trycloudflare.com URL printed by cloudflared on the phone.")
    else:
        print(f"Phone page: https://{host_ip}:{phone_port}/")
        print(f"If needed, install the phone trust certificate from https://{host_ip}:{phone_port}/camera-ca.cer")
    print(f"OpenCV stream: http://127.0.0.1:{view_port}/video")
    print(f"Camera status: http://127.0.0.1:{view_port}/status")
    await asyncio.gather(*(server.serve() for server in servers))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host-ip", help="laptop Wi-Fi IPv4 address shown by ipconfig (local HTTPS mode)")
    parser.add_argument("--tunnel-mode", action="store_true", help="serve loopback HTTP for a temporary Cloudflare Quick Tunnel")
    parser.add_argument("--phone-port", type=int, default=8443)
    parser.add_argument("--view-port", type=int, default=8765)
    parser.add_argument("--cert-dir", type=Path, default=DEFAULT_CERT_DIR)
    args = parser.parse_args()
    if not args.tunnel_mode and not args.host_ip:
        parser.error("--host-ip is required unless --tunnel-mode is used")
    try:
        asyncio.run(serve(args.host_ip, args.phone_port, args.view_port, args.cert_dir, args.tunnel_mode))
    except KeyboardInterrupt:
        print("Phone camera server stopped")


if __name__ == "__main__":
    main()
