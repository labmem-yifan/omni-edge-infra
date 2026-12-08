"""Domain C Web 运维控制台 FastAPI 薄适配层（严禁包含核心仲裁或安全逻辑）。

启动方式（安装 infra-platform/requirements.txt 后）：
  uvicorn infra-platform.backend.app:app --host 0.0.0.0 --port 8080
"""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from pydantic import BaseModel

from .control_service import ControlPlaneService

FRONTEND_HTML = Path(__file__).resolve().parent.parent / "frontend" / "index.html"


class DriveRequest(BaseModel):
    mode: str = "MANUAL"
    vx_mm_s: float = 0.0
    wz_mrad_s: float = 0.0


class ObstacleRequest(BaseModel):
    dist_m: float = 2.5


class OomRequest(BaseModel):
    enabled: bool = False


class TriggerRequest(BaseModel):
    reason: str = "MANUAL_WEB_CAPTURE"


service: ControlPlaneService | None = None


@asynccontextmanager
async def lifespan(_app: FastAPI):
    global service
    service = ControlPlaneService(auto_start_sim=True, auto_start_loop=True)
    try:
        yield
    finally:
        if service is not None:
            service.close()
            service = None


app = FastAPI(title="OmniEdge / Incarnation Control Plane", lifespan=lifespan)


def _svc() -> ControlPlaneService:
    if service is None:
        raise HTTPException(status_code=503, detail="ControlPlaneService not initialized")
    return service


@app.get("/", response_class=HTMLResponse)
def index() -> HTMLResponse:
    return HTMLResponse(FRONTEND_HTML.read_text(encoding="utf-8"))


@app.get("/api/snapshot")
def get_snapshot() -> dict[str, Any]:
    return _svc().get_snapshot()


@app.post("/api/drive")
def post_drive(req: DriveRequest) -> dict[str, Any]:
    return _svc().acquire_and_drive(req.mode, req.vx_mm_s, req.wz_mrad_s)


@app.post("/api/release")
def post_release() -> dict[str, Any]:
    return _svc().release_control()


@app.post("/api/obstacle")
def post_obstacle(req: ObstacleRequest) -> dict[str, Any]:
    return _svc().set_obstacle_dist(req.dist_m)


@app.post("/api/perception-oom")
def post_perception_oom(req: OomRequest) -> dict[str, Any]:
    return _svc().simulate_perception_oom(req.enabled)


@app.post("/api/clear-fault")
def post_clear_fault() -> dict[str, Any]:
    return _svc().clear_fault()


@app.post("/api/blackbox/trigger")
def post_blackbox_trigger(req: TriggerRequest) -> dict[str, Any]:
    return _svc().trigger_blackbox(req.reason)


@app.get("/api/incidents")
def get_incidents() -> list[dict[str, Any]]:
    return _svc().list_incidents()


@app.get("/api/incidents/{incident_id}")
def get_incident(incident_id: str) -> dict[str, Any]:
    try:
        return _svc().get_incident_detail(incident_id)
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail="Incident not found") from exc


@app.websocket("/ws/telemetry")
async def ws_telemetry(websocket: WebSocket) -> None:
    await websocket.accept()
    try:
        while True:
            await websocket.send_json(_svc().get_snapshot())
            await asyncio.sleep(0.1)
    except WebSocketDisconnect:
        return
