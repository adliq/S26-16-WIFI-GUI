from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field
import numpy as np
from typing import List, Optional, Tuple
import time
import os

app = FastAPI()

latest_telemetry: dict = {
    "x": 0.0,
    "y": 0.0,
    "heading": 0.0,
    "error": None,
    "lidar_points": [],
    "state": None,
    "timestamp": None
}

latest_command: dict = {
    "start": False,
    "speed": 0,
    "target_x": 0.0,
    "target_y": 0.0,
    "message": "idle",
    "timestamp": None
}

class ConnectionManager:
    def __init__(self):
        self.active: List[WebSocket] = []

    async def connect(self, ws: WebSocket):
        await ws.accept()
        self.active.append(ws)

    def disconnect(self, ws: WebSocket):
        if ws in self.active:
            self.active.remove(ws)

    async def broadcast(self, data: dict):
        dead = []
        for ws in self.active:
            try:
                await ws.send_json(data)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.disconnect(ws)

manager = ConnectionManager()

class Telemetry(BaseModel):
    x: float
    y: float
    heading: float
    error: Optional[str] = None
    lidar_points: List[Tuple[float, float]] = []  # [angle_deg, distance_m]
    state: Optional[str] = None

class CommandUpdate(BaseModel):
    start: Optional[bool] = None
    speed: Optional[int] = Field(default=None, ge=0, le=255)
    target_x: Optional[float] = None
    target_y: Optional[float] = None
    message: Optional[str] = None

@app.get("/")
def root():
    return {"status": "backend running"}

@app.post("/telemetry")
async def post_telemetry(data: Telemetry):
    global latest_telemetry
    latest_telemetry = data.model_dump()
    if data.lidar_points:
        latest_telemetry["obstacles"] = process_lidar_scan(data.lidar_points, data.x, data.y, data.heading)
    latest_telemetry["timestamp"] = time.time()


    await manager.broadcast({"type": "telemetry", "data": latest_telemetry})
    return {"ok": True}

@app.get("/telemetry")
def get_telemetry():
    return latest_telemetry

@app.get("/commands")
def get_commands():
    return latest_command

@app.post("/commands")
def set_commands(cmd: CommandUpdate):
    global latest_command
    update = cmd.model_dump(exclude_unset=True)
    update["timestamp"] = time.time()
    latest_command.update(update)
    return {"ok": True, "command": latest_command}

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket):
    await manager.connect(ws)
    try:
        await ws.send_json({"type": "telemetry", "data": latest_telemetry})
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        manager.disconnect(ws)
    except Exception:
        manager.disconnect(ws)

@app.get("/gui")
def serve_gui():
    gui_path = os.path.join(os.path.dirname(__file__), "index_light.html")
    if os.path.exists(gui_path):
        return FileResponse(gui_path)
    return {"error": "index_light.html not found next to main.py"}


# ───────────────────────────────────────────────────────────────────────────
# helper functions
# ───────────────────────────────────────────────────────────────────────────

def process_lidar_scan(raw_scan, robot_x, robot_y, heading):
    scan = np.array(raw_scan)

    angles = np.deg2rad(scan[:,0] + heading)
    dists = scan[:,1]

    obstacleX = robot_x + dists * np.cos(angles)
    obstacleY = robot_y + dists * np.sin(angles)

    return np.column_stack((obstacleX, obstacleY)).tolist()
