

"""
backend to run the WiFi GUI
By Adli Qanadilo

FastAPI backend for robot control and telemetry.

Handles communication between the robot and GUI by receiving telemetry,
processing LiDAR data into obstacles, broadcasting updates via WebSockets,
and storing user commands for the robot to poll.
"""
import os
import time
from typing import List, Optional, Tuple

import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

app = FastAPI()

# ───────────────────────────────────────────────────────────────────────────
# In-memory state
# ───────────────────────────────────────────────────────────────────────────

latest_telemetry: dict = {
    "x": -0.25,
    "y": -0.25,
    "heading": 0.0,
    "error": "",
    "lidar_points": [],
    "obstacles": [],
    "state": None,
    "timestamp": None,
}

latest_command: dict = {
    "start": False,
    "speed": 150,
    "target_x": 0.0,
    "target_y": 0.0,
    "message": "idle",
    "timestamp": None,
}

# Grid settings
CELL_SIZE_M = 0.5          # 1 grid unit = 0.5 m = 500 mm
MIN_VALID_MM = 50
MAX_VALID_MM =  1000       # adjust if you want a larger usable lidar range

# ───────────────────────────────────────────────────────────────────────────
# WebSocket connection manager
# ───────────────────────────────────────────────────────────────────────────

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

# ───────────────────────────────────────────────────────────────────────────
# Pydantic models
# ───────────────────────────────────────────────────────────────────────────

class Telemetry(BaseModel):
    x: float
    y: float
    heading: float
    error: Optional[str] = ""
    lidar_points: List[Tuple[float, float]] = []
    state: Optional[str] = None


class CommandUpdate(BaseModel):
    start: Optional[bool] = None
    speed: Optional[int] = Field(default=None, ge=0, le=255)
    target_x: Optional[float] = None
    target_y: Optional[float] = None
    message: Optional[str] = None

# ───────────────────────────────────────────────────────────────────────────
# HTTP routes
# ───────────────────────────────────────────────────────────────────────────

@app.get("/")
def root():
    return {"status": "backend running"}


@app.post("/telemetry")
async def post_telemetry(data: Telemetry):
    global latest_telemetry

    latest_telemetry = {
        "x": data.x,
        "y": data.y,
        "heading": data.heading,
        "error": data.error if data.error is not None else "",
        "lidar_points": data.lidar_points,
        "state": data.state,
        "timestamp": time.time(),
        "obstacles": [],
    }

    if data.lidar_points:
        latest_telemetry["obstacles"] = process_lidar_scan(
            data.lidar_points, data.x, data.y, data.heading
        )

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


@app.post("/reset")
async def reset_telemetry() -> dict:
    """Reset the telemetry state to initial values."""
    global latest_telemetry
    latest_telemetry = {
        "x": -0.25,
        "y": -0.25,
        "heading": 0.0,
        "error": "",
        "lidar_points": [],
        "obstacles": [],
        "state": None,
        "timestamp": None,
    }
    # Broadcast reset state to all connected clients
    await manager.broadcast({"type": "telemetry", "data": latest_telemetry})
    return {"ok": True, "message": "Telemetry reset"}


# ───────────────────────────────────────────────────────────────────────────
# Helper functions
# ───────────────────────────────────────────────────────────────────────────

def process_lidar_scan(raw_scan, robot_x, robot_y, heading):
    scan = np.array(raw_scan, dtype=float)

    if scan.size == 0:
        return []
    if scan.ndim != 2 or scan.shape[1] != 2:
        return []

    angles_deg = scan[:, 0]
    dists_mm = scan[:, 1]

    valid = np.isfinite(angles_deg) & np.isfinite(dists_mm)
    valid &= (dists_mm >= MIN_VALID_MM) & (dists_mm <= MAX_VALID_MM)

    angles_deg = angles_deg[valid]
    dists_mm = dists_mm[valid]

    if len(angles_deg) == 0:
        return []

    # Convert mm -> grid units
    # 500 mm = 1 grid unit when each cell is 0.5 m
    dists_grid = dists_mm / (CELL_SIZE_M * 1000.0)

    angles_rad = np.deg2rad(angles_deg + heading)

    obstacle_x = robot_x + dists_grid * np.cos(angles_rad)
    obstacle_y = robot_y + dists_grid * np.sin(angles_rad)

    return np.column_stack((obstacle_x, obstacle_y)).tolist()