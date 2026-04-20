"""
FastAPI backend for WIFI GUI robot control system.

Manages communication between a web-based GUI and Arduino-based robot via:
- HTTP REST endpoints for telemetry and commands
- WebSocket connection for real-time telemetry streaming
- File serving for the HTML GUI
"""

import asyncio
import json
import os
import time
import numpy as np
from typing import List, Optional, Union

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from pydantic import BaseModel

app = FastAPI()

# ───────────────────────────────────────────────────────────────────────────
# In-memory state
# ───────────────────────────────────────────────────────────────────────────

latest_telemetry: dict = {
    "x": 0.0,
    "y": 0.0,
    "heading": 0.0,
    "error": None,
    "obstacles": [],
    "timestamp": None,
    "battery": "LOW",
}

latest_command: dict = {
    "start": False,
    "speed": 150,
    "target_x": None,
    "target_y": None,
    "message": "idle",
    "timestamp": None,
}

# ───────────────────────────────────────────────────────────────────────────
# WebSocket connection manager
# ───────────────────────────────────────────────────────────────────────────


class ConnectionManager:
    """Manages WebSocket connections for broadcasting telemetry to clients."""

    def __init__(self):
        self.active: List[WebSocket] = []

    async def connect(self, ws: WebSocket) -> None:
        """Accept and register a new WebSocket connection."""
        await ws.accept()
        self.active.append(ws)

    def disconnect(self, ws: WebSocket) -> None:
        """Remove a WebSocket from the active connections list."""
        if ws in self.active:
            self.active.remove(ws)

    async def broadcast(self, data: dict) -> None:
        """Send data to all active connections. Remove any dead connections."""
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
    """Robot telemetry data model."""

    x: float
    y: float
    heading: float
    obstacle_distance: Optional[float] = None
    error: Optional[str] = None
    raw_scan: Optional[List[List[float]]] = None


class CommandUpdate(BaseModel):
    """Robot command update model - all fields are optional."""

    start: Optional[bool] = None
    speed: Optional[int] = None
    target_x: Optional[float] = None
    target_y: Optional[float] = None
    message: Optional[str] = None

# ───────────────────────────────────────────────────────────────────────────
# HTTP routes
# ───────────────────────────────────────────────────────────────────────────

@app.get("/")
def root() -> dict:
    """Health check endpoint."""
    return {"status": "backend running"}


@app.post("/telemetry")
async def post_telemetry(data: Telemetry) -> dict:
    """
    Receive telemetry data from Arduino.
    
    Stores latest telemetry and broadcasts to all connected WebSocket clients.
    """
    global latest_telemetry
    latest_telemetry = data.model_dump()
    if data.raw_scan:
        latest_telemetry["obstacles"] = process_lidar_scan(data.raw_scan, data.x, data.y, data.heading)
    latest_telemetry["timestamp"] = time.time()

    # Push to all connected browser clients immediately
    await manager.broadcast({"type": "telemetry", "data": latest_telemetry})

    return {"ok": True}


@app.get("/telemetry")
def get_telemetry() -> dict:
    """Get the latest telemetry data."""
    return latest_telemetry


@app.get("/commands")
def get_commands() -> dict:
    """Get the latest command for Arduino to execute."""
    return latest_command


@app.post("/commands")
def set_commands(cmd: CommandUpdate) -> dict:
    """
    Receive command updates from the GUI.
    
    Updates the command state with any provided fields.
    """
    global latest_command
    update = cmd.model_dump(exclude_unset=True)
    update["timestamp"] = time.time()
    latest_command.update(update)
    return {"ok": True, "command": latest_command}

# ───────────────────────────────────────────────────────────────────────────
# WebSocket endpoint
# ───────────────────────────────────────────────────────────────────────────

@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    """
    WebSocket endpoint for real-time telemetry streaming.
    
    Broadcasts latest telemetry to each client that connects.
    Disconnects gracefully on client disconnect or error.
    """
    await manager.connect(ws)
    try:
        # Send the current state immediately on connect
        await ws.send_json({"type": "telemetry", "data": latest_telemetry})
        # Keep alive — browser sends pings, we just wait
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        manager.disconnect(ws)
    except Exception:
        manager.disconnect(ws)

# ───────────────────────────────────────────────────────────────────────────
# GUI serving
# ───────────────────────────────────────────────────────────────────────────

@app.get("/gui")
def serve_gui():
    """Serve the HTML GUI from index.html in the same directory."""
    gui_path = os.path.join(os.path.dirname(__file__), "index.html")
    if os.path.exists(gui_path):
        return FileResponse(gui_path)
    return {"error": "index.html not found next to main.py"}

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
