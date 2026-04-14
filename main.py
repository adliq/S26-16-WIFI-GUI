from fastapi import FastAPI
from pydantic import BaseModel
from typing import List, Optional

app = FastAPI()

latest_telemetry = {}
latest_command = {
    "start": False,
    "speed": 150,
    "target_x": None,
    "target_y": None,
    "message": "idle"
    
}

class Telemetry(BaseModel):
    x: float
    y: float
    heading: float
    obstacle_distance: Optional[float] = None
    error: Optional[str] = None
    obstacles: List[List[float]] = []

class CommandUpdate(BaseModel):
    start: Optional[bool] = None
    speed: Optional[int] = None
    target_x: Optional[float] = None
    target_y: Optional[float] = None
    message: Optional[str] = None

@app.get("/")
def root():
    return {"status": "backend running"}

@app.post("/telemetry")
def post_telemetry(data: Telemetry):
    global latest_telemetry
    latest_telemetry = data.model_dump()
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
    latest_command.update(update)
    return {"ok": True, "command": latest_command}