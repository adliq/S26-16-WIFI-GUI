# Optimus Semi-Autobot — Wireless Communication & Control Station

**Virginia Tech | Electrical and Computer Engineering | Senior Design 2025–2026 | Team S26-16**

## 1. Project Overview

Optimus Semi-Autobot is a low-cost, semi-autonomous robotic platform designed to navigate between user-defined points of interest without relying on predefined tracks or physical guidance systems.

The robot is designed to leverage simultaneous localization and mapping (SLAM), sensor fusion, path planning, and obstacle avoidance to navigate through its surrounding environment while maintaining wireless communication with a remote control station.

This repository contains the wireless communication infrastructure and web-based graphical user interface (GUI) developed for the robot. The control station allows users to remotely monitor the robot's position, visualize its surrounding environment, configure navigation parameters, and issue movement commands in real time.

The system establishes bidirectional communication between an Arduino GIGA R1 WiFi microcontroller and a browser-based control station through a Python backend.

## 2. Key Features

### Real-Time Monitoring

- Live visualization of the robot's X and Y coordinates.
- Real-time heading and orientation monitoring through a digital compass.
- Front-facing obstacle distance monitoring.
- Visual warnings for nearby obstacles.
- Error and status notifications.
- Timestamped event logging.
- Automatic WebSocket reconnection.

### Interactive Mapping

- Real-time 2D grid-based environment visualization.
- 20 × 20 grid representing a 10 m × 10 m operational area.
- Spatial resolution of 0.5 m × 0.5 m per cell.
- Visualization of detected obstacles.
- Robot position and orientation tracking.
- Historical movement trail visualization.
- Interactive destination selection by clicking on the map.

### Remote Robot Control

- Start and stop commands.
- Motor speed adjustment through PWM values ranging from 0 to 255.
- Manual destination coordinate entry.
- Interactive point-of-interest selection.
- Wireless transmission of navigation commands.
- Local map and movement history reset.

## 3. System Architecture

The communication system consists of three primary components:

1. **Embedded system:** Arduino GIGA R1 WiFi.
2. **Backend server:** Python-based FastAPI application.
3. **Frontend:** Browser-based graphical control station.

```mermaid
flowchart TD
    S["Sensor Subsystem<br/>LiDAR, IMU, GPS"] --> A["Arduino GIGA R1 WiFi"]
    A --> M["Motor Drivers and Motors"]

    A -->|"HTTP POST /telemetry"| B["FastAPI Backend"]
    B -->|"HTTP GET /commands response"| A

    B -->|"WebSocket /ws"| C["Web-Based Control Station"]
    C -->|"HTTP POST /commands"| B

    U["User"] <-->|"Monitoring and Control"| C
```

The Arduino handles the robot's embedded operations, while the backend acts as a communication bridge between the robot and the user interface.

The frontend provides visualization and supervisory control without requiring navigation computations to be performed in the browser.

## 4. Hardware Overview

The overall robotic platform was designed around the following hardware components:

| Component | Purpose |
|---|---|
| Arduino GIGA R1 WiFi | Central microcontroller and wireless communication |
| RPLiDAR A1M8 | Environmental scanning and obstacle detection |
| SparkFun ICM-20948 9DoF IMU | Motion and orientation measurements |
| NEO-F9P-15B GPS | Global positioning |
| Dual MC33926 Motor Drivers | Motor direction and speed control |
| Four 70:1 Metal Gearmotors | Mechanical movement |
| All-Terrain Robot Wheels | Mobility across different surfaces |
| 22.2 V 6S LiPo Battery | Main power supply |
| MAX31855 Thermocouple Amplifier | Battery temperature monitoring |

The wireless control station communicates with the Arduino rather than directly interfacing with individual sensors or motor drivers.

## 5. Software Stack

| Technology | Application |
|---|---|
| Python | Backend development |
| FastAPI | REST API and WebSocket server |
| Uvicorn | ASGI application server |
| Pydantic | Data validation and serialization |
| HTML5 | Graphical user interface structure |
| CSS3 | Dashboard styling and layout |
| JavaScript | Interactive controls and real-time visualization |
| HTML5 Canvas | Grid mapping and compass rendering |
| WebSockets | Real-time telemetry streaming |
| HTTP / REST API | Telemetry transmission and command exchange |
| JSON | Structured communication between subsystems |
| Wi-Fi | Wireless network connectivity |

## 6. How the System Works

### 6.1 Robot-to-Server Communication

The Arduino collects and processes information from the robot's sensors. It transmits the resulting telemetry to the backend server using HTTP POST requests.

Telemetry includes:

- X and Y position in meters.
- Heading in degrees.
- Distance to the nearest reported front-facing obstacle.
- Detected obstacle coordinates.
- Error messages.

The backend validates incoming data using Pydantic models, attaches a timestamp, and stores the latest telemetry in memory.

Example telemetry packet:

```json
{
    "x": 1.5,
    "y": 2.0,
    "heading": 90.0,
    "obstacle_distance": 0.75,
    "error": null,
    "obstacles": [
        [2.0, 2.5],
        [2.5, 3.0]
    ]
}
```

### 6.2 Backend-to-GUI Communication

The graphical user interface establishes a persistent WebSocket connection with the FastAPI backend.

Whenever the backend receives new telemetry from the Arduino, it immediately broadcasts the updated data to all connected browser clients.

This eliminates the need for the browser to continuously poll the server for new sensor readings.

Upon receiving telemetry, the frontend:

1. Updates the robot's position and orientation.
2. Adds detected obstacles to the map.
3. Updates the robot's movement trail.
4. Refreshes telemetry readings.
5. Updates obstacle warnings and error notifications.
6. Redraws the map and digital compass.

If the WebSocket connection is interrupted, the frontend automatically attempts to reconnect after three seconds.

### 6.3 GUI-to-Robot Communication

Users interact with the robot through the graphical control station.

When a user changes the motor speed, selects a destination, or issues a start or stop command, the frontend sends an HTTP POST request to the backend.

The backend updates its stored command state. The Arduino retrieves the latest command by periodically sending HTTP GET requests to the server.

Example command state:

```json
{
    "start": true,
    "speed": 150,
    "target_x": 3.0,
    "target_y": 2.5,
    "message": "start"
}
```

The Arduino is responsible for interpreting these commands and executing the corresponding embedded control and navigation operations.

### 6.4 Communication Sequence

```mermaid
sequenceDiagram
    participant U as User
    participant G as Browser GUI
    participant B as FastAPI Backend
    participant A as Arduino GIGA R1

    G->>B: Establish WebSocket connection
    B-->>G: Send latest telemetry

    loop Telemetry updates
        A->>B: POST /telemetry
        B-->>G: Broadcast telemetry
        G->>G: Update map and dashboard
    end

    U->>G: Select destination or movement command
    G->>B: POST /commands
    B->>B: Update command state

    A->>B: GET /commands
    B-->>A: Return latest command
    A->>A: Process navigation command
```

## 7. Graphical User Interface

The control station is implemented using HTML, CSS, and JavaScript without requiring an external frontend framework.

The interface consists of several functional sections.

### Interactive Map

The map displays the robot's surrounding environment using a fixed two-dimensional grid.

| Parameter | Value |
|---|---|
| Grid width | 20 cells |
| Grid height | 20 cells |
| Cell resolution | 0.5 m |
| Total mapped area | 100 m² |
| Map dimensions | 10 m × 10 m |
| World origin | (0, 0) |
| Grid origin | (10, 10) |
| Maximum stored obstacle points | 5,000 |
| Maximum stored trail points | 300 |

The map uses different visual indicators to distinguish between environmental and navigation information:

- **Green arrow:** Current robot position and orientation.
- **Red cells:** Detected obstacles.
- **Green trail:** Previously visited positions.
- **Blue marker:** Selected destination.
- **Dashed blue line:** Direct visual reference between the robot and its destination.

The dashed line represents the direction toward the destination rather than the robot's computed obstacle-avoidance path.

### Coordinate Transformation

The robot operates using world coordinates measured in meters, while the frontend renders information using canvas pixel coordinates.

World coordinates are converted into grid indices using:

```text
grid_x = 10 + round(world_x / 0.5)
grid_y = 10 + round(world_y / 0.5)
```

The frontend also performs world-to-canvas and canvas-to-world transformations to support robot visualization and interactive destination selection.

The map automatically adjusts its rendering scale when the browser window is resized.

### Telemetry Dashboard

The telemetry dashboard displays:

- Current X position.
- Current Y position.
- Robot heading.
- Digital compass.
- Front obstacle distance.
- Error and status messages.
- Last telemetry update time.

Obstacle proximity is visually classified using the following thresholds:

| Obstacle Distance | Indicator |
|---|---|
| 0.4 m or greater | Normal |
| 0.2 m to less than 0.4 m | Warning |
| Less than 0.2 m | Danger |

These indicators provide visual feedback to the operator.

### Motor Speed Control

The motor speed slider allows the operator to configure the requested PWM value between 0 and 255.

The default PWM value is 150.

A 300 ms debounce mechanism prevents unnecessary HTTP requests while the user continuously adjusts the slider.

### Destination Control

The user can select a destination through either of the following methods:

- Entering the desired X and Y coordinates manually.
- Clicking a location on the interactive map.

After selecting a destination, the user presses **Send Destination** to transmit the target coordinates to the backend.

The robot can then retrieve the updated destination through its command polling mechanism.

### Event Logging

The control station maintains a timestamped event log containing:

- Connection and disconnection events.
- Commands sent to the backend.
- Destination changes.
- Communication errors.
- Robot-reported errors.
- Map reset events.

## 8. Backend API Reference

The FastAPI backend exposes the following endpoints:

| Method | Endpoint | Description |
|---|---|---|
| GET | `/` | Check backend availability |
| GET | `/gui` | Serve the graphical control station |
| POST | `/telemetry` | Receive telemetry from the robot |
| GET | `/telemetry` | Retrieve the latest telemetry |
| POST | `/commands` | Update robot control commands |
| GET | `/commands` | Retrieve the latest command state |
| WebSocket | `/ws` | Stream live telemetry to browser clients |
| GET | `/docs` | Interactive Swagger API documentation |

### Telemetry Data Model

| Field | Type | Description |
|---|---|---|
| `x` | Float | Robot X position in meters |
| `y` | Float | Robot Y position in meters |
| `heading` | Float | Robot heading in degrees |
| `obstacle_distance` | Optional Float | Front obstacle distance in meters |
| `error` | Optional String | Robot-reported error message |
| `obstacles` | List | Detected obstacle coordinate pairs |
| `timestamp` | Float | Server-generated Unix timestamp |

### Command Data Model

| Field | Type | Description |
|---|---|---|
| `start` | Boolean | Requested movement state |
| `speed` | Integer | Requested motor PWM value |
| `target_x` | Optional Float | Destination X coordinate |
| `target_y` | Optional Float | Destination Y coordinate |
| `message` | String | Command identifier |
| `timestamp` | Float | Server-generated Unix timestamp |

The backend supports partial command updates, allowing individual parameters to be modified without overwriting the remaining command state.

## 9. Navigation and Obstacle Avoidance

The broader senior design project was designed to support semi-autonomous navigation using sensor fusion, environmental mapping, and path planning.

The navigation design includes:

- GPS, IMU, and LiDAR sensor integration.
- Kalman filter-based sensor fusion.
- Grid-based environmental mapping.
- Dynamic obstacle detection and avoidance.
- Static obstacle avoidance using Bézier curve path generation.
- Pure pursuit-based navigation.
- Dynamic path replanning.
- Navigation between user-defined points of interest.

The wireless control station provides the communication and visualization infrastructure required to interact with these embedded navigation functions.

The navigation algorithms themselves are outside the scope of the Python backend and browser frontend contained in this repository.

## 10. Repository Structure

```text
S26-16-WIFI-GUI/
│
├── main.py            # FastAPI backend and communication server
├── index.html         # Web-based graphical control station
├── requirements.txt   # Python dependencies
└── README.md          # Project documentation
```

### `main.py`

Responsible for:

- REST API endpoints.
- Telemetry validation.
- Command state management.
- WebSocket connection management.
- Broadcasting telemetry to connected clients.
- Serving the frontend interface.

### `index.html`

Responsible for:

- Dashboard layout and styling.
- Interactive grid visualization.
- Robot position and orientation rendering.
- Telemetry display.
- WebSocket communication.
- HTTP command transmission.
- User interaction and event logging.

### `requirements.txt`

Contains the Python dependencies required to run the backend server.

## 11. Installation and Setup

### Prerequisites

- Python 3.11 or newer.
- Git.
- A modern web browser.
- A Wi-Fi network accessible to both the Arduino and the computer hosting the backend.

### Step 1: Clone the Repository

```bash
git clone https://github.com/adliq/S26-16-WIFI-GUI.git
cd S26-16-WIFI-GUI
```

### Step 2: Create a Virtual Environment

```bash
python -m venv venv
```

Activate the virtual environment.

**Windows:**

```bash
venv\Scripts\activate
```

**Linux / macOS:**

```bash
source venv/bin/activate
```

### Step 3: Install Dependencies

```bash
pip install -r requirements.txt
```

### Step 4: Start the Backend Server

```bash
uvicorn main:app --host 0.0.0.0 --port 8000
```

Binding the server to `0.0.0.0` allows other devices on the local network to communicate with the backend.

### Step 5: Open the Control Station

Navigate to:

```text
http://localhost:8000/gui
```

To access the control station from another device on the same network, use the host computer's local IP address:

```text
http://<HOST_IP_ADDRESS>:8000/gui
```

Interactive API documentation is available at:

```text
http://localhost:8000/docs
```

### Step 6: Connect the Arduino

Configure the Arduino firmware to:

1. Connect to the same Wi-Fi network as the backend server.
2. Use the host computer's local IP address and port 8000.
3. Transmit sensor telemetry to `/telemetry`.
4. Periodically retrieve movement commands from `/commands`.
5. Process the received commands through the embedded navigation and motor control software.

Ensure that the host computer's firewall permits incoming connections on port 8000.

## 12. Testing Without the Physical Robot

The backend and graphical user interface can be tested independently of the Arduino by manually submitting simulated telemetry.

Start the backend and open the graphical control station.

Navigate to the Swagger API documentation:

```text
http://localhost:8000/docs
```

Select `POST /telemetry`, click **Try it out**, and submit the following example:

```json
{
    "x": 1.0,
    "y": 2.0,
    "heading": 45.0,
    "obstacle_distance": 0.3,
    "error": null,
    "obstacles": [
        [1.5, 2.5],
        [2.0, 3.0],
        [2.5, 3.5]
    ]
}
```

The graphical control station should update to display the simulated robot position, heading, obstacle locations, and proximity warning.

Robot control commands can also be tested by interacting with the GUI and inspecting the resulting command state at:

```text
http://localhost:8000/commands
```

This enables independent testing of the frontend, backend, API endpoints, and WebSocket communication without requiring the physical robotic platform.

## 13. Current Limitations and Future Improvements

The current implementation provides a lightweight control station intended for local-network robotic operation.

Potential improvements include:

- Persistent storage of maps and telemetry history.
- Authentication and encrypted network communication.
- Robot-specific heartbeat and connection monitoring.
- Command acknowledgments and execution confirmation.
- Automatic detection of stale telemetry.
- Server-side validation of destination boundaries and PWM ranges.
- Visualization of computed navigation paths.
- Battery voltage and temperature monitoring.
- Multiple waypoint scheduling.
- Exporting telemetry and navigation data for offline analysis.
- Support for multiple robotic platforms.

The current backend stores telemetry and command states in memory. These states are reset when the backend server restarts.

The GUI connection indicator represents the browser's WebSocket connection to the backend, not necessarily the Arduino's connection status.

## 14. Project Team

**Team S26-16 — Optimus Semi-Autobot**

- Christian Font
- Gavin Chiorazzi
- Joshua Jones
- Daniel Kang
- Jackson Childers
- Adli Qanadilo

**Institution:** Virginia Polytechnic Institute and State University (Virginia Tech)

**Department:** Bradley Department of Electrical and Computer Engineering

**Academic Year:** 2025–2026

---

Developed as part of Virginia Tech's Electrical and Computer Engineering Senior Design program, integrating embedded systems, robotics, wireless communication, full-stack software development, and real-time environmental visualization.
