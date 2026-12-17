# Communication Protocol — Orbis Rover Telemetry & Control

JSON-over-WebSocket command and telemetry specification for real-time teleoperation and diagnostics on the ESP32 controller.

---

## 1. Transport Stack

| Layer | Configuration |
| :--- | :--- |
| **Wi-Fi Mode** | ESP32 SoftAP |
| **HTTP Interface** | Port `80` (serves browser control interface at `/`) |
| **WebSocket API** | Port `81` (bidirectional JSON commands & telemetry) |
| **Telemetry Broadcast** | `20 Hz` (every `50 ms`) |
| **Client Heartbeat** | `4 Hz` (every `250 ms`) to satisfy the `2000 ms` watchdog |

---

## 2. Client → Robot Commands (JSON)

Multiple keys may be batched in a single WebSocket JSON text frame.

### Drive & Direct Override

| Key | Type | Range / Default | Description |
| :--- | :--- | :--- | :--- |
| `throttle` | `int` | `[-255, 255]` (`0`) | Longitudinal drive command |
| `steering` | `int` | `[-255, 255]` (`0`) | Differential turn command (`+` = right) |
| `diag` | `bool` | `false` | Enables bench diagnostics override |
| `proLeftPWM` | `int` | `[-255, 255]` | Direct left motor PWM override |
| `proRightPWM` | `int` | `[-255, 255]` | Direct right motor PWM override |

### Safety & Calibration

| Key | Type | Description |
| :--- | :--- | :--- |
| `estop` | `bool` | Latches emergency stop (immediate 0 PWM halt) |
| `clearEstop` | `bool` | Releases a latched emergency stop |
| `ebrake` | `bool` | Holds motors stopped whenever input is zero |
| `toggleRamp` | `bool` | Toggles 2.0 s linear throttle acceleration ramp |
| `setDistScale` | `double` | Updates odometry calibration multiplier (`0.1` – `5.0`) |

### Waypoint & Navigation

| Key | Type | Description |
| :--- | :--- | :--- |
| `navTarget` | `object` | Navigate to `{"x": 1.5, "y": 2.0}` (meters) |
| `cancelTarget` | `bool` | Aborts active point-to-point navigation |
| `resetOdom` | `bool` | Resets `(x, y, heading)` pose to origin |
| `goHome` | `bool` | Commands return-to-origin `(0, 0)` sequence |
| `planPath` | `array` | Multi-waypoint array with optional `speed` and `radius` |
| `pausePath` / `stopPath` | `bool` | Pauses or clears an active waypoint sequence |

---

## 3. Robot → Client Telemetry (`20 Hz`)

```json
{
  "leftRPM": 120.5,
  "rightRPM": 121.0,
  "leftPWM": 135,
  "rightPWM": 135,
  "voltage": 12.20,
  "current": 0.18,
  "power": 2.2,
  "batteryPct": 86,
  "x": 1.25,
  "y": -0.50,
  "z": 0.0,
  "heading": 1.5708,
  "ax": 0.01,
  "ay": -0.02,
  "az": 0.98,
  "pitch": 0.02,
  "roll": -0.01,
  "gyroZ": 0.00,
  "imuActive": true,
  "state": "NORMAL",
  "goingHome": false,
  "pathActive": true,
  "wpIdx": 1,
  "wpTotal": 3,
  "distTestActive": false,
  "distTestProgress": 0.0,
  "distTestTarget": 1.0,
  "distScale": 1.0,
  "rampActive": true,
  "estopActive": false,
  "ebrakeActive": false
}
```

- **Pose units:** `x`, `y`, `z` in meters; `heading`, `pitch`, `roll` in radians; `gyroZ` in rad/s.

---

## 4. Safety Watchdog

| Trigger | Threshold | Action |
| :--- | :--- | :--- |
| **Comms Watchdog** | `> 2000 ms` since last valid WebSocket JSON message | `driveStop()` zeroes PWM on both channels and pauses autonomous motion |
| **Socket Disconnect** | `WStype_DISCONNECTED` | Zeroes manual drive targets immediately; watchdog covers autonomous routines |
