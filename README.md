<h1 align="center">Motorcyclist Behavior Monitoring System</h1>

<p align="center"><strong>Standalone motorcycle telemetry, from on-bike sensors to a live dashboard.</strong></p>
<p align="center">Team Volt Vision · EN 1190 Engineering Design Project · University of Moratuwa</p>

<p align="center">
  <a href="#how-it-works">How it works</a> ·
  <a href="#dashboard">Dashboard</a> ·
  <a href="#hardware">Hardware</a> ·
  <a href="#getting-started">Getting started</a>
</p>

<p align="center">
  <img src="docs/images/motorcycle-installation.png" width="850" alt="Volt Vision prototype mounted beneath a motorcycle seat, with its power wiring visible">
  <br><em>The Volt Vision prototype installed beneath a motorcycle seat.</em>
</p>

Team Volt Vision built a motorcycle-mounted prototype for rider training, rental fleet monitoring, and usage-based insurance research. It detects harsh riding events, computes a 0–100 rider score, and sends trip telemetry over GPRS without requiring a rider's phone. A microSD card keeps a local CSV log when cellular coverage is unavailable.

## How it works

An **ESP32-WROOM-32** combines acceleration and angular velocity from an **MPU6050** with position and speed from a **SIM808**. The firmware samples motion at a target **50 Hz**, polls GPS every **2 seconds**, and attempts a cloud upload every **30 seconds** when the modem is registered and its GPRS bearer is connected.

```mermaid
flowchart TD
    IMU["MPU6050 motion"] --> ESP["ESP32 event detection and scoring"]
    GPS["SIM808 GPS"] --> ESP
    ESP --> SD["microSD CSV log"]
    ESP --> CELL["SIM808 GPRS"]
    CELL --> CLOUD["Apps Script → Firebase Realtime Database"]
    CLOUD --> WEB["Live dashboard and daily reports"]
```

On first use, the mounted unit measures gravity while stationary and learns the forward axis during straight-line acceleration. It derives the remaining axis from those two measurements and saves the calibration in ESP32 flash for subsequent boots.

| Riding event | Detection signal | Firmware default |
| --- | --- | --- |
| Harsh acceleration | Forward acceleration in the calibrated motorcycle frame | Above 0.30 g |
| Harsh braking | Forward acceleration in the calibrated motorcycle frame | Below −0.40 g |
| Harsh cornering | GPS speed × calibrated yaw rate, expressed in g | Above 0.25 g in magnitude |
| Harsh maneuver | Calibrated roll rate while moving above 5 km/h | Above 50°/s in magnitude |
| Overspeed warning | Sustained GPS speed above the configured threshold | 20 km/h for 2 seconds |

The firmware counts threshold crossings for harsh events and applies cooldowns before counting another event of the same type. The **rider score** starts at 100 and subtracts penalties for weighted events per kilometer and time spent overspeeding relative to estimated trip duration. A 0.5 km distance floor stabilizes the event rate on short runs, and the final score is clamped to 0–100.

## Dashboard

The **live view** displays the rider score, distance, peak speed, overspeed duration, and counts for each harsh event. A Leaflet map and Chart.js speed trace show where the rider is and how speed has changed. Operators can open an event counter to inspect incidents and locate them on the map.

![Live dashboard showing trip metrics and the four harsh-event counters](docs/images/live-dashboard.png)

The **reports view** summarizes a selected day with a score gauge, events per kilometer, and a table of trip metrics. Its print layout supports saving a PDF from the browser.

<details>
<summary>View the historical reports screen</summary>

<br>

<img src="docs/images/historical-report.png" alt="Historical report with a date selector, score gauge, events-per-kilometer chart, and trip summary">

</details>

## Hardware

The custom **Altium PCB** connects the ESP32, IMU, microSD module, buzzer, and modem. The power design steps down the motorcycle's 12 V supply and uses a separate SIM808 supply with bulk capacitance to handle GSM transmit bursts. The **SolidWorks enclosure** was 3D printed with a tongue-and-groove joint, an accessible microSD slot, and an external antenna connection.

| SolidWorks enclosure | Assembled PCB |
| :---: | :---: |
| <img src="docs/images/enclosure-cad.png" width="360" alt="SolidWorks render of the enclosure with its lid lifted to show the circuit board"> | <img src="docs/images/assembled-pcb.png" width="360" alt="Populated Volt Vision PCB with ESP32 module, terminal blocks, and bulk capacitors"> |

The project report estimates **LKR 9,453** in production costs per unit, including LKR 9,433 in direct materials and LKR 20 in indirect costs.

## Getting started

### Preview the web dashboard

Run a static server from the repository root with Python 3.

```bash
python -m http.server 8000 --bind 127.0.0.1 --directory Dashboard
```

Open [Live dashboard](http://127.0.0.1:8000/) or [Daily reports](http://127.0.0.1:8000/reports.html). For your own test data, point `firebaseConfig` in both HTML files at your Firebase Realtime Database. Both pages read from the `data` node.

### Set up the device

1. Open the [Arduino sketch](Firmware/sketch_mar30b/sketch_mar30b.ino). Install the Arduino ESP32 board package and the libraries used by the sketch, including `MPU6050` (with `getMotion6()`) and `TelnetStream`.
2. Check the wiring against the [Altium project](PCB/Project_sem_1.PrjPcb). Set the SIM carrier APN in `connectGPRS()` and use your own telemetry endpoint in `sendToFirebase()`. The report describes a Google Apps Script bridge that writes to Firebase. Its source is required separately for a fresh deployment.
3. Upload the sketch and open the serial monitor at **115200 baud**. Follow the prompts for stationary and straight-line calibration. Use the serial or SD output to verify GPS fixes and logging, then verify that records reach Firebase.

| Directory | Contents |
| --- | --- |
| [`Firmware/`](Firmware/) | ESP32 Arduino sketch, event detection, scoring, and logging |
| [`Dashboard/`](Dashboard/) | Static HTML and JavaScript for live monitoring and daily reports |
| [`PCB/`](PCB/) | Altium project, schematic, board layout, and manufacturing outputs |
| [`Enclosure/`](Enclosure/) | SolidWorks parts and assemblies |

## Prototype validation

The team bench-tested IMU response, GPS parsing, GPRS uploads to Firebase, and CSV logging. After an initial calibration ride, the reported stationary gravity projections were **1.06 g up**, **−0.09 g forward**, and **0.02 g left**. The right-lean test produced **−0.37 g** on the left axis, confirming the expected sign.

The report proposes integrating the SIM808 directly on the PCB, adding crash detection and SOS alerts, and selecting overspeed thresholds based on GPS location.

## Team Volt Vision

**EN 1190 Engineering Design Project** · Department of Electronic and Telecommunication Engineering, University of Moratuwa

| Team member | Contribution |
| --- | --- |
| Jayasinghe L.K.M.S.S | Enclosure design lead |
| Rathnayake R.M.T.D | Firmware and PCB design |
| Thennakoon S.M.N.L | Dashboard and enclosure design |
| Thennakoon T.M.D.N | PCB design lead |

All four team members contributed to assembly, soldering, integration testing, and prototype evaluation. Photos, CAD renders, and dashboard screenshots are from the team's project report.
