# An Infrastructure-free Human Tracking System based on UWB Signals

**InfraFree-UWB-Tracking** is an infrastructure-free human-following robot system designed to operate without external anchors installed in the environment. By inverting the traditional localization setup, three Ultra-Wideband (UWB) anchors are mounted directly on the mobile robot to track a moving human tag.

The system utilizes a distributed architecture that leverages a **Hampel filter** at the edge to suppress multipath outliers. It employs a **Nonlinear Least Squares (NLLS)** solver coupled with an **Extended Kalman Filter (EKF)** to ensure robust state estimation. Experimental results demonstrate a stable update rate of 20 Hz, enabling smooth real-time tracking in cluttered indoor environments.


## System Architecture

The system adopts a decentralized architecture comprising three distinct layers:

1. **Edge Layer (Sensing & Filtering)**
* Consists of three ESP32 units (Master, Slave 1, and Slave 2) equipped with DW3000 UWB modules.

* The Master node coordinates Time Division Multiple Access (TDMA) scheduling to initiate Single-Sided Two-Way Ranging (SS-TWR) sequentially.

* Implements a real-time Hampel Filter to identify and remove Non-Line-of-Sight (NLOS) outliers before data transmission.

2. **Computing Layer (Estimation & Visualization)**
* A Python-based WebSocket server aggregates the filtered ranging data.

* A web-based interface (HTML/JS) solves for relative coordinates using NLLS and smooths the trajectory using an EKF based on a Constant Velocity model.

3. **Actuation Layer (Control)**
* An Arduino UNO receives high-level control commands (target distance and heading error).

* Implements a Dual-Loop Controller: an outer loop for trajectory tracking and an inner PID loop for attitude maintenance using a GY-85 IMU.


## Hardware Requirements

* **Microcontroller:** 1x Arduino UNO (Motor Controller) 

* **Computing:** 1x Laptop (Running the WebSocket Server) 

* **UWB Modules:** 4x ESP32-WROOM with DW3000 UWB modules (1 Tag, 3 Anchors) 

* **IMU:** 1x GY-85 (ADXL345, ITG3205, HMC5883L) 

* **Motor Driver:** 1x L298N 


## Software Prerequisites

* **Arduino IDE:** Required for flashing firmware to the ESP32 and Arduino UNO.
* **Python 3.8+:** Required for running the WebSocket server.
* **Python Libraries:** `websockets`, `asyncio`.
* **Web Browser:** Google Chrome or Microsoft Edge is recommended for the visualization interface.


## Installation and Setup

### 1. Firmware Upload

Flash the specific firmware to the corresponding hardware components using the Arduino IDE. Ensure the [dw3000 library](https://github.com/Makerfabs/Makerfabs-ESP32-UWB-DW3000) is installed before compilation.

**Important:** Before uploading, you must modify the configuration parameters marked with `TODO` in the source code (e.g., WiFi credentials, calibration constants).

* **Tag:** Upload `esp32_tag.ino` to the ESP32 carried by the user.

* **Anchor Master (A):** Upload `esp32_anchor_master.ino` to the main ESP32 on the robot.

* **Anchor Slave 1 (B):** Upload `esp32_anchor_slave1.ino` (Front-Left Anchor).

* **Anchor Slave 2 (C):** Upload `esp32_anchor_slave2.ino` (Front-Right Anchor).

* **Motor Controller:** Upload `arduino_uno.ino` to the Arduino UNO.


### 2. Computing Layer Setup

Ensure your laptop and the ESP32 Master are connected to the same network (configure SSID/Password in `esp32_anchor_master.ino`).

1. Navigate to the directory containing the server script.
2. Start the WebSocket server:
```bash
python websocket_server.py
```

### 3. Interface Launch

Open `control.html` in a web browser. This dashboard provides:

* Real-time visualization of the robot and target positions.
* **Manual Mode:** Direct control interface.
* **Auto Follow Mode:** EKF state monitoring and autonomous tracking activation.


## Usage

1. Power on all ESP32 modules and the Arduino UNO.
2. Verify that the ESP32 Master has successfully connected to the WiFi network.
3. Open the Web Interface (`control.html`). The status indicator should change to "Connected".
4. **Manual Mode:** Use the keyboard arrow keys to drive the robot manually.
5. **Auto Mode:** Click the "Auto Follow" button. The system will perform NLLS trilateration and EKF estimation to autonomously follow the UWB tag.


## Acknowledgement

We extend our sincere gratitude to Prof. Fang-Jing Wu for her mentorship and guidance throughout this project. We also thank the laboratory members for their valuable insights and technical support during the development and testing phases.