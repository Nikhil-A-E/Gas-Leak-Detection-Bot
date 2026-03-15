# Gas Leak Detection Bot

Built during a 24-hour hackathon at **NavaNieti**, conducted at NIE. We are **Team Agnivekshan**. 

This repository contains the complete source code and documentation for our Gas Leak Detection Bot, which uses an ESP32 as the main controller and an ESP32-CAM for live video streaming.

## 👥 Contributors

*   **Nikhil A E** - [Nikhil-A-E](https://github.com/Nikhil-A-E)
*   **Sujan S** - [S-SUJAN-S](https://github.com/S-SUJAN-S)
*   **Hemanth M R** - [Phantom-864](https://github.com/Phantom-864)
*   **Naren Karthik K** - [NarenLeo](https://github.com/NarenLeo)

## 📌 Project Overview

The Gas Leak Detection Bot is an autonomous and manually controllable rover designed to safely detect hazardous gas leaks (like LPG and CO) in industrial or inaccessible environments. It features a custom-built web dashboard for real-time telemetry, gas level tracking, environmental mapping (dead-reckoning), and live MJPEG video streaming.

### Key Features
*   **Dual Mode Navigation**: Supports both Manual control (via an on-screen D-Pad) and Autonomous traversal (using Ultrasonic and IR sensors for obstacle avoidance).
*   **Live Gas Monitoring**: Uses MQ-9 sensors to detect CO and LPG, rendering real-time graphs and triggering visual/auditory alerts on critical thresholds.
*   **Live Video Feed**: Integrated ESP32-CAM streams a live feed to the dashboard.
*   **Mapping & Dead-Reckoning**: Uses an MPU6050 gyroscope to estimate heading and track the robot's movement path, dropping critical alert markers on the generated map when gas levels are dangerous.
*   **Safety Override**: Completely stops movement and raises alarms (Buzzer & UI notifications) when dangerous gas concentrations are detected.

## 🛠️ Hardware Components

1.  **ESP32 DevKit** (Main Controller)
2.  **ESP32-CAM** (Video Streaming Server)
3.  **L298N Motor Driver** & DC Motors
4.  **MQ-9 Gas Sensors** (for LPG and CO)
5.  **Ultrasonic Sensors (HC-SR04)** (Front & Back Obstacle Detection)
6.  **IR Sensors** (Left & Right Obstacle Detection)
7.  **MPU6050** (Gyroscope for Mapping & Heading)
8.  **Buzzer** (Audio Alarm)
9.  **Power Supply/Battery Pack**

## 🔌 Connection & Working

The system is distributed across two microcontrollers:

1.  **Main Controller (ESP32)**:
    *   Creates a Wi-Fi Hotspot named `ESP32_BOT` (Password: `12345678`).
    *   Hosts the interactive HTML dashboard on port `80`.
    *   Reads analog values from MQ-9 gas sensors to calculate PPM.
    *   Reads Ultrasonic sensors, IR sensors, and MPU6050 for navigation and orientation.
    *   Controls the L298N motor driver based on the selected mode (Manual/Auto) and safety constraints.
2.  **Camera Module (ESP32-CAM)**:
    *   Connects to the `ESP32_BOT` Wi-Fi hotspot (`192.168.4.2`).
    *   Initializes the camera hardware and HTTP server to serve the `/stream` video feed.
    *   The main dashboard dynamically embeds this stream feed.

## 📊 Methodology Flowchart

```mermaid
graph TD
    Start((START)) --> Init[System Initialization]
    Init --> InitCam[Initialize ESP32-CAM<br>Video Server]
    Init --> InitControl[Initialize ESP32 DevKit<br>Control Logic]
    
    InitCam --> ConnectWiFi[Connect to Wi-Fi]
    InitControl --> ConnectWiFi
    
    ConnectWiFi --> Dashboard[Load Web Dashboard]
    Dashboard --> CheckInput[Check User Input]
    
    CheckInput --> SelectMode{Select Mode?}
    
    SelectMode -- MANUAL --> ReadButtons[Read On-Screen Buttons]
    ReadButtons --> TransmitCmd[Transmit Movement<br>Command]
    TransmitCmd --> DriveMotors[Drive L298N Motors]
    
    SelectMode -- AUTO --> ReadAvoidSensors[Read Ultrasonic<br>& IR Sensors]
    ReadAvoidSensors --> ExecAvoidAlgo[Execute Obstacle<br>Avoidance Algo]
    ExecAvoidAlgo --> DriveMotors
    
    DriveMotors --> SafetyLoop[Safety & Sensing Loop<br>Parallel Process]
    
    SafetyLoop --> ReadGas[Read Gas Sensors<br>MQ-2 / MQ-7 / MQ-9]
    ReadGas --> ConvertPPM[Convert Analog<br>Voltage to PPM]
    ConvertPPM --> Thresh{Is Gas ><br>Threshold?}
    
    Thresh -- YES Danger --> Stop[STOP Motors]
    Stop --> Buzzer[Activate Buzzer]
    Buzzer --> CritAlert[Send CRITICAL ALERT<br>to Dashboard]
    CritAlert --> Telemetry[Telemetry Output]
    
    Thresh -- NO Safe --> LiveGraph[Update Live Graphs]
    Thresh -- NO Safe --> Continue[Continue Navigation]
    LiveGraph --> Telemetry
    Continue --> Telemetry
    
    Telemetry --> StreamIO[Stream Video MJPEG<br>Stream Sensor Data JSON]
    StreamIO --> Display[Display on Web Interface]
    
    Display --> LoopBack[LOOP BACK]
    LoopBack --> CheckInput
```

## 🚀 How to Use / Setup Instructions

1.  **Clone the Repository**:
    ```bash
    git clone https://github.com/Nikhil-A-E/Gas-Leak-Detection-Bot.git
    cd Gas-Leak-Detection-Bot
    ```
2.  **Flash the ESP32**:
    *   Open `ESP32/ESP32.ino` in the Arduino IDE.
    *   Select your ESP32 board and COM port.
    *   Upload the code.
3.  **Flash the ESP32-CAM**:
    *   Open `ESP32-CAM/ESP32_CAM.ino` in the Arduino IDE.
    *   Select the AI Thinker ESP32-CAM board.
    *   Ensure PSRAM is enabled in the tools menu if available.
    *   Upload the code (requires a serial FTDI programmer).
4.  **Connect Client**:
    *   Power up both boards.
    *   Connect your phone or laptop to the Wi-Fi network `ESP32_BOT` (Password: `12345678`).
    *   Open a web browser and navigate to `http://192.168.4.1` to access the dashboard!
