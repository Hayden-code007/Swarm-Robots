# Cooperative Swarm Robots for Autonomous Object Transport 🤖🤝

This project presents a **vision-based swarm robotics system** where multiple robots coordinate autonomously to transport objects and navigate toward destinations without centralized human intervention. The system combines **computer vision, wireless communication, and embedded control** to achieve scalable and reliable swarm behavior.

## 📌 Project Overview
- Robots are controlled using **ESP8266 microcontrollers**
- **ArUco markers** are used for real-time localization and orientation
- A **camera-based global vision system** tracks robots and destinations
- Robots communicate wirelessly using the **ESP-NOW protocol**
- A Python-based controller computes navigation commands dynamically

The system supports **leader–follower behavior**, obstacle avoidance, destination handling, and safe inter-robot coordination.

## 🧠 System Architecture
- **Controller (Python)**
  - Captures live video stream
  - Detects ArUco markers
  - Computes distance and orientation
  - Sends movement commands to robots via HTTP
- **Swarm Robots**
  - ESP8266 microcontroller
  - Motor driver + DC motors
  - Obstacle detection sensors
  - Wireless ESP-NOW communication

## 🛠️ Technologies Used
### Hardware
- ESP8266 Microcontroller  
- DC Motors + Motor Driver  
- Obstacle Sensors  
- Mobile Phone / IP Camera  
- ArUco Markers (DICT_6X6_250)

### Software
- Python  
- OpenCV (opencv-contrib-python)  
- NumPy  
- ESP-NOW Protocol  
- Embedded C (ESP8266 firmware)

## 📷 Vision & Navigation
- ArUco markers identify:
  - Robot position
  - Orientation
  - Destination points
- Navigation is based on:
  - Distance calculation
  - Angle between robot heading and target vector
  - Cross-product logic for left/right turning
- Robots dynamically adjust motion in real time

## 🚧 Obstacle Avoidance
- Onboard sensors detect obstacles:
  - Front
  - Left
  - Right
- Robots report obstacle status to the controller
- Controller switches robot into **avoidance mode**:
  - Reverse
  - Turn
  - Resume navigation

## 🔄 Robot States
- IDLE  
- NAVIGATING  
- WAITING_AT_DESTINATION  
- AVOIDING  
- RETURNING_HOME  
- TASK_COMPLETE  

## 📊 Results
- Stable ESP-NOW communication (15–20 m indoor range)
- >95% synchronization accuracy between robots
- Smooth multi-robot navigation
- Reliable obstacle avoidance
- Scalable swarm behavior

## 🚀 Applications
- Industrial automation
- Warehouse logistics
- Surveillance
- Multi-agent coordination
- Autonomous transport systems

## ▶️ How to Run

### Prerequisites
- Python 3.8 or above
- ESP8266 robots flashed with firmware supporting:
  - ESP-NOW communication
  - HTTP endpoints (`/move` and `/status`)
- Mobile phone / IP camera streaming video
- Printed ArUco markers (DICT_6X6_250)

### Steps
1. Clone the repository:
   ```bash
   git clone https://github.com/your-username/your-repo-name.git
   cd your-repo-name

2. Install required python libraries:
   ```bash
   git clone https://github.com/your-username/your-repo-name.git
   cd your-repo-name

3. Update configuration in SWARMROBOTBRAIN.py:
  - Update you camera stream URL :
     "CAMERA_URL = "http://<PHONE_IP>:<PORT>/video""
  - Update robot IP Address :
     "ip": "10.200.xxx.xxx""

4. Power ON all swarm robots and ensure they are connected to the same network as the controller.

5. Run the controller script:
     ```bash
     
      python SWARMROBOTBRAIN.py

6. A live window will open showing:

- Detected ArUco markers

- Robot positions and destinations

- Real-time movement commands

7. Press q to safely stop all robots and exit the program.

### Notes

    Ensure adequate lighting for reliable ArUco detection

    Robots must remain within camera field of view

    Indoor testing is recommended for stable communication
   






