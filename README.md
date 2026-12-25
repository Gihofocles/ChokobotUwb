<div align="center">

  # Chokobots UWB

  **Set of collaborative robots with self-docking and navigation via sensor fusion and odometry**

  ![Estado](https://img.shields.io/badge/Status-On%20development-yellow?style=for-the-badge)
  ![Licence](https://img.shields.io/badge/Licence-IPN%20%2F%20Academic%20use-red?style=for-the-badge)
  ![Tecnology](https://img.shields.io/badge/Hardware-UWB%20DW3000-orange?style=for-the-badge)

  <!-- <img src="assets/demo.png" alt="Demo de ChokobotUwb" width="600"> -->
</div>

---

## Description
Real-time location systems (RTLS) are critical for autonomous robot navigation in logistics and industrial environments. This project presents the design and experimental implementation of a distributed, embedded localization architecture tailored for omnidirectional mobile robots with Mecanum wheels. The proposed architecture decouples low-level sensor data acquisition from high-level estimation algorithms using **ESP32-S3** microcontrollers and a **Raspberry Pi 4** single-board computer. The ultra-wideband (UWB) localization subsystem utilizes **DWM3000** transceivers arranged in an Anchor-Tag configuration, leveraging the **Double-Sided Two-Way Ranging (DS-TWR)** protocol.

To mitigate measurement errors arising from data flow interruptions and indoor disturbances, the system implements:
- **Timeout handling** for communication failures.
- **Anomalous measurement rejection** ($|d_k - d_{k-1}| > 0.8\text{ m}$).
- **Hybrid statistical filtering** (70% median and 30% mean).
- **Planar geometric projection** prior to trilateration.
- **TDMA scheduling** (Time-Division Multiple Access) to prevent communication collisions between tags.

State estimation is executed within **ROS 2** via the `robot_localization` package. To minimize drift associated with wheel slippage, accumulated X-Y odometry from encoders is omitted. Instead, an **Extended Kalman Filter (EKF)** fuses absolute UWB positioning, orientation and acceleration data from a **GY-87 IMU**, and kinematic wheel velocities. Experimental validation confirms that the system maintains robust position tracking despite packet loss, delivering reliable spatial estimates for continuous navigation.

**System architecture**:

<center><img src="assets/SysArq.png" alt="System arquitecture" width="300"></center>

## Characteristics
- ** UWB DW3000 based RTLS**
- ** Mecanum Wheels**
- ** Ros2 and docker**

## Hardware and technology
| Component / Tools | Description |
| :--- | :--- |
| **Language / Framework** | C++ / Python / Ros2 / Docker / MQTT / Node-Red. |
| **Hardware** | UWB DW3000, ESP32 s3, Raspberry pi 4, IMU sensor, Encoder. |
| **Tools** | VS Code / Linux / Arduino IDE |