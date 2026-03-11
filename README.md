# RealSense IMU Demo

Live demo of your Intel RealSense camera’s built‑in IMU: 3D orientation view and real-time accelerometer/gyroscope readings.

## Requirements

- **Camera:** RealSense with IMU (e.g. D435i, D455, T265).
- **Python:** 3.8+
- **OS:** Windows / Linux (RealSense SDK supported).

## Setup

```bash
cd imu
pip install -r requirements.txt
```

Install the [Intel RealSense SDK 2.0](https://github.com/IntelRealSense/librealsense) and ensure the camera is connected and recognized.

## Run

```bash
python imu_server.py
```

Then open **http://127.0.0.1:8080** in your browser. Use this URL (not a file path); the page and scripts are served by the app so everything loads correctly.

You’ll see:

- **3D view:** A box representing the camera orientation, updating in real time from the IMU.
- **Orientation:** Roll, pitch, and yaw (degrees) from a complementary filter (gyro + accel).
- **Accelerometer:** X, Y, Z in m/s².
- **Gyroscope:** X, Y, Z in rad/s.

Move and rotate the camera to see the cube and numbers update live.
