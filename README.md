# Intelligent Assistant for Visually Impaired People

## 1. Project Description

This project aims to improve the autonomy and safety of visually
impaired people through a portable intelligent assistant. The ESP32
receives distance measurements from the VL53L0X sensor and controls a
vibration motor to warn the user about nearby obstacles. The OV7670
camera captures images of the environment, which are sent over Wi-Fi to
an AI backend for object detection and scene description.

## 2. Hardware Components

-   **ESP32-WROOM-32:** Main microcontroller.
-   **OV7670:** Camera used to capture images.
-   **VL53L0X ToF:** Distance sensor used to detect nearby obstacles.
-   **5V PWM vibration motor:** Provides haptic alerts.
-   **Push buttons:** Used for image capture and SOS activation.

## 3. Technologies Used

-   **Arduino IDE (C/C++):** ESP32 firmware development.
-   **Python and FastAPI:** Backend for image processing and AI
    inference.
-   **Blynk IoT:** Dashboard for displaying measurements and detection
    results.
-   **Wi-Fi:** Communication between the ESP32 and the backend.
-   **I²C:** Communication between the ESP32 and the VL53L0X sensor.
-   **Computer Vision:** Image analysis and object detection.

## 4. AI Models

The project uses two AI models:

-   **RT-DETR-L:** Main object-detection model. It identifies objects
    and determines their position (left, center or right).
-   **YOLOE-26s-seg-pf:** Secondary model used as a fallback when the
    primary model does not detect objects.

The detection results are processed to provide a description of the
user's environment in French.

## 5. Project Architecture

The system is organized into three main parts: the embedded device, the
AI backend and the monitoring dashboard.

``` text
                  EMBEDDED DEVICE
        +--------------------------------+
        |            ESP32               |
        |                                |
        |  +--------------------------+  |
        |  | VL53L0X Distance Sensor  |  |
        |  +--------------------------+  |
        |                                |
        |  +--------------------------+  |
        |  | OV7670 Camera            |  |
        |  +--------------------------+  |
        |                                |
        |  +--------------------------+  |
        |  | Capture Button / SOS     |  |
        |  +--------------------------+  |
        |                                |
        |  +--------------------------+  |
        |  | Vibration Motor          |  |
        |  +--------------------------+  |
        +---------------+----------------+
                        |
                  Wi-Fi / HTTP
                        |
                        v
                 AI BACKEND (PC)
        +--------------------------------+
        |          FastAPI               |
        |                                |
        |  +--------------------------+  |
        |  | RT-DETR-L                |  |
        |  | Main AI Model            |  |
        |  +--------------------------+  |
        |                                |
        |  +--------------------------+  |
        |  | YOLOE-26s-seg-pf          |  |
        |  | Fallback Model           |  |
        |  +--------------------------+  |
        +---------------+----------------+
                        |
              Detection results
                        |
                        v
                 BLYNK IoT DASHBOARD
        +--------------------------------+
        | Distance and obstacle status   |
        | Detection results and summary  |
        | SOS notifications              |
        +--------------------------------+
```

### System Workflow

1.  The VL53L0X sensor measures the distance to nearby obstacles.
2.  The ESP32 activates the vibration motor according to the measured
    distance.
3.  When the capture button is pressed, the OV7670 camera captures an
    image.
4.  The ESP32 sends the image through Wi-Fi to the FastAPI backend.
5.  RT-DETR-L analyzes the image; YOLOE-26s-seg-pf is used as a fallback
    model.
6.  The detection results are returned and displayed through the Blynk
    dashboard.
7.  The SOS button can be used to trigger an emergency notification.
