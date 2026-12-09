# SIoT — Sensing & Internet of Things System

Main repository for the SIoT project, containing the embedded sensor firmware, MQTT broker configuration, data logging/analysis scripts, hardware documentation, and system architecture.

For the mobile Bluetooth-to-MQTT gateway app used to bridge edge devices to the cloud, see the companion repository: [ble_mqtt_relay](https://github.com/YOUR_USERNAME/ble_mqtt_relay).

## End-to-End Architecture

[Edge Sensor Node (Firmware in /firmware)] <-- BLE --> [ble_mqtt_relay (Flutter App)] <-- MQTT --> [MQTT Broker] ---> [Backend / Analytics]

## Repository Structure

SIoT/
├── firmware/           # Microcontroller code (e.g., ESP32 / Arduino / nRF BLE peripheral firmware)
├── broker/             # MQTT broker config files (e.g., mosquitto.conf, Docker Compose)
├── backend_analysis/   # Python scripts / Jupyter notebooks for data ingestion, storage, and plotting
├── hardware/           # Wiring diagrams, schematics, BOM, or CAD/enclosure files
└── docs/               # System architecture notes, protocol specs, and test logs

## Components & Prerequisites

To recreate the full SIoT pipeline from scratch:

### 1. Edge Hardware & Firmware (/firmware)
- Microcontroller & Sensors
- Toolchain: Arduino IDE
- Setup: Flash the firmware in /firmware onto the microcontroller. Ensure the advertised BLE Service and Characteristic UUIDs match those configured in ble_mqtt_relay.

### 2. Mobile Gateway (ble_mqtt_relay)
- Repository: https://github.com/YOUR_USERNAME/ble_mqtt_relay
- Role: Connects to the edge node via BLE and forwards telemetry packets to the MQTT broker over Wi-Fi/cellular.

### 3. MQTT Broker (/broker)
- Broker Software: Adafruit IO
- Topics Used:
  - TwinBtoA
  - TwinAtoB

### 4. Data Processing & Visualization (/backend_analysis)
- Environment: Python [3.10+]
- Key Libraries: [e.g., paho-mqtt, pandas, numpy, matplotlib, scipy]
- Setup:
  pip install -r requirements.txt
  python backend_analysis/subscriber.py

## Quickstart: Recreating the Full System

1. Start the MQTT Broker: Launch your local Mosquitto instance (using the config in /broker) or verify credentials for your cloud broker.
2. Power on the Sensor Node: Flash and power the microcontroller in /firmware; confirm it is advertising over BLE.
3. Launch the Mobile Relay: Run the [ble_mqtt_relay](https://github.com/YOUR_USERNAME/ble_mqtt_relay) Flutter app on a physical smartphone, connect to the BLE node, and confirm MQTT connection status.
4. Verify Data Flow: Run the subscriber/logging script in /backend_analysis (or subscribe via MQTT Explorer) to verify live sensor readings are arriving on siot/sensors/telemetry.
