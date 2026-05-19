# uav-flight-controller-esp32-nrf24-controllerBLE

## Project Status

This project is currently under active development.

The system is based on an ESP32 controller that uses an Xbox gamepad over BLE (Bluetooth Low Energy) to capture real-time input data. These inputs are processed and transmitted via an nRF24L01 module for low-latency wireless communication.

The main goal of this project is to implement an efficient and stable remote control system capable of transmitting full gamepad state data (analog sticks, triggers, and digital buttons) to a remote receiver node.

## System Architecture

The system is structured as follows:

1. Input Layer (BLE Controller)
   - Reads Xbox controller state via BLE connection.
   - Captures analog axes and digital button states.

2. Processing Layer (ESP32)
   - Normalizes input values.
   - Packs data into structured payloads (`controlPak`).
   - Manages controller connection state.

3. Transmission Layer (nRF24L01)
   - Sends structured packets using RF24 protocol.
   - Implements bidirectional communication with acknowledgment-based response.
   - Basic timeout and packet loss handling.

4. Receiver Node
   - Receives control data packets.
   - Sends back telemetry data (`displayPak`) to the transmitter.

## Telemetry and Testing

The system includes a basic performance monitoring mechanism that evaluates:

- Transmission success rate
- Packet timeout / failure rate
- Approximate communication cycle latency
- Returned telemetry data from the receiver node

These values are periodically printed for debugging and performance analysis during testing.

## External Dependencies

This project relies on external libraries not developed within this repository:

- BLE Gamepad / BLE Controller library (for ESP32 BLE input handling)
- RF24 library for nRF24L01 wireless communication

Each dependency may be subject to its own license (MIT, Apache 2.0, or GPL depending on the specific version used). It is recommended to review the original repositories before any commercial use or redistribution.

## Current Status

- Functional in basic testing environments
- Ongoing optimization of BLE connection stability
- Planned improvements in packet loss handling and communication robustness

## Note

This is an experimental and educational project focused on embedded systems, wireless communication, and real-time control applications.
