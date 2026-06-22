# Dual-Radio Modular Communication Framework

This project provides a robust, failover-capable firmware solution for ESP32-S3 systems using dual radio interfaces. By combining SPI-based SX1278 modules and UART-based RYLR896 modules, the system guarantees high connectivity and network reliability.

## Communication Patterns
* **Simplex (One-Way):** Optimized for low-power sensor telemetry broadcasting.
* **Duplex (Two-Way):** Enables interactive peer-to-peer data exchange with ACK verification.
* **Master-Slave:** A centralized hierarchy managing multiple nodes, featuring a dynamic failover mechanism between radios if one interface becomes unresponsive.

## Key Technical Features
* **Dual-Radio Redundancy:** Automatically switches between SX1278 and RYLR896 radios in the event of signal failure (Failover).
* **Chunked Messaging:** Large data packets are fragmented into chunks for transmission and reassembled at the destination, bypassing hardware-specific payload limits.
* **Command & Control:** Supports live serial commands (`FORCE:SX`, `FORCE:RYLR`, `STATUS`) to monitor and override radio selection in real-time.

## Hardware Configuration
| Feature | SX1278 (SPI) | RYLR896 (UART) |
| :--- | :--- | :--- |
| **Interface** | SPI (GPIO 10-13) | UART (GPIO 17-18) |
| **Protocol** | Custom LoRa | AT Command Set |
| **Failover** | Primary/Secondary | Primary/Secondary |

## Architecture Diagram

## Getting Started
1. **Flash Firmware:** Use `Master_DualRadio.ino` for the controller node and `Slave_DualRadio.ino` for remote nodes.
2. **Serial Monitoring:** Use 115200 baud to issue commands.
3. **Failover Testing:** Use the `FORCE` commands to verify that the system gracefully handles radio switching when one module is disconnected or silenced.
