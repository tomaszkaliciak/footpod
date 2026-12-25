# footpod

Foot pod running sensor on the Seeed XIAO nRF54LM20A Sense with an LSM6DSL IMU, running Zephyr RTOS.
It reads IMU data, detects steps using ZUPT (zero-velocity update), and estimates step length, speed, cadence, and distance.
Data is sent to a watch over Bluetooth using the standard Foot Pod profile (0x1814, RSC Measurement).
