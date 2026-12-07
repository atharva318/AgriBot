# Field-node firmware

This ESP-IDF application targets the MakerGo ESP32-C6 SuperMini and samples a capacitive soil sensor connected to ADC1 GPIO2. Power the sensor from 3.3 V; do not connect a sensor output that can exceed the ESP32-C6 input voltage.

The node samples every 60 seconds, averages 16 ADC conversions, stores raw readings in a bounded 32-sample NVS outbox, broadcasts pending samples over ESP-NOW channel 1, retries up to three times, and removes a sample only after Rover-A acknowledges its boot ID and sequence. Its station MAC is the node identity. There is no RTC or battery monitor, so packets provide uptime rather than absolute sample time, and no battery voltage is reported. Soil percentage remains unavailable until dry/wet calibration values are provided.

## Build

From `firmware/field_node`, run:

```text
pio run
pio run -t upload
pio device monitor
```

Channel 1 is the development default and must match Rover-A and Rover-B. Select a deployment channel after checking local Wi-Fi interference, then configure every ESP-NOW participant identically.

The current discovery transport uses unencrypted broadcast because Rover-A peer/key provisioning is not yet available. Treat this as development firmware only; encrypted peer provisioning and authenticated acknowledgements are required before field deployment. The Rover-A receiver must implement `agribot_protocol.h`, persist samples before acknowledging, and map each node MAC to its surveyed field coordinates.

The NVS outbox keeps up to 32 unacknowledged readings. If it fills, it drops the oldest sample and reports the drop count in subsequent packets. Measure actual deep-sleep current on the assembled SuperMini; board regulator and indicator-LED current can dominate battery life.
