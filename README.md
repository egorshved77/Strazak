# Strażak

ESP32 firefighting robot prototypes with flame sensing, motor control and a servo turret.

Start with [modular/src](modular/src) to see how drive, pump and turret tasks share state. The earlier versions are separate PlatformIO projects.

| Directory | Focus |
|---|---|
| modular | Dedicated drive and pump tasks, shared state and turret control |
| prototype | Earlier FreeRTOS drive and turret implementation |
| drive-tests | Separate sensor and motor test environments |

## Compile

```sh
pio run -d modular
pio run -d drive-tests -e test_sensors
```

These are experimental builds. Review each variant’s pin assignments before connecting hardware. Keep actuators disconnected during initial checks. Do not rely on this prototype for fire protection.
