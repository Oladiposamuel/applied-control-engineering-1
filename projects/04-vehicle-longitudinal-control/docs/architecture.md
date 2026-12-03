# Signal flow

```mermaid
flowchart LR
    R["Reference (m/s)"] --> C["Controller"]
    G["Prescribed grade (°)"] --> C
    G --> P["Plant force balance"]
    C -->|"request (N)"| A["Actuator"]
    A -->|"delivered traction (N)"| P
    P -->|"raw acceleration (m/s²)"| E["Forward Euler"]
    E -->|"position (m), speed (m/s)"| S["State"]
    S -->|"measured speed (m/s)"| C
    S -->|"speed (m/s)"| A
    S -->|"speed (m/s)"| P
```

Controller and actuator are algebraic. The integrator stores position and velocity. The named discrete python-control system uses the same update and exposes named position, speed, traction and acceleration. The Python CLI generates the browser scenario configuration directly from YAML. Node compares every field against Python traces.
