# dreamco-robotics

ROS 2, robot operating systems, motion planning, navigation, perception, and robotics simulation for the DreamCo engineering network.

## Working vertical slice

This repository contains a deterministic grid-based A* planning core, collision/path validation, and an HMAC-authenticated Buddy mission envelope. The planner returns reviewable paths only; it does not connect to ROS 2, hardware, actuators, vehicles, or physical robots.

## Safety boundary

- All path plans require human review before any external controller can consume them.
- Invalid endpoints, blocked paths, and malformed grids fail closed.
- No physical actuation or live robot control is implemented by this package.
- Hardware adapters must be separate, authenticated, rate-limited, and independently safety-certified.

## Development

```bash
python -m pip install --no-deps --no-build-isolation .
python -m compileall -q src
python -m unittest discover -s tests -v
```

Buddy mission envelopes use HMAC-SHA256. Supply the key through an approved secret manager; never commit keys or include them in evidence artifacts.
