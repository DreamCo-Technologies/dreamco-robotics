# Operations

## Purpose
Non-actuating grid path planning, collision/path validation, differential-drive kinematics, and wheel-speed safety calculations.

## Local validation
Requires Python 3.11 or newer:

```bash
python -m pip install --no-deps --no-build-isolation .
python -m compileall -q src
python -m unittest discover -s tests -v
```

## Safety boundaries
- All plans are simulation outputs for human review; no ROS adapter, robot connection, actuator command, or physical control is enabled.
- Grid dimensions and path inputs are bounded and validated before search.
- Device/robot state is not inferred from simulation output.
- Hardware adapters require separate authentication, rate limiting, independent safety review and explicit approval.
- CI is validation-only; no deployment, hardware operation, or model training is performed.

## Release checklist
1. Exact-head Python CI and Buddy intake checks pass.
2. Domain owner reviews kinematics and planner bounds.
3. Sandbox-only integration tests pass before any adapter is considered.
4. Any physical-control path requires independent safety certification and explicit approval.
5. The central Dreamcobots registry pins the approved immutable commit SHA.

## Buddy capability manifest
`.dreamco/capability.json` records pure planning and kinematics operations only. It does not certify physical safety or authorize robot actuation.
