# Drishti Payload UAV — Winch Delivery Foundation

## Responsibilities
- Scout UAV: detect a person and estimate a georeferenced target.
- Ground station: validate the target and require explicit operator approval.
- Payload UAV: receive an approved target, navigate to a safe delivery area, and operate a supervised winch.
- Winch controller: enforce local interlocks and stop on unsafe telemetry.

## Added modules
- include/Drishti/payload/types.hpp: shared survivor-target data model.
- target_manager.hpp/.cpp: validates coordinate ranges, confidence, geolocation
  accuracy, timestamp freshness and duplicate IDs. New targets remain pending
  review and cannot be retrieved as delivery targets until approved.
- winch_controller.hpp/.cpp: hardware-independent winch state machine and
  fail-closed interface. No physical GPIO/PWM/serial actuator driver is included.

## Safety boundary
This is a software foundation, not flight- or payload-release-certified code.
A real hardware adapter must be developed and bench-tested for the selected
winch controller, motor driver, encoder, load cell, upper/lower limit switches,
power monitoring and emergency-stop circuit.

The winch must not operate solely because a survivor coordinate arrived.
The delivery system must independently verify operator authorization, approved
target, stable aircraft position, propulsion health, clear delivery area and
communications health. Independent hardware limits and an accessible physical
emergency stop are required.

## Next integration steps
1. Register the source files in the project's actual build target.
2. Add a second MAVSDK System/vehicle manager for the payload UAV.
3. Define a versioned, authenticated target-assignment and acknowledgement
   message between the ground station and payload UAV.
4. Connect approved targets to payload-UAV route planning.
5. Implement a hardware adapter for the selected winch and test it on a bench.
6. Add unit tests and PX4 SITL integration tests before flight testing.

The README describes a CMake build, but a root-level CMakeLists.txt was not
present on the inspected main branch when this module was prepared. The new
source files therefore still need to be registered in the actual build setup.
