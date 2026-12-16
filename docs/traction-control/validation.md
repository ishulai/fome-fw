# Regression checks

## Air and torque inputs

Run the throttle model and airmass dispatcher suites. Exercise nonfinite values, negative inputs, valid zero and recovery to normal flow. Invalid demand must park the dispatcher and reset its trim.

Compare fuel pulse widths with the same valid cylinder mass and with a missing or nonfinite load. Keep the invalid-sample flag separate from delivered fuel. Check saturation at 6553.5 kg/h in the source channel and 655.35 kg/h on verbose CAN.

## Retard calibration

Use the TorqueReduction tests. A zero request must return zero even with a positive first cell. Require increasing request bins and nondecreasing retard values. Exercise a plateau and an invalid live edit. A new request is required after rejection.

## Timing and interrupted callbacks

Run TcFaults, TcStabilize, TcFinal, TcFinal2, TcFinal3, TcAdjudicated, TcContract, TcCanBus, TcShadow and TcActive. The fixtures build synthetic CAN frames and advance the host clock. Exercise both production and consumption orders, overwrite a fault with a fresh frame, pause callbacks through the deadline and change sources while a request is pending.

Require no consumed deficit increase on fault, zero at expiry and no release credit in a new generation. Vary gross demand during the fault. Check that an independent limit cannot mask a traction request and later expose it again. Compare fuel, throttle, timing and boost in passive states, including a positive hypothetical request.

## Operating modes

Run TcV3 and TcV31 with the active-capable host profile. Check startup, invalid calibration, unburned edits, superseded saves, an apply without persistence and a save without application. Verify revocation at consumption and independent requalification of wheels and brake. On the target, distinguish an acknowledged Burn from successful storage. Use isolated offline fixtures for interrupted-copy and fallback tests.

## Comparing results

Pair each [build](builds.md) with its own INI. Compare the generated page structure, live channel order, logging fields, record version and page length. The working page spans 28,304 bytes. The operating mode occupies byte 28,298. Check the selected and effective modes separately and compare the actual intervention flag with actuator consumption.

Use synthetic inputs. Retain raw measurements and any controller-specific evidence separately. Host tests and static stack estimates do not qualify target scheduling, stack headroom under load, wiring, flash behavior under power loss or vehicle dynamics. Offline acceptance does not authorize installation.
