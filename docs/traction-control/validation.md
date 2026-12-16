# Regression checks

## Ignition scheduling safety limitation

**V3.1 is an experimental source milestone for offline evaluation only. Do not flash this revision or run an engine with it.** The tagged source predates this notice. The same limitation applies to the integration branch until a correction has been verified. Changing traction control mode does not correct the ignition scheduler.

The scheduler can retain a previously planned coil charge time while recalculating the spark time. If both events fall within the same trigger tooth, the new release deadline can precede the pending charge. The release runs first and the charge can still run afterward. On this path the queued-event backup does not cover the late charge. The coil may remain energized beyond its intended dwell.

An offline replay reproduced this ordering. A reported dwell ratio can include elapsed time from an earlier event. It cannot establish the duration of coil current or prove that damage occurred. Neither the offline traction control tests nor a successful firmware build establish ignition safety.

### Outstanding validation

- Verify a scheduling correction with the actual scheduler. Every accepted charge must have a bounded release on the correct physical output. An early release, cancellation or stale callback must never leave a later charge pending.
- On an isolated, instrumented bench, measure output edges and current with a protected test load. Check cranking and speed transitions, timing recalculation, coincident deadlines, loss and recovery of synchronization, ignition cuts, shared outputs and backup timeouts. Confirm the maximum on-time and the safe output state after each case.
- Verify target timing and stack headroom under load, sensor freshness, CAN and wideband behavior, and configuration persistence and recovery after interrupted writes. Independently review the calibration and qualify traction control inhibition, requalification and actual intervention before any vehicle trials.

The V3.2 development branch adds a [scheduling correction](ignition.md). Run IgnitionOrder, IgnitionStroke, IgnitionFaultOrder, IgnitionDispatch, IgnitionRetirement, IgnitionCamShift, FlashInterlock, TcCachedTiming and TcIgnitionAuthority. Check both members of every pair, count all transitions through the next passage and verify cutoff ownership after a late retarget. Compare the independent knock request before and after session retirement. Include a stalled write request during an armed charge. Physical qualification remains open.

## Air and torque inputs

Run the throttle model and airmass dispatcher suites. Exercise nonfinite values, negative inputs, valid zero and recovery to normal flow. Invalid demand must park the dispatcher and reset its trim.

Compare fuel pulse widths with the same valid cylinder mass and with a missing or nonfinite load. Keep the invalid-sample flag separate from delivered fuel. Check saturation at 6553.5 kg/h in the source channel and 655.35 kg/h on verbose CAN.

## Retard calibration

Use the TorqueReduction tests. A zero request must return zero even with a positive first cell. Require increasing request bins and nondecreasing retard values. Exercise a plateau and an invalid live edit. A new request is required after rejection.

## Timing and interrupted callbacks

Run TcFaults, TcStabilize, TcFinal, TcFinal2, TcFinal3, TcAdjudicated, TcContract, TcCanBus, TcShadow and TcActive. The fixtures build synthetic CAN frames and advance the host clock. Exercise both production and consumption orders, overwrite a fault with a fresh frame, pause callbacks through the deadline and change sources while a request is pending.

Require no consumed deficit increase on fault, zero at expiry and no release credit in a new generation. Vary gross demand during the fault. Check that an independent limit cannot mask a traction request and later expose it again. Compare fuel, throttle, timing and boost in passive states, including a positive hypothetical request.

## Operating modes

Run TcV3, TcV31 and TcPersistence with the active-capable host profile. Check startup, invalid calibration, unburned edits, superseded saves, an apply without persistence and a save without application. Verify revocation at consumption and independent requalification of wheels and brake. On the target, distinguish an acknowledged Burn from successful storage. Use isolated offline fixtures for interrupted-copy and fallback tests. Verify both write orders of mode changes, ordinary edits, corruption, failed readback and storage replacement during a save. Check the recovered engine settings, effective mode, storage diagnostic and actuator under sustained slip after each restart.

## Comparing results

Pair each [build](builds.md) with its own INI. Compare the generated page structure, live channel order, logging fields, record version and page length. The working page spans 28,304 bytes. The operating mode occupies byte 28,298. Check the selected and effective modes separately and compare the intervention flag with the command at actuator consumption.

Use synthetic inputs. Retain raw measurements and any controller-specific evidence separately. Host tests and static stack estimates do not qualify target scheduling, stack headroom under load, wiring, flash behavior under power loss or vehicle dynamics. Offline acceptance does not authorize installation.
