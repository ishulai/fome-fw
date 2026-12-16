# Regression checks

## Air and torque inputs

Run the throttle model and airmass dispatcher suites. Exercise nonfinite values, negative inputs, valid zero and recovery to normal flow. Invalid demand must park the dispatcher and reset its trim.

Compare fuel pulse widths with the same valid cylinder mass and with a missing or nonfinite load. Keep the invalid-sample flag separate from delivered fuel. Check saturation at 6553.5 kg/h in the source channel and 655.35 kg/h on verbose CAN.

## Retard calibration

Use the TorqueReduction tests. A zero request must return zero even with a positive first cell. Require increasing request bins and nondecreasing retard values. Exercise a plateau and an invalid live edit. A new request is required after rejection.
