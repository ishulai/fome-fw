# Traction control data flow

## Sensor time

Sensor::getLastUpdate returns a timestamp when the source can provide one. A repeated read does not advance sample time. Test unregistered, invalidated and newly published values separately. Use publication time when computing freshness.

## MK60E5 decoding

Accept standard data frames only. Check payload length before reading wheel speeds (0x0CE), brake state (0x19E), vehicle dynamics (0x1A0) and longitudinal acceleration (0x1A3 and 0x2B3). A wheel marked invalid invalidates any average that needs it. Other valid wheels remain available. Test short, remote and extended frames, sentinels and decoder restart with the CanMk60e5 suites.

## Publication and ownership

CAN VSS dispatch accepts CAN1 only. Independent IMU dispatch has its own validation. Read a single complete snapshot under the same critical section used for publication. Its sequence, source generation, brake and fault counters retain evidence across repeated reads and transient errors. A source reset retires the previous generation.

Verify that a frame on CAN2 changes only the ignored-frame counter. Inject a partially published wheel update, an invalid frame immediately followed by a good one and a source switch between polls. Never combine readings across generations.
