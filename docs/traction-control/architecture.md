# Traction control data flow

## Sensor time

Sensor::getLastUpdate returns a timestamp when the source can provide one. A repeated read does not advance sample time. Test unregistered, invalidated and newly published values separately. Use publication time when computing freshness.

## MK60E5 decoding

Accept standard data frames only. Check payload length before reading wheel speeds (0x0CE), brake state (0x19E), vehicle dynamics (0x1A0) and longitudinal acceleration (0x1A3 and 0x2B3). A wheel marked invalid invalidates any average that needs it. Other valid wheels remain available. Test short, remote and extended frames, sentinels and decoder restart with the CanMk60e5 suites.
