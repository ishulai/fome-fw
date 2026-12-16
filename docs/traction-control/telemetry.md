# Traction control telemetry

## Timing

| Field | Meaning |
|---|---|
| fastPasses | Completed fast passes, wrapping at 16 bits |
| fastMaxUs | Longest completed body in microseconds |
| fastGapUs | Longest measured start interval in microseconds |
| mainStackFree | Untouched stack prefix in bytes when thread fill is enabled |

The maximum time fields saturate at 65,535. The MainLoop requests 2,048 bytes. Treat an unavailable fill scan as unknown. The slow callback measures the thread stack only. Measure interrupt stack depth separately. The TimingAndStackBounds test exercises scan limits, saturation and retention of the maximum.

## Observation and consumption

Use the TC_ prefix for controller channels. fastOverlaps counts rejected concurrent entries. wheelSpeedAge uses 255 for unusable evidence. wheelFrameSequence and otherBusFrames expose the low byte of the frame counts. Check all four wheel-valid bits.

previewValid, shadowReduction and shadowRetard describe the hypothetical result. The Torque_reduction_ channels tcActualReduction and tcActualRetard report consumed percentage and degrees. Check intervening as well because a small command can round to zero. cutRequested indicates a commanded skip in the shared actuator. It does not measure cylinder events. The supported active TC profile rejects spark-cut permission.

The torque reduction channels describe commands. The [spark limit flags and count](ignition.md#interpreting-logs) mark restrictions and rejected schedules. Determine the actual edge against a synchronized reference. A command or a limit flag alone cannot establish delivered retard.
