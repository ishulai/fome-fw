# Traction control telemetry

## Timing

| Field | Meaning |
|---|---|
| fastPasses | Completed fast passes, wrapping at 16 bits |
| fastMaxUs | Longest completed body in microseconds |
| fastGapUs | Longest measured start interval in microseconds |
| mainStackFree | Untouched stack prefix in bytes when thread fill is enabled |

The maximum time fields saturate at 65,535. The MainLoop requests 2,048 bytes. Treat an unavailable fill scan as unknown. The slow callback measures the thread stack only. Measure interrupt stack depth separately. The TimingAndStackBounds test exercises scan limits, saturation and retention of the maximum.
