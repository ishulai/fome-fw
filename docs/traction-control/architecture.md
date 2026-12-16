# Traction control data flow

## Sensor time

Sensor::getLastUpdate returns a timestamp when the source can provide one. A repeated read does not advance sample time. Test unregistered, invalidated and newly published values separately. Use publication time when computing freshness.
