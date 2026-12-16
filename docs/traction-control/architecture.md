# Traction control data flow

## Sensor time

Sensor::getLastUpdate returns a timestamp when the source can provide one. A repeated read does not advance sample time. Test unregistered, invalidated and newly published values separately. Use publication time when computing freshness.

## MK60E5 decoding

Accept standard data frames only. Check payload length before reading wheel speeds (0x0CE), brake state (0x19E), vehicle dynamics (0x1A0) and longitudinal acceleration (0x1A3 and 0x2B3). A wheel marked invalid invalidates any average that needs it. Other valid wheels remain available. Test short, remote and extended frames, sentinels and decoder restart with the CanMk60e5 suites.

## Publication and ownership

CAN VSS dispatch accepts CAN1 only. Independent IMU dispatch has its own validation. Read a single complete snapshot under the same critical section used for publication. Its sequence, source generation, brake and fault counters retain evidence across repeated reads and transient errors. A source reset retires the previous generation.

Verify that a frame on CAN2 changes only the ignored-frame counter. Inject a partially published wheel update, an invalid frame immediately followed by a good one and a source switch between polls. Never combine readings across generations.

## Controller and actuator

The observer and intervening controller have separate state. Observation can continue when the actuation path has no authority. A valid generation belongs to one source and one session. The torque producer separates independent limits from the incremental traction request. The ignition consumer checks current inputs, generation, fault evidence and expiry again. A revoked request cannot resume from a released generation.

For a wheel fault, cap the remaining request by the previously consumed fraction, absolute torque deficit and retard. Complete release within 200 ms. Gear loss or a shift requires requalification. A brake, clutch, engine-protection or invalid-demand veto cancels the TC share at use. Independent protection remains in force. Three fault releases within ten seconds can latch the controller off.

Require at least five distinct good wheel frames over 100 ms in one gear. A sample aged 100 ms is stale for TC even while general vehicle speed is still valid. A wheel slower than half the faster undriven wheel at speed fails plausibility. Qualify released brake status over a separate 100 ms interval. A raw switch value cannot replace the combined verdict. Code 3 lacks pressure confirmation.

## Fast callback ownership

MainLoop and trigger callbacks share one nonblocking owner. An overlapping entry revokes authority, marks the current pass interrupted and returns without queuing another pass. Sync loss, decoding errors and source changes invalidate pending authority. Verify first-pass freshness, latency and physical stack margins on the target before relying on the controller.

## Saved authority

The operating mode occupies one previously unused byte. A write invalidates the current generation before mutation, including an identical write. Page revisions bind delayed saves to the page that requested them. Recheck the revision on dispatch. A new edit can cancel an ordinary queued burn too. Apply and save are distinct events.

The first valid record still supplies ordinary engine settings. A valid primary establishes redundant storage only if the separate backup matches the whole container byte for byte, including version, size, payload and CRC. A matching CRC alone is insufficient. Fallback to the backup, default recovery and single-copy storage all inhibit TC. A valid pair supplies saved Active evidence only for an Active selection. Application, profile checks and fresh wheel and brake qualification are still required.

Before erasing either record, retire previous TC authority, including on a retry without an edit. Hold the page lock before the flash lock. Check the revision and read back the new primary before risking the backup. Check both records against the same valid page after writing the backup. Completion cannot grant authority for a superseding revision. Starting storage or loading an unverified pair sets TC_grantResult to 7 until a verified save or load. A superseded completion cannot clear that diagnostic. TC_revokeReason 8 identifies a storage transition.

A restart can only observe persistent bytes. Two old matching records can survive a deferred or aborted write. Two new matching records can outlive a lost acknowledgment or a late driver error. Neither case carries a durable record of a subsequent unsaved operator decision. Treat uncertain saves as potentially Active.
