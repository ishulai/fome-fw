# Ignition timing and dwell

The scheduler acts on the latest available cylinder command and knock retard. A traction request can change that command only while the associated permission remains valid. The fast callback publishes the unrounded traction contribution together with the combined timing and authority generation. A revoked session no longer contributes timing, even between fast callbacks. A traction request also expires at its own deadline. Knock response uses the timing without the traction contribution. Independent torque limits stay in the calculation.

## Planning a spark

The prepared charge angle identifies a cylinder passage. A live command can require an earlier opportunity. At each accepted tooth the scheduler checks the possible start window using the timing limits, commanded dwell and current speed. When a later start belongs on a future tooth, the slot waits without energizing an output. Each subsequent tooth supplies a new position, speed and command. A change between the scheduling tooth and the charge callback can still move the start.

Withdrawal of retard can move the desired start behind the crank between teeth. If the preceding tooth saw a future start on this same passage, the scheduler can start immediately at the new tooth. At 1,000 RPM and 3 ms dwell, returning from 10° to 25° before a 480° TDC moves the target from 470° to 455° and the nominal start from 452° to 437°. A return observed at 438° still leaves 2.83 ms, enough for an on-time release. A return at 444° leaves only 1.83 ms, so the 2.4 ms minimum delays release. Recovery requires consecutive permitted observations. Lost phase, discontinuous teeth, reinitialization or an intervening disabled interval at a tooth clears that history. An intentional skip still consumes the passage.

A prepared start that provides 80% to 100% of current nominal dwell retains its original timestamp. Otherwise the scheduler aims to start one live dwell before the new target. If that point has passed, it can start at the earliest available time. Under ordinary conditions the release waits for at least 80% of live dwell. A target already behind the crank is handled as late on this passage. It cannot wrap into a request for another full cycle.

The primary logical HIGH consumes the firing opportunity on all assigned outputs. A deliberate skip also consumes it. An idle timer slot alone cannot authorize a second primary spark. Shared outputs are compared at the same mechanical TDC across a 360° cam correction. A newly resolved cam phase retires pending starts and preserves the release of an energized coil. Intentional multispark and trailing pulses have separate scheduling rules.

If a request for longer dwell arrives too late to meet its 80% minimum, the scheduler can retain the previous shorter nominal for this one pulse. This requires enough lead for the shorter minimum. The start can still move later to keep the release within the shorter 1.5 times cutoff. The short-lead notice identifies this possible energy shortfall. The next preparation uses the current request. If neither minimum is reachable on time, the current minimum delays the edge subject to its cutoff. Verify energy and timing under voltage and dwell transitions on the bench.

## After charge starts

Before asserting HIGH the scheduler must own all outputs and arm a separate cutoff at planned start plus 1.5 times the accepted dwell. It rechecks ownership, the deadline, ignition permission and the flash interlock after timer insertion, which can run other callbacks. A rejected cutoff leaves the outputs LOW.

The normal release can move when the command changes. The cutoff cannot move. A replacement normal release invalidates its predecessor's callback token while retaining the original cutoff token. A late change toward more retard can use the remaining budget. A late advance cannot recover time already spent. If the commanded edge and the minimum dwell conflict, the minimum delays the edge. If the cutoff conflicts with either, the cutoff wins. A failed normal timer insertion before HIGH cancels the pending start. Once HIGH the cutoff remains responsible for release if the normal path fails.

For example, at 1,000 RPM the crank turns 6° per millisecond. With 3 ms dwell a 15° retard already known before charge can move the start 2.5 ms later. After HIGH, only 1.5 ms of additional dwell remains beyond the nominal release, enough for 9° at constant speed. A late combined request cannot guarantee even 10° of knock retard in that case. Independent protection takes priority in the command, but physical timing authority remains finite.

Decoder errors cancel unstarted pulses before attempting any timer insertion. Existing absolute releases remain armed. A queued release can use the last accepted speed and tooth position if its projection is still future and within budget. Otherwise the cutoff remains armed. A subsequent speed change without a valid tooth is unobservable. First assignment of an output cancels pending work for it and preserves the release of already energized companions. Forced stop, watchdog or physical output removal can discharge an energized coil early.

## Interpreting logs

The existing torque reduction and traction fields report commands consumed upstream of the spark scheduler. Per-cylinder timing reports the most recently calculated clamped command. None of these fields measure the output transition, coil current or torque reduction. Compare independent edge captures against the commanded angle and accepted crank reference.

Two output channels use former alignment bytes. `Torque_reduction_sparkLimitFlags` accumulates the following bit values until reset. `Torque_reduction_sparkLimitCount` reports the low byte of the number of notices. One pulse may raise multiple notices, including repeated observations of a clamp.

| Value | Meaning |
|---|---|
| 1 | Configured timing clamp |
| 2 | Insufficient lead for the requested minimum, including a retained shorter dwell |
| 4 | Release deferred for minimum dwell |
| 8 | Independent cutoff fired |
| 16 | Timing change observed during charge |
| 32 | Rejected schedule or invalid planning input |
| 64 | Phase loss or forced removal during an ignition event |
| 128 | Independent timing target may be compromised |

A flag indicates the scheduling condition. It does not assign delivered retard to traction control or prove a particular angular error. The counter wraps after 256 notices. Collect the output transitions directly when measuring shortfalls.

## Verification boundary

Timer dispatch still depends on a functioning clock, queue, interrupt service and output driver. The 1.5 multiplier is an inherited software guard. Electrical limits require coil-specific current and temperature measurements. Verify timing against the crank reference, interrupt latency under load, stack margins, shared outputs, clock rollover and off-state behavior on an instrumented bench before any engine use. Offline tests cannot authorize an engine restart.

## Output reassignment

A pending ignition command cannot follow an output to a different pad, including its first physical assignment. Registration rechecks this under the pin lock. Attaching an unused member of a pair must preserve the scheduled release of a charged companion and cancel any unstarted extra pulse. Removing a live output can force an early release. Keep all outputs idle before changing assignments.
