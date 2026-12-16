# Traction control in TunerStudio

> [!WARNING]
> **Offline evaluation only.** Shadow and Disabled modes do not protect against the [ignition scheduling limitation](docs/traction-control/validation.md#ignition-scheduling-safety-limitation). Do not use this build to run an engine.

Open **Torque model > Traction control > Operating mode**. Use the INI built with this firmware. The previous **Enable** checkbox is ignored.

| Selected mode | Behavior after Burn and on each restart |
| --- | --- |
| **Shadow** (0) | Show the hypothetical response to slip. TC contributes no ignition retard. |
| **Disabled** (1) | Stop the observer and intervention. Discard pending TC requests. |
| **Active** (2) | Automatically qualify the controller. TC can retard ignition once conditions permit. |

**Importing an Active tune can enable intervention.** The mode travels with the tune. There is no second confirmation, stationary interlock or per-start command. A partial import or an older tune missing the field can leave the current selection intact. Previously unused bytes on other controllers are not guaranteed to be zero. Check the selection before applying any calibration. Use Shadow for observation.

A controller page write invalidates pending TC retard at the next use, including during fault recovery. A page write also suspends Active until a verified save or a reload from two identical valid tune copies. Choosing Shadow or Disabled stops intervention immediately at the next use. Changing back to Active requires a save even if Active was saved previously. A console setting change, applying the configuration and the Burn acknowledgment cannot complete that save.

**TunerStudio can burn automatically.** Sending project settings with Active can write the selection and immediately request Burn. A partial import without this field can retain and save a pending Active choice. Check the controller and project selections before synchronizing. A deferred burn superseded by a newer page edit needs another Burn. Verify successful completion and the effective mode. Unburned changes can be lost at restart.

**Unverified tune copies** means the controller lacks two matching, valid records. It can recover engine settings from one good copy. A recovered Active selection operates in Shadow. Disabled remains Disabled. Verify the entire recovered tune and desired selection before requesting another Burn. Hardware with only one copy cannot qualify Active.

If a burn fails, keep the engine off and verify both records before restarting. A deactivation that never reached flash can leave two identical old Active copies. Both new copies can also be complete before a late error or power loss. A matching saved Active selection qualifies again automatically, including after an ordinary tuning change. If a change requires a power cycle, TC stays inhibited until the configuration can be applied. A new qualifying interval starts from zero, even if the observer already shows a large request.

## What the indicators mean

The dropdown is the requested mode. The live panel shows the controller's effective mode and whether the ignition calculation requested TC retard. **Active** can include waiting for sensors, braking, protection or recovery. **Tracking slip** means a new reduction is possible. **TC retard requested** reflects the last ignition calculation, including amounts too small to display on a rounded gauge.

| Channel | Interpretation |
| --- | --- |
| TC_selectedMode / TC_effectiveMode | Controller selection and running mode, using the codes above. Invalid mode bytes force Disabled. |
| TC_grantResult | Compatibility channel for status. 0 inactive, 1 waiting for wheel and brake data, 2 active controller running, 3 startup or outstanding edit, 4 fault lockout, 5 invalid or unsupported configuration, 6 shadow-only firmware, 7 unverified tune copies. |
| TC_activeState | 0 off, 1 monitoring, 2 intervening, 3 recovering, 4 fault release, 5 inhibited, 6 qualifying. |
| TC_activeReason | 0 no specific fault, 1 brake, 2 invalid wheel, 3 stale wheel, 4 missing wheel, 5 malformed frame, 6 timing, 7 gear lost, 8 shift, 9 invalid demand, 10 protection, 11 repeated faults, 12 low speed, 13 brake unknown, 14 clutch, 15 implausible speeds, 16 out of range, 17 invalid curve. |
| TC_previewValid / TC_shadowReduction / TC_shadowRetard | Validity, percentage and degrees for the hypothetical response. TC_tcState and TC_tcReason describe the observer. |
| TC_intervening / Torque_reduction_tcActualReduction / Torque_reduction_tcActualRetard | TC status, percentage and degrees commanded at consumption. Independent engine limits have separate ownership. |

Timing limits can prevent delivery of some or all of a request. See [ignition timing and dwell](docs/traction-control/ignition.md) for the spark limit flags, command timing and what to measure at the output.

## If it fails

This active profile requires rear drive, BMW E8x/E9x MK60E5 wheel and brake data on CAN1, rear-average vehicle speed with unit scaling, no wired brake override, an empty Lua script and valid gearing, slip settings and retard curve. The full torque model and spark suppression must be off. TC has no throttle, fuel, boost or spark-suppression authority. A shadow-only build cannot intervene.

Wheel qualification requires at least five distinct good frames spanning 100 ms in one gear. Released brake evidence must independently span 100 ms. Repeated reads of one sample cannot qualify. A brake or protection veto immediately removes TC. A recoverable wheel fault can only release previously applied reduction, with a 200 ms deadline. Repeated faults can latch TC off. Investigate the cause before clearing the latch through Disabled and Burn or a restart. Shadow alone does not clear the active latch.

This INI omits automatic TPS, pedal and ETB calibration transfers and their buttons. Use the manual fields and verify the synchronized endpoints. Those transfers could overwrite valid values when a blank project initialized. The mode and live indicators never write constants from output channels.

This implementation has offline validation only. Physical driver inputs, controller qualification, timing, stack margins and controlled intervention remain separate work.

## Engineering notes

- [Controller design](docs/traction-control/architecture.md)
- [Telemetry](docs/traction-control/telemetry.md)
- [Compatibility](docs/traction-control/compatibility.md)
- [Building for offline checks](docs/traction-control/builds.md)
- [Validation](docs/traction-control/validation.md)
