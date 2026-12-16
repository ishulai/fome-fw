# Hardware compatibility

## Cortex-M7 exception table

BusFault shares the HardFault entry point. Check the linked vector table against the ELF symbols. On Proteus F7, all 122 handler slots must carry the Thumb bit. BusFault and HardFault must point to the same handler after masking bit zero.

## Resident bootloader

EFI_PRESERVE_RESIDENT_BOOT defaults to FALSE. TRUE suppresses automatic replacement, boot-address programming and the startup brownout write in the application. It leaves the OpenBLT layout and handoff intact. The separately installed bootloader has its own behavior.

For the preserving profile, check the linked image for reachable sector-zero and option-byte writers. Compare the application boundaries with the loader layout and verify that configuration writes stay inside their assigned regions. This check does not establish physical power-loss recovery.

A preserving build keeps the saved `byFirmwareVersion` field when loading a valid internal flash record, including recovery from one valid copy. This prevents a new build date alone from changing the tune CRC. Default recovery still stamps the current version. Use the live `firmwareVersion` channel or console version query to identify the running build.

## Legacy internal wideband

With EFI_WIDEBAND_LEGACY_STATUS_CAN2 enabled and the internal wideband selected, expect one extended 0x0EF50000 status message on CAN2 every 50 ms and none on CAN1. Check DLC 2, battery voltage in tenths of a volt and the heater-enable bit. The receiver keeps its startup pump gain. The default three-byte path includes gain. Linked code inspection cannot confirm physical CAN delivery or heater operation.

## TunerStudio initialization

Enter throttle, pedal and ETB endpoints manually. The template omits automatic calibration transfers and dependent controls that could overwrite endpoints during project initialization.

Test with an isolated controller mock. Start with a blank project, repeat with matching settings, then select controller settings in a deliberate conflict. Verify unchanged endpoint bytes and no unsolicited write or burn. Project-to-controller synchronization can issue a burn automatically. Check the resulting controller data even if the desktop Difference Report throws an exception.

## Flash writes and ignition

When the board stalls during internal storage, the application admits a configuration write only when rotation has stopped, no direct self-stimulation is active, no ignition work remains, coil outputs are low and no spark bench job is reserved. Deferred burns that cannot start retry with the original page revision. Motion detected at a later erase check aborts that write and preserves the remaining copy. Verify the stored settings before requesting a new burn. A new edit supersedes the pending burn. A refused direct write or preset issues a warning and retires TC authority. It leaves both saved copies unchanged, so the previous saved choice can qualify on restart.

The scheduler and flash writer use the same short lock for admission. An admitted write prevents new ignition starts through completion, without holding the scheduler lock across flash operations. A spark bench pair reserves the pin through its release after charging, even on cancellation. Motion or cancellation before the bench start prevents charging. Changing an ignition assignment aborts subsequent bench pulses. A pin being detached is driven LOW first, even if this ends its pulse early. A different energized pin retains its scheduled release. Wait for the bench sequence to end before changing pin assignments. A bench request and a pending burn cannot block normal ignition while waiting.

Software admission cannot prevent an external starter from turning during an erase. Do not crank or initiate stimulation during a save. Verify flash latency, event service and actual pin levels on isolated hardware before relying on this behavior.
