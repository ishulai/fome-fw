# Hardware compatibility

## Cortex-M7 exception table

BusFault shares the HardFault entry point. Check the linked vector table against the ELF symbols. On Proteus F7, all 122 handler slots must carry the Thumb bit. BusFault and HardFault must point to the same handler after masking bit zero.

## Resident bootloader

EFI_PRESERVE_RESIDENT_BOOT defaults to FALSE. TRUE suppresses automatic replacement, boot-address programming and the startup brownout write in the application. It leaves the OpenBLT layout and handoff intact. The separately installed bootloader has its own behavior.

For the preserving profile, check the linked image for reachable sector-zero and option-byte writers. Compare the application boundaries with the loader layout and verify that configuration writes stay inside their assigned regions. This check does not establish physical power-loss recovery.

## Legacy internal wideband

With EFI_WIDEBAND_LEGACY_STATUS_CAN2 enabled and the internal wideband selected, expect one extended 0x0EF50000 status message on CAN2 every 50 ms and none on CAN1. Check DLC 2, battery voltage in tenths of a volt and the heater-enable bit. The receiver keeps its startup pump gain. The default three-byte path includes gain. Linked code inspection cannot confirm physical CAN delivery or heater operation.
