# Hardware compatibility

## Cortex-M7 exception table

BusFault shares the HardFault entry point. Check the linked vector table against the ELF symbols. On Proteus F7, all 122 handler slots must carry the Thumb bit. BusFault and HardFault must point to the same handler after masking bit zero.

## Resident bootloader

EFI_PRESERVE_RESIDENT_BOOT defaults to FALSE. TRUE suppresses automatic replacement, boot-address programming and the startup brownout write in the application. It leaves the OpenBLT layout and handoff intact. The separately installed bootloader has its own behavior.

For the preserving profile, check the linked image for reachable sector-zero and option-byte writers. Compare the application boundaries with the loader layout and verify that configuration writes stay inside their assigned regions. This check does not establish physical power-loss recovery.
