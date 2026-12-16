# Hardware compatibility

## Cortex-M7 exception table

BusFault shares the HardFault entry point. Check the linked vector table against the ELF symbols. On Proteus F7, all 122 handler slots must carry the Thumb bit. BusFault and HardFault must point to the same handler after masking bit zero.
