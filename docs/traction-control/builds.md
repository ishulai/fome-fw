# Reproducing the Proteus F7 offline build

Start with the reviewed integration commit in a clean checkout. Record the commit, host, compiler and Java versions, generator hashes and the exact build name. Use the pinned submodules. A different build name can change the signature and binary.

~~~sh
git rev-parse HEAD
git submodule update --init --recursive
git submodule status --recursive
export FOME_BUILD_NAME=tc_offline_proteus_f7
export EXTRA_PARAMS="-DEFI_EMBED_INI_MSD=FALSE -DEFI_TC_SHADOW_ONLY=FALSE -DEFI_PRESERVE_RESIDENT_BOOT=TRUE -DEFI_WIDEBAND_LEGACY_STATUS_CAN2=TRUE"
bash misc/jenkins/compile_other_versions/compile.sh config/boards/proteus proteus_f7
(cd firmware && bash check_illegal_conversion.sh)
shasum -a 256 firmware/deliver/temp/main_firmware.bin firmware/tunerstudio/generated/fome_proteus_f7.ini
~~~

The reference board build uses the pinned GNU Arm 11.3 toolchain. Prefer an x86-64 Linux build host for the bundled image tools. The supplied hex2dfu executable is a Linux binary. Native macOS comparisons require a compatible packer. Check the image length at offset 32, the CRC32 at offset 28 over the bytes before and after that word, the vector base and the application size. Preserve the original output before comparing timestamps. A tuple of matching filenames is insufficient.

The switches above select an external INI, an active-capable controller, resident loader preservation and the legacy CAN2 status format. They do not establish a saved operating mode. For a compile-time observation build set EFI_TC_SHADOW_ONLY to TRUE and use a distinct build name. Keep the matching INI separate for each build. A combined image includes bootloader material even with resident loader preservation enabled. These recipes are for offline analysis only.

## Host checks

Use a clean build directory for each target or clean the previous target and its precompiled header before switching. Use the project Java generation rules, or supply a matching prebuilt generator through JAVA_TOOLS. A typical native test run from the repository root is

~~~sh
(
  cd unit_tests
  make -j12 SANITIZE=no SHORT_BOARD_NAME=proteus_f7 BOARD_DIR="$PWD/../firmware/config/boards/proteus"
  ./build/fome_test --gtest_output=xml:build/host.xml
)
~~~

For a Linux simulator smoke test, build with make -j12 from simulator and run ./build/fome_simulator 10 there. The simulator and tests write local outputs. Keep any changes to generated fixtures out of the source series. Record passed, skipped and disabled tests separately. See [validation](validation.md) for focused checks.
