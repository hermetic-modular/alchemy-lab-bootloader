#!/bin/bash
set -e

# Builds the distributable Alchemy Lab V2 bootloader variants into dist/.
#
#   extdfu — DFU on the front-panel USB-C (Seed2 DFM external USB pins,
#            PB14/PB15). This is the production variant.
#   intdfu — DFU on the Seed2 DFM's onboard micro-USB (PA11/PA12), for
#            bench use. USB-drive firmware loading only works in this
#            variant (the USB host stack needs the external pins).

root_dir=$(pwd)

mkdir -p dist
rm -f dist/*

cd "$root_dir/bootloader"

echo "Building Alchemy Lab V2 external DFU (front USB-C), 2000ms"
make clean
make DSY_DFU_USE_EXT_USB=1 DSY_BOOT_TIMEOUT_MS=2000
cp build/*.bin ../dist/

echo "Building Alchemy Lab V2 internal DFU (onboard micro-USB), 2000ms"
make clean
make DSY_DFU_USE_EXT_USB=0 DSY_BOOT_TIMEOUT_MS=2000
cp build/*.bin ../dist/

cd "$root_dir"
echo "Done."
ls -l dist/
