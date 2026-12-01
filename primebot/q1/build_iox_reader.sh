#!/bin/sh
# Rebuild the read-only iceoryx subscriber used by joints_dual.py.
#
# Manual rebuild for a Q1 host that already has iceoryx in /opt/iceoryx.
# The image itself compiles its own reader from this source in a builder stage
# against upstream tag v2.95.4, so no binary is committed to Git. Run this only
# when debugging on a device; bump ICEORYX_VERSION in the Dockerfile together
# with any device iceoryx upgrade.
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -O2 \
  -I/opt/iceoryx/include/iceoryx/v2.95.4 \
  iox_reader.cpp \
  -L/opt/iceoryx/lib \
  -Wl,--start-group -liceoryx_binding_c -liceoryx_posh -liceoryx_hoofs -liceoryx_platform -Wl,--end-group \
  -lpthread -lrt -o iox_reader
echo "built iox_reader: $(sha256sum iox_reader | cut -d' ' -f1)"
