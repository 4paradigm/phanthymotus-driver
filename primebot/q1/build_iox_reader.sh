#!/bin/sh
# Rebuild the read-only iceoryx subscriber used by joints_dual.py.
#
# Paths match the Q1 device (iceoryx 2.95.4 shipped in /opt/iceoryx). The
# committed binary was produced with exactly this command on a Q1 host; rebuild
# here if the device iceoryx version or toolchain changes, then update the
# SHA-256 below.
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -O2 \
  -I/opt/iceoryx/include/iceoryx/v2.95.4 \
  iox_reader.cpp \
  -L/opt/iceoryx/lib \
  -Wl,--start-group -liceoryx_binding_c -liceoryx_posh -liceoryx_hoofs -liceoryx_platform -Wl,--end-group \
  -lpthread -lrt -o iox_reader
echo "built iox_reader: $(sha256sum iox_reader | cut -d' ' -f1)"
