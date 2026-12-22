#!/bin/bash
# Wait for one configured network interface to receive an IPv4 address.
set -eu

for _ in $(seq 1 150); do
    if ip -o -4 addr show up 2>/dev/null | awk '$2 != "lo" { found=1 } END { exit !found }'; then
        exit 0
    fi
    sleep 0.2
done

exit 1
