#!/usr/bin/env bash
# Download the canonical IEEE-123 node test feeder (OpenDSS) used as ground truth.
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd)/data"
B="https://raw.githubusercontent.com/dss-extensions/electricdss-tst/master/Version8/Distrib/IEEETestCases"
mkdir -p "$DIR/123Bus"
for f in IEEE123Master.dss IEEELineCodes.DSS IEEE123Regulators.DSS IEEE123Loads.DSS Run_IEEE123Bus.DSS; do
  curl -fsSL -o "$DIR/123Bus/$f" "$B/123Bus/$f"
done
curl -fsSL -o "$DIR/IEEELineCodes.DSS" "$B/IEEELineCodes.DSS"   # shared, referenced via ../
echo "IEEE-123 OpenDSS model downloaded to $DIR/123Bus"
