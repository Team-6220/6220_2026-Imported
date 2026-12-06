#!/usr/bin/env bash
set -e
mkdir -p ~/dashboards && cd ~/dashboards

# AdvantageScope 2027 (beta)(Linux x64 .deb)
AS=v27.0.0-beta-1
curl -fL -o as.deb \
  "https://github.com/Mechanical-Advantage/AdvantageScope/releases/download/$AS/advantagescope-linux-x64-$AS.deb"
sudo apt-get update
sudo apt-get install -y ./as.deb libgtk-3-0

# Elastic 2027 alpha(Linux bundle, matched by pattern)
EL=v2027.0.0-alpha10
gh release download "$EL" -R Gold872/elastic_dashboard -p '*inux*' --clobber
for f in *inux*.zip; do [ -f "$f" ] && unzip -o -q "$f" -d elastic; done
for f in *inux*.tar.gz; do [ -f "$f" ] && mkdir -p elastic && tar xzf "$f" -C elastic; done
echo "Finished!!! Run: advantagescope --no-sandbox &   and the Elastic binary under ~/dashboards/elastic"
