#!/usr/bin/env bash
# Ubuntu installations for osrf/ros:noetic-desktop-full (Focal)
set -euo pipefail
sed -i 's|http://archive.ubuntu.com|https://archive.ubuntu.com|g;s|http://security.ubuntu.com|https://security.ubuntu.com|g' /etc/apt/sources.list
apt-get -o Dir::Etc::sourceparts=- update
DEBIAN_FRONTEND=noninteractive apt-get -o Dir::Etc::sourceparts=- install -y --no-install-recommends clang-10 libfmt-dev ninja-build git python3-scipy
