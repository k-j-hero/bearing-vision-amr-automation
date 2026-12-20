#!/bin/bash
set -euo pipefail
cd "$HOME/part-a-20261212/setup/ros-arm64"
sha256sum --quiet -c SHA256SUMS
echo "Jetson 날짜 보정 완료 · ROS 2 설치용 sudo 인증"
sudo env DEBIAN_FRONTEND=noninteractive apt-get --no-remove --no-download --no-install-recommends -y install ./*.deb 2>&1 | tee ../install.log
echo "ROS 2 설치 완료"
touch ../installed
