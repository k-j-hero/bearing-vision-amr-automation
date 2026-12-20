#!/bin/bash
set -euo pipefail
cd "$HOME/part-a-20261212/setup"
(cd ros-arm64; sha256sum --quiet -c SHA256SUMS)
echo '로컬 설치 대상 290개 패키지 확인 완료. Jetson sudo 비밀번호를 입력하세요.'
sudo env DEBIAN_FRONTEND=noninteractive apt-get -o DPkg::Lock::Timeout=60 --no-install-recommends --no-remove -y install "$PWD"/deb-local/*.deb 2>&1 | tee install-local.log
test -f /opt/ros/humble/setup.bash
echo "ROS 2 Humble 설치 완료"
touch installed
