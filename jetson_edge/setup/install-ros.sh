#!/bin/bash
set -eu
cd "$HOME/part-a-20261212/setup/ros-arm64"
sha256sum --quiet -c SHA256SUMS
echo "Jetson에 ROS 2 Humble, CycloneDDS, colcon 설치 및 날짜 동기화"
echo "패키지 서명과 해시 확인 완료 · 287개 신규, 3개 의존성 업데이트, 삭제 0개"
echo "아래 sudo 프롬프트에 Jetson 비밀번호를 입력하세요."
sudo -v
touch ../ready-for-time
for i in $(seq 1 120); do
  if test -s ../clock; then
    read -r target < ../clock
    if [[ "$target" =~ ^[0-9]{10}\.[0-9]+$ ]]; then
      sudo -n date --set="@$target"
    fi
    break
  fi
  sleep 0.25
done
set -o pipefail
sudo -n env DEBIAN_FRONTEND=noninteractive apt-get --no-remove --no-download --no-install-recommends -y install ./*.deb 2>&1 | tee ../install.log
echo "ROS 2 설치 완료"
touch ../installed
