# 중앙 Pi와 젯슨 USB 연결 검증 결과

2026-12-22 KST · Ubuntu_setting 현장 시험 · feat/a-v3-field-validation 00e1aad 기반

## ROS 2 연결

중앙 Pi의 Docker는 host 네트워크로 동작한다. pi-dual.xml은 중앙의 USB 주소 192.168.55.100과 Wi-Fi 주소 192.168.110.135를 모두 지정하고 기존 Wi-Fi 피어를 유지한다. jetson-usb.xml은 젯슨의 192.168.55.1을 지정한다. 두 파일의 XML 내용을 각 진단 프로세스의 CYCLONEDDS_URI에만 적용했다. Wi-Fi 주소나 USB 주소가 바뀌면 해당 설정을 다시 확인한다.

도메인 42에서 두 장치가 각각 34회 왕복 응답을 받았다. 중앙 Pi와 젯슨 사이의 ROS 2는 USB를 사용했다. Wi-Fi ROS 2 상대와의 통신, 실제 장비 기동 및 재부팅 후 자동 적용은 검증하지 않았다. 중앙 Docker의 기본 경로는 /ws/bearing_ws/src/bearing_logistics/config/network/cyclonedds_live.xml이다. 현재 기본 파일에는 젯슨 USB 주소가 없다.

## 정정 · 무선 장비가 있으면 pi-wifi.xml을 쓴다

pi-dual.xml은 중앙과 젯슨 사이에서만 쓸 수 있다. 실제 중앙에서 이 설정으로 100건을 보냈지만 무선 노트북은 0건을 받았다. 무선 장비가 중앙의 USB 주소로 응답하려 하기 때문이다.

[pi-wifi.xml](pi-wifi.xml)은 무선 주소만 지정한다. 젯슨은 중앙의 무선 주소로 가는 경로를 알아야 한다. 현재 젯슨에는 `default via 192.168.55.100` 경로가 있어 따로 추가하지 않아도 된다. 젯슨에서 `ip route get 192.168.110.135`로 확인하고, USB로 나가지 않을 때만 다음 임시 명령을 쓴다.

```bash
sudo ip route add 192.168.110.135 via 192.168.55.100
```

12월 22일 실물 중앙, 젯슨, 무선 노트북에서 확인했다. 중앙의 `/cell/state`를 젯슨과 노트북이 동시에 받았고 중앙도 두 장치의 메시지를 받았다. 설정은 시험 프로세스에만 적용했고 중앙의 기본 파일은 그대로다. TB3와 MES 노트북은 아직 확인하지 않았다.

## 중앙 Pi의 Modbus 오류와 수정 제안

설치된 PyModbus 3.16.3에서 ModbusClientMixin.write_register() got an unexpected keyword argument 'slave'를 재현했다. 중앙 Pi의 ~/bearing_ws/src/bearing_logistics/bearing_logistics_py/modbus_client.py에서 ModbusTcpConveyorClient._write_cmd와 _read_status 두 곳이 대상이다. 이 버전에서는 write_register와 read_holding_registers 호출에 device_id=self.unit_id를 넘긴다. 이전 버전도 지원한다면 설치 버전의 함수 서명에 맞춰 인자를 선택한다. 쓰기가 실패했을 때 다른 인자로 명령을 재전송하는 방식은 피한다.

시험에서는 client_factory로 루프백 전용 변환 객체를 전달했다. 중앙 파트 B 소스와 설치본은 변경하지 않았다. 소스 수정 시 Docker의 install 경로에 반영된 코드까지 다시 확인해야 한다.

## 실물과 모의 구간

컨베이어 Pi의 ~/conveyor_staging/20261222/conveyor_modbus_server.py와 .venv에서 MockConveyorDriver를 사용했다. 모의 서버 포트는 127.0.0.1의 39842였고 노트북 SSH 중계를 통해 중앙의 127.0.0.1에서만 시험했다. 실제 5020 포트로는 TCP 연결 여부만 확인했다. GPIO에 접근하지 않았다.

도메인 96에서 중앙 오케스트레이터가 모의 공급 1회, 젯슨 Innomaker의 새 영상 3장, A1 목표 전달, 모의 완료 및 일시정지까지 수행했다. 608ZZ 양품과 높이 67mm를 가정했다. 공급 응답 1879ms에는 SSH 중계 지연이 포함된다. 실제 베어링 이송과 안착은 미검증이다.

## 남은 점검

- MES 설정 주소 192.168.110.105의 TCP 8000에서 접속 거부. 해당 노트북 주소와 FastAPI의 실행 및 수신 주소를 확인한다. 외부 GMS 호출 성공 여부는 별개다.
- 컨베이어 Pi 192.168.110.141의 TCP 5020은 수신 프로세스가 없었다. 실물 서버 기본 실행은 GPIO 출력 초기화를 포함한다. 현재 시험용 모의 서버는 종료했다.
- USB 시각 동기화는 임시다. 중앙에서 chrony를 다시 시작하거나 보드를 재부팅한 뒤에는 동기화 여부와 50ms 미만을 재확인한다.

상위 폴더의 `evidence`에 usb-wifi-dual42-*.txt, isolated-mock-belt.txt, usb-wifi-belt96-*.txt 및 services-recheck.txt가 있다.

## 장비를 구동하지 않고 다시 점검하기

중앙 Pi의 ROS 컨테이너와 젯슨에 이 폴더를 각각 복사한다. 각 환경에서 ROS 2 Humble과 CycloneDDS가 준비된 상태로 아래 명령을 10초 이내 간격으로 실행한다. 설정은 해당 프로세스에서만 사용한다. 진단 토픽은 `/bearing_link_check/` 아래에만 생성한다. 수신 시각 차이는 통신 지연이 포함된 값이므로 NTP 오차는 젯슨의 `timedatectl timesync-status`로 별도 확인한다.

- 중앙 컨테이너에서 `python3 check_link.py master`
- 젯슨에서 `python3 check_link.py jetson`
- 중앙 컨테이너에서 `python3 check_modbus.py`로 설치 버전의 함수 인자를 확인한다. 레지스터를 읽거나 쓰지 않는다.

12월 22일 시각 설정은 중앙의 chrony에 젯슨 USB IP 한 개만 런타임 허용하고, 젯슨의 `/run/systemd/timesyncd.conf.d/95-bearing-usb-1222.conf`에서 NTP 서버를 `192.168.55.100`으로 지정했다. 재부팅 시 유지되지 않는다. 현장 서비스와 USB 연결이 살아 있는지 먼저 확인한다.
