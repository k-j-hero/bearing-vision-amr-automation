# 팀원 소암 프로그램의 자세를 Gazebo로 보내기

`so101_run_pocket.py`와 `e2e_conv_vision_so101.py`는 이동 중에 관절 6개를 약 0.1초마다 읽는다. 그 값을 중앙 RPi로 한 번 더 보낸다. 서보에 추가로 묻거나 쓰지 않는다.

1. 젯슨: `so101_pose_out.py`를 `~/so101_staging/20261222/`에 둔다.
2. 젯슨: `so101_jog_teach.py`를 두 군데 고친다. 두 프로그램이 모두 이 파일의 `STSBus`를 쓴다.

   ```python
   # 파일 위쪽 import 줄들 다음
   from so101_pose_out import pose_out

   # class STSBus 안의 read_pos를 이렇게 바꾼다
   def read_pos(self, sid: int) -> int | None:
       b = self.read_reg(sid, ADDR_PRESENT_POS, 2)
       tick = struct.unpack("<H", b)[0] if b else None
       pose_out.add(sid, tick)
       return tick
   ```
3. 중앙: `~/part-a-20261222-relay/`에 [joint_relay.py](../../../bearing_workcell/joint_relay.py)와 `start.sh`를 두고 `start.sh`를 실행한다. 2026-12-22 17:47에 설치했다. **중앙이나 도커를 다시 시작하면 꺼지므로 다시 실행한다.** 끄는 명령은 `start.sh` 안에 적혀 있다.

멈춰 있는 동안에는 관절을 읽지 않으므로 Gazebo의 소암 표시등이 꺼지고 마지막 자세가 남는다. 되돌리려면 2번의 두 군데를 원래대로 바꾼다.
