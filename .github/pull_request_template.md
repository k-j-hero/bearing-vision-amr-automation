## 1. 작업 요약
- **담당 파트**: [ ] 파트 A (임나경 — `bearing_workcell`) / [ ] 파트 B (강주호 — `bearing_logistics`, `mes_app`) / [ ] 공용 합의 변경
- **관련 Gate / 마일스톤**: (예: Gate 1 / Gate 2 / Gate 3 / Gate 4)
- **변경 내용 요약** (1~3줄):
  - 

---

## 2. 변경 근거 및 영향 범위
- **무엇을 왜 수정했는가?** (발생한 `fail_code`, 버그, 설계 근거 등):
  - 
- **공용 영역(`bearing_interfaces`, `bearing_description`, `config.yaml`, `AGENTS.md`) 수정 여부**:
  - [ ] 수정 없음
  - [ ] 수정 있음 *(사전 합의 완료 및 아래 변경점 명시)*:

---

## 3. 리뷰 전 필수 체크리스트 (`AGENTS.md` 준수)
- [ ] **소유권 경계 준수**: `git diff --stat` 확인 완료 — 상대방 패키지를 임의로 수정하지 않음
- [ ] **인터페이스·로그 스키마 일치**: `docs/03_인터페이스_및_로그스키마.md` (Service/Action, `runs.csv` 15컬럼, `fail_code` 6종) 준수
- [ ] **환경·안전 규약 준수**: Gazebo Classic 11 API(`gazebo_ros`)만 사용, 단위(Meter/Radian vs ms/mm/deg) 준수, 타임아웃(`COM_TIMEOUT`) 적용
- [ ] **임시·비밀 파일 미포함**: `build/`, `install/`, `log/`, `__pycache__/`, `logs/dev/`, `.env`, `pgdata/`, `*.dump`, `*.sqlite*`, `node_modules/`, `dist/` 등 `.gitignore` 대상 미포함
- [ ] **추적 기록 갱신**: 의미 있는 설계 변경·버그 해결·실험 결과는 `docs/logs/DECISION_LOG.md` 또는 `docs/logs/EXPERIMENT_WORKLOG.md`에 Append 완료 *(해당 시)*

---

## 4. 검증 결과
- **실행/빌드 확인**: (예: `colcon build --packages-select ...` 성공 / Gazebo 1사이클 통과 / `pr_guard` 초록불)
  - 
