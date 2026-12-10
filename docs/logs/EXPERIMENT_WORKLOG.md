# 작업 · 트러블슈팅 · 개선 실험 이력 (EXPERIMENT_WORKLOG)

> **목적**: 매일 진행한 작업, 발생한 문제(`fail_code`), **무슨 근거로 무엇을 수정했는지**, 그리고 **수정 전후 정량 지표(Before → After)**를 시간순으로 누적 기록한다.  
> **포트폴리오 활용**: *"문제 해결(Troubleshooting) & 데이터 기반 성능 개선(Baseline vs imp1/imp2)"* 증빙 자료로 직접 활용한다.  
> **작성 원칙**: 사소한 오타 수정은 제외하고, **① 주요 기능 완성 ② 버그/오차 원인 규명 및 수정 ③ 파라미터·기구 변경 ④ 실험 지표 비교**가 발생할 때만 간결하게 추가(Append)한다.

---

## 기록 템플릿

```markdown
### [YYYY-MM-DD] [담당: A/B/공동] 작업 또는 개선 제목
- **태그 / 환경**: `mode=sim|real`, `exp_tag=...`, `jig_ver=...`, `run_id=...` (해당 시)
- **대상 영역**: 패키지 / 파일 / 기구명
- **현상 / 문제 (근거)**: 발생한 `fail_code`, 관찰된 수치 또는 제약 조건
- **조치 / 변경 내용 (이유)**: 무엇을 왜 그렇게 고쳤는지
- **결과 / 지표 변화 (Before → After)**:
  - 예: `place_err_mm`: `2.4mm` → `0.8mm` / `JIG_GRASP_FAIL`: `20%` → `0%`
- **관련 증빙**: 커밋 해시, 로그 파일 경로(`logs/exp/...`), 캡처/차트 경로
```

---

## 2026-12-10

### [2026-12-10] [담당: 공동(A/B)] 프로젝트 체계 수립, R&R·아키텍처·인터페이스·에이전트 협업 규칙 확정
- **태그 / 환경**: `Phase=기획/체계 수립`
- **대상 영역**: `AGENTS.md`, `docs/01~04`, `docs/logs/`
- **현상 / 문제 (근거)**: 2인 16일 초단기 일정에서 다중 로봇(SO-101, Dobot, TurtleBot3)·비전·RPi와 이기종 AI 에이전트(Antigravity, Codex)를 병렬 투입할 때 통합 충돌 및 로그 스키마 불일치 리스크 존재.
- **조치 / 변경 내용 (이유)**:
  - 작업 셀(임나경 A) vs 물류·시스템(강주호 B)으로 도메인 분리 및 RPi 중앙 집중 제어 확정 (`DEC-001`)
  - SO-101(베어링 적재) / Dobot(트레이 핸드오버) 분담 및 6구 2-Slot 교대 적재로 Blocking 제거 (`DEC-002`)
  - ROS 2 Service/Action 혼합, Modbus TCP 유지, `runs.csv` 15컬럼 및 `fail_code` 6종 선고정 (`DEC-003`)
  - 루트 `AGENTS.md` 및 추적 로그(`DECISION_LOG.md`, `EXPERIMENT_WORKLOG.md`) 체계 구축 (`DEC-004`)
  - 개발 환경 고정(`Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11.10.2`), 커스텀 핑거 팁 미사용·기본 그리퍼 유지(`DEC-005`), Gate 1~4 완료 기준 및 Plan B 확정
- **결과 / 지표 변화**: 기획·체계 수립 Phase 5단계(`docs/01~05`, `AGENTS.md`, 추적 로그) 전면 문서화 완료 (Gate 1 코드/STL 착수 준비 완료)
- **관련 증빙**: `AGENTS.md`, `docs/01_WBS_RACI_역할분담.md`, `docs/02_시스템_아키텍처_및_상태전이.md`, `docs/03_인터페이스_및_로그스키마.md`, `docs/04_형상관리_및_실험규칙.md`, `docs/05_Gate별_통합체크리스트.md`
