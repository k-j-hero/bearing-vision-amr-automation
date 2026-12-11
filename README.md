# 데이터 기반 베어링 후공정 비전 검사·분류 및 AMR 배치 이송 자동화 시스템

> **기간**: 2026-12-09 ~ 2026-12-24 (2인 팀 프로젝트)  
> **팀원**: 임나경 (파트 A — 작업 셀 / Codex) · 강주호 (파트 B — 물류·시스템 / Antigravity)  
> **개발 환경**: **Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11.10.2 / Python 3.10** · **MES**: **FastAPI + PostgreSQL(Docker) + Vue.js**

---

## 1. 핵심 문서 (단일 진실 공급원 — SSOT)

모든 설계·규약·인터페이스·에이전트 지침은 아래 마크다운 문서에 통합되어 있습니다.

* [AGENTS.md](AGENTS.md) — **Antigravity · Codex 공통 헌법 (필독)**
* [docs/00_프로젝트_마스터스펙.md](docs/00_프로젝트_마스터스펙.md) — 전체 마스터 스펙 (물량·치수·Onshape/Gazebo·기준점·지표)
* [docs/01_WBS_RACI_역할분담.md](docs/01_WBS_RACI_역할분담.md) — 2인 R&R, RACI, 일정별 WBS
* [docs/02_시스템_아키텍처_및_상태전이.md](docs/02_시스템_아키텍처_및_상태전이.md) — 중앙 집중 제어, 6구 2-Slot 교대, STD·시퀀스
* [docs/03_인터페이스_및_로그스키마.md](docs/03_인터페이스_및_로그스키마.md) — ROS 2 Service/Action, Modbus TCP, `runs.csv`·`events.jsonl`, `fail_code` 6종
* [docs/04_형상관리_및_실험규칙.md](docs/04_형상관리_및_실험규칙.md) — 패키지 소유권, Git/PR/에이전트 협업, 실험 태그 규칙
* [docs/05_Gate별_통합체크리스트.md](docs/05_Gate별_통합체크리스트.md) — Gate 1~4 완료 기준(DoD), Plan B, 실물 안전 수칙
* [docs/06_기술스택_주요기능_및_통신프로토콜.md](docs/06_기술스택_주요기능_및_통신프로토콜.md) — 기술 스택 점검표(5계층), 주요 기능 4대 요약, 동작 흐름, 통신 프로토콜 다이어그램
* [docs/07_LLM모델선정_및_AI활용기록.md](docs/07_LLM모델선정_및_AI활용기록.md) — SSAFY GMS 관제·진단 AI 에이전트 모델 선정 방법론 및 AI 활용(프롬프트·결과) 기록장
* [docs/logs/DECISION_LOG.md](docs/logs/DECISION_LOG.md) & [docs/logs/EXPERIMENT_WORKLOG.md](docs/logs/EXPERIMENT_WORKLOG.md) — 의사결정 근거(ADR) 및 개선 이력

---

## 2. 레포지토리 구조 및 수정 경계

```text
.
├── AGENTS.md                        # [공동] Antigravity · Codex 공통 지침서
├── .github/                         # [공동] PR 템플릿 · CODEOWNERS · 자동 검증 워크플로우
├── docs/                            # [공동] 확정 스펙 및 의사결정·실험 추적 로그
├── logs/
│   ├── dev/                         # 개발·디버깅 임시 로그 (.gitignore 제외)
│   └── exp/                         # 공식 Baseline / imp* / pai* 실험 데이터
├── mes_app/                         # [강주호 B · 노트북] 경량 MES(FastAPI+PostgreSQL(Docker)+Vue.js) & AI 에이전트(제어 개입 0%)
│   ├── docker-compose.yml           # PostgreSQL 중앙 DB (영구 볼륨 + JSONB/파티셔닝 기반)
│   ├── backend/                     # FastAPI 단일 서버(Vue dist 서빙), Store-and-Forward 멱등 적재기, Read-Only AI 에이전트
│   └── frontend/                    # Vue.js 실시간 관제·작업지시·전후 비교 대시보드
└── bearing_ws/src/
    ├── bearing_interfaces/          # [공동 · 12/11 동결] .srv, .action, config.yaml
    ├── bearing_description/         # [공동] 기구 시뮬레이션 (URDF/Xacro, Onshape .stl(Meter), Gazebo 월드)
    ├── bearing_workcell/            # [임나경 A · Jetson+컨베이어 RPi] 컨베이어(Modbus TCP), D435i 비전, SO-101(IK/FK + Physical AI 픽)
    └── bearing_logistics/           # [강주호 B · 별도 RPi+TB3 RPi] 중앙 상태 머신/Edge 로거, Dobot 핸드오버, TB3 4단계 도킹
```

---

## 3. 초기 Git 설정 (외장 SSD · Windows ↔ Ubuntu 왕복 필수)

외장 SSD(exFAT/NTFS)를 Windows와 Ubuntu에 번갈아 연결할 때 **파일 권한(`fileMode`) 변경 폭탄**과 **줄바꿈(`CRLF`) 꼬임**을 막기 위해, 클론(또는 `git init`) 직후 로컬 레포에서 아래 3줄을 반드시 실행합니다.

```bash
git config core.fileMode false
git config core.autocrlf input
git config core.eol lf
```

*(Ubuntu에서 소유자 불일치 경고가 뜰 경우 해당 레포 경로를 `git config --global --add safe.directory <레포_절대경로>`로 등록)*

---

## 4. 브랜치 & Pull Request(PR) 협업 워크플로우

* **`main` 브랜치 직접 Push 금지**: 모든 변경은 본인 작업 브랜치에서 수행 후 **Pull Request(PR)**를 통해 `main`으로 머지합니다.
* **브랜치 명명 규칙**:
  * 임나경(파트 A): `feat/a-<기능>`, `fix/a-<이슈>`
  * 강주호(파트 B): `feat/b-<기능>`, `fix/b-<이슈>`
  * 공용 변경(사전 합의): `chore/common-<내용>`
* **PR 자동 검사 (`pr_guard`)**: PR 생성 시 GitHub Actions가 ① 빌드/임시 파일 혼입, ② `CRLF` 줄바꿈 혼입, ③ Gazebo Harmonic(`ros_gz`) 금지 API 사용, ④ 타 파트 패키지 무단 침범 여부를 자동 점검합니다.

---

## 5. 빌드 및 실행 (Ubuntu 22.04 / ROS 2 Humble)

```bash
source /opt/ros/humble/setup.bash
cd bearing_ws
colcon build --symlink-install
source install/setup.bash
```
