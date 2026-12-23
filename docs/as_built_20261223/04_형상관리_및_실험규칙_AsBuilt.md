# 04. 형상 관리(Git) 및 실험 규칙 감사 — As-Built (`2026-12-23`)

> **원본 규칙 문서**: [`docs/04_형상관리_및_실험규칙.md`](../04_형상관리_및_실험규칙.md)

---

## 1. Git · 형상 관리 규칙 실제 준수 감사 (`2026-12-23` 실측)

| 규칙 항목 | 판정 | 실제 Git 증빙 |
| :--- | :---: | :--- |
| **`bearing_interfaces/` 동결 (`12/11` 이후)** | ✅ **완벽** | `268ea40` 이후 수정 **`0건`** |
| **브랜치 명명 & PR 기반 `main` 머지** | ✅ **준수** | `feat/a-*`, `feat/b-*`, `fix/b-*`, `chore/common-*`, `docs/common-*` · `main` PR **`#9, #11, #12, #13, #15, #16, #17`** |
| **금지 산출물·보안 파일 추적 차단** | ✅ **완벽** | `.env`, `pgdata/`, `node_modules/`, `dist/`, `logs/dev/`(`.gitkeep` 제외), `build/`, `install/`, `*.pt/*.pth/*.onnx/*.engine/*.safetensors` 추적 **`0건`** |
| **Gazebo Harmonic 금지 API (`ros_gz`/`gz-sim`)** | ✅ **완벽** | `bearing_ws/src/` 내 **`0건`** |
| **외장 SSD (`Windows ↔ Ubuntu`) 설정** | ✅ **완벽** | `core.filemode=false`, `core.autocrlf=input`, `core.eol=lf` 적용 |
| **소유권 경계 존중** | ✅ **준수** | 실물 통합 시에도 `bearing_workcell/`을 건드리지 않고 `bearing_logistics/scripts/so101_staging/`으로 격리 |
| **변경·실험 이력 (Append-Only)** | ✅ **완벽** | `DECISION_LOG.md` · `EXPERIMENT_WORKLOG.md` 누적 기록 |

### 사소한 잔여 정리 필요 항목 3건
1. **미추적 폴더 1개**: `bearing_ws/src/bearing_logistics/scripts/so101_staging/vision_snapshots/` (`e2e_dyn_after.jpg` 등)
2. **원격 미병합 브랜치 1개**: 파트 A `origin/feat/a-v3-field-validation` (`22182d9`) *(로컬 체크아웃은 `feat/b-mes-and-recovery` `97b64d0`)*
3. **명명·메타 경미 차이**:
   - `run_id`: 문서 권장(`20261223_real_01`) vs 실물(`int5_20261223_095135`, `ng_608zz_20261223_100813`)
   - `jig_ver`: `demo_ng_clips`가 기본값 `v1`로 기록됨 (나머지 실물 3코호트는 `v2_suction_real`)

---

## 2. 실험 데이터 3계층 출처 분리 규칙 (절대 혼용 금지)

| 출처 태그 | 대상 코호트 / 데이터셋 | 용도 및 한계 |
| :--- | :--- | :--- |
| **`[시드 시나리오]`** | `demo_baseline`, `demo_imp1`, `demo_bottleneck` | PG16/KPI/AI 기능 검증용 합성 기준선 (`v0_raw` vs `v1_chamfer`) — **실물 수치와 섞어 비교 금지** |
| **`[실물 5-노드]`** | `logs/exp/`: `imp1_dock_comp`, `demo_full_6slot`, `demo_full_6slot_final`, `demo_ng_clips` | 실제 5-노드 시연 원장 (`place_err_mm=1.20` 하드코딩 주의, `handover_wait_ms=0`은 1-Slot) |
| **`[독립 비전 평가]`** | `logs/dev/`: `eval_unseen_20261223`(n=200), `eval_stopzone_20261223`(n=120) | 실물 촬영 기반 `YOLOv8s-cls` / `PatchCore` / `Multi-Arch` 무누수 평가 |

---

## 3. 하드웨어 백업 현황 메모 (`2026-12-23`)
- SSD 리포지토리 백업 완료: `.135` 마스터/Dobot, `.172` TB3, `.141` 컨베이어, Jetson SO-101/D435i 코드 및 `*_real.{json,yaml}`, `mes_app/`, `digital_twin/`, `logs/exp/`.
- 별도 확인 필요: `run_dyn_ng_clip.py` (노트북 NVMe `scratch/` 보관본) 및 `origin/feat/a-v3-field-validation` (`22182d9`).
