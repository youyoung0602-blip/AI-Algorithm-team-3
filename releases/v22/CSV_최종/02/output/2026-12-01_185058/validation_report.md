# WAAM Validator Report

## Overall Result

**PASS**

- WAAM Validator version: 1.0.2

## Input Summary

- Directory: `C:\Users\yenni\Downloads\waam_heuristic_v22\trial_v1\02`
- Trajectory rows: 13645
- Target watertight: True

## Schedule

- Makespan: 2014.16 s
- R1: completion 2014.16 s; Deposition 991.48 s; Travel 124.92 s; Wait 897.76 s
- R2: completion 2014.16 s; Deposition 383.30 s; Travel 89.15 s; Wait 1541.71 s
- R3: completion 2014.16 s; Deposition 573.58 s; Travel 100.65 s; Wait 1339.93 s

## Robot XY Reach

- Passed: True
- R1: max XY distance 1411.21 / 1500.00 mm; XY margin 88.79 mm; violating points 0
- R2: max XY distance 1373.78 / 1500.00 mm; XY margin 126.22 mm; violating points 0
- R3: max XY distance 1363.25 / 1500.00 mm; XY margin 136.75 mm; violating points 0

## Collision

- Arm Envelope events: 0
- Minimum Arm Envelope safety margin: 13.30 mm
- Arm centerline distance at worst case:
  263.30 mm
- Arm required centerline distance at worst case:
  250.00 mm
- TCP_RADIUS events: 0
- Minimum TCP distance: 263.30 mm

## Shape

- Target layer-integrated volume: 254007.549 mm³
- Deposited volume: 249911.751 mm³
- Intersection volume: 249548.431 mm³
- Underfill volume: 4459.124 mm³
- Overfill volume: 363.330 mm³
- Coverage: 98.24%
- Underfill: 1.76%
- Overfill: 0.14%
- IoU: 98.10%
- Failed layers: 0 / 8

## Failure Reasons

None

## Warnings

None

## Validation Violations

These findings contribute to a normal `FAIL`; they do not mean that the pipeline ended with
the fatal status `ERROR`.

None

## Output Files

- `summary.json`
- `validation_report.md`
- `robot_metrics.csv`
- `collision_events.csv`
- `layer_metrics.csv`
- `run.log`
- `validation_inputs.json`

## Interpretation Limitations

본 검증기는 각 로봇을 폭이 고정된 Base–TCP 2D Capsule로 단순화하고, XY 평면상 Capsule 안전 여유와 TCP 허용 원 침범만을 로봇 간 충돌로 판단한다. 검사는 adaptive sample 기반이며 연속시간 swept collision을 보증하지 않는다. 실제 로봇 링크, 관절 자세, Z 방향 분리, 지그 및 환경 충돌은 반영하지 않는다. 형상 검증은 일정한 비드 폭과 layer 높이를 가정한 명목 기하 모델이며 열변형, 비드 형상 변화, 용융풀 거동 및 공정 불안정성을 예측하지 않는다.
