# WAAM Validator Report

## Overall Result

**PASS**

- WAAM Validator version: 1.0.2

## Input Summary

- Directory: `C:\Users\yenni\Downloads\waam_heuristic_v22\trial_v1\03`
- Trajectory rows: 9502
- Target watertight: True

## Schedule

- Makespan: 1651.56 s
- R1: completion 1651.56 s; Deposition 574.99 s; Travel 61.43 s; Wait 1015.14 s
- R2: completion 1651.56 s; Deposition 429.02 s; Travel 63.18 s; Wait 1159.35 s
- R3: completion 1651.56 s; Deposition 456.68 s; Travel 66.25 s; Wait 1128.63 s

## Robot XY Reach

- Passed: True
- R1: max XY distance 1499.87 / 1500.00 mm; XY margin 0.13 mm; violating points 0
- R2: max XY distance 1489.37 / 1500.00 mm; XY margin 10.63 mm; violating points 0
- R3: max XY distance 1499.80 / 1500.00 mm; XY margin 0.20 mm; violating points 0

## Collision

- Arm Envelope events: 0
- Minimum Arm Envelope safety margin: 580.51 mm
- Arm centerline distance at worst case:
  830.51 mm
- Arm required centerline distance at worst case:
  250.00 mm
- TCP_RADIUS events: 0
- Minimum TCP distance: 830.51 mm

## Shape

- Target layer-integrated volume: 197274.975 mm³
- Deposited volume: 194776.984 mm³
- Intersection volume: 194196.691 mm³
- Underfill volume: 3078.299 mm³
- Overfill volume: 580.295 mm³
- Coverage: 98.44%
- Underfill: 1.56%
- Overfill: 0.29%
- IoU: 98.15%
- Failed layers: 0 / 6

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
