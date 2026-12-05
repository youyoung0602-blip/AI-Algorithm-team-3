# WAAM Validator Report

## Overall Result

**PASS**

- WAAM Validator version: 1.0.2

## Input Summary

- Directory: `C:\Users\yenni\Downloads\waam_heuristic_v18\runs_all_v1\03`
- Trajectory rows: 2395
- Target watertight: True

## Schedule

- Makespan: 3666.50 s
- R1: completion 3666.50 s; Deposition 863.36 s; Travel 220.39 s; Wait 2582.75 s
- R2: completion 3666.50 s; Deposition 1226.05 s; Travel 229.09 s; Wait 2211.36 s
- R3: completion 3666.50 s; Deposition 997.03 s; Travel 130.57 s; Wait 2538.89 s

## Robot XY Reach

- Passed: True
- R1: max XY distance 1474.46 / 1500.00 mm; XY margin 25.54 mm; violating points 0
- R2: max XY distance 1488.92 / 1500.00 mm; XY margin 11.08 mm; violating points 0
- R3: max XY distance 1490.60 / 1500.00 mm; XY margin 9.40 mm; violating points 0

## Collision

- Arm Envelope events: 0
- Minimum Arm Envelope safety margin: 577.50 mm
- Arm centerline distance at worst case:
  827.50 mm
- Arm required centerline distance at worst case:
  250.00 mm
- TCP_RADIUS events: 0
- Minimum TCP distance: 827.50 mm

## Shape

- Target layer-integrated volume: 197274.975 mm³
- Deposited volume: 198209.093 mm³
- Intersection volume: 197274.945 mm³
- Underfill volume: 0.030 mm³
- Overfill volume: 934.148 mm³
- Coverage: 100.00%
- Underfill: 0.00%
- Overfill: 0.47%
- IoU: 99.53%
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
