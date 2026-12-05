# WAAM Validator Report

## Overall Result

**PASS**

- WAAM Validator version: 1.0.2

## Input Summary

- Directory: `C:\Users\yenni\Downloads\waam_heuristic_v18\runs_all_v1\04`
- Trajectory rows: 183280
- Target watertight: True

## Schedule

- Makespan: 92840.82 s
- R1: completion 92840.82 s; Deposition 20881.19 s; Travel 7430.45 s; Wait 64529.18 s
- R2: completion 92840.82 s; Deposition 23982.44 s; Travel 8623.07 s; Wait 60235.31 s
- R3: completion 92840.82 s; Deposition 23090.10 s; Travel 8833.57 s; Wait 60917.15 s

## Robot XY Reach

- Passed: True
- R1: max XY distance 1499.95 / 1500.00 mm; XY margin 0.05 mm; violating points 0
- R2: max XY distance 1499.95 / 1500.00 mm; XY margin 0.05 mm; violating points 0
- R3: max XY distance 1499.99 / 1500.00 mm; XY margin 0.01 mm; violating points 0

## Collision

- Arm Envelope events: 0
- Minimum Arm Envelope safety margin: 531.83 mm
- Arm centerline distance at worst case:
  781.83 mm
- Arm required centerline distance at worst case:
  250.00 mm
- TCP_RADIUS events: 0
- Minimum TCP distance: 781.83 mm

## Shape

- Target layer-integrated volume: 6661016.843 mm³
- Deposited volume: 6657011.976 mm³
- Intersection volume: 6656911.141 mm³
- Underfill volume: 4105.635 mm³
- Overfill volume: 100.826 mm³
- Coverage: 99.94%
- Underfill: 0.06%
- Overfill: 0.00%
- IoU: 99.94%
- Failed layers: 0 / 50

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
