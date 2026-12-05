# WAAM Validator Report

## Overall Result

**PASS**

- WAAM Validator version: 1.0.2

## Input Summary

- Directory: `C:\Users\yenni\Downloads\waam_heuristic_v22\trial_v1\04`
- Trajectory rows: 105905
- Target watertight: True

## Schedule

- Makespan: 57602.86 s
- R1: completion 57602.86 s; Deposition 16467.53 s; Travel 1396.02 s; Wait 39739.32 s
- R2: completion 57602.86 s; Deposition 17141.41 s; Travel 1313.59 s; Wait 39147.87 s
- R3: completion 57602.86 s; Deposition 19957.29 s; Travel 1372.41 s; Wait 36273.17 s

## Robot XY Reach

- Passed: True
- R1: max XY distance 1411.12 / 1500.00 mm; XY margin 88.88 mm; violating points 0
- R2: max XY distance 1497.39 / 1500.00 mm; XY margin 2.61 mm; violating points 0
- R3: max XY distance 1497.89 / 1500.00 mm; XY margin 2.11 mm; violating points 0

## Collision

- Arm Envelope events: 0
- Minimum Arm Envelope safety margin: 158.35 mm
- Arm centerline distance at worst case:
  408.35 mm
- Arm required centerline distance at worst case:
  250.00 mm
- TCP_RADIUS events: 0
- Minimum TCP distance: 408.35 mm

## Shape

- Target layer-integrated volume: 6661016.843 mm³
- Deposited volume: 6577374.903 mm³
- Intersection volume: 6577173.413 mm³
- Underfill volume: 83843.549 mm³
- Overfill volume: 201.448 mm³
- Coverage: 98.74%
- Underfill: 1.26%
- Overfill: 0.00%
- IoU: 98.74%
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
