# WAAM Validator Report

## Overall Result

**PASS**

- WAAM Validator version: 1.0.2

## Input Summary

- Directory: `C:\Users\yenni\Downloads\waam_heuristic_v18\retry_05\05`
- Trajectory rows: 740097
- Target watertight: True

## Schedule

- Makespan: 395220.42 s
- R1: completion 395220.42 s; Deposition 108752.22 s; Travel 25959.04 s; Wait 260509.16 s
- R2: completion 395220.42 s; Deposition 109079.14 s; Travel 21234.91 s; Wait 264906.37 s
- R3: completion 395220.42 s; Deposition 108915.68 s; Travel 21279.43 s; Wait 265025.31 s

## Robot XY Reach

- Passed: True
- R1: max XY distance 1500.00 / 1500.00 mm; XY margin 0.00 mm; violating points 0
- R2: max XY distance 1500.00 / 1500.00 mm; XY margin 0.00 mm; violating points 0
- R3: max XY distance 1500.00 / 1500.00 mm; XY margin 0.00 mm; violating points 0

## Collision

- Arm Envelope events: 0
- Minimum Arm Envelope safety margin: 407.24 mm
- Arm centerline distance at worst case:
  657.24 mm
- Arm required centerline distance at worst case:
  250.00 mm
- TCP_RADIUS events: 0
- Minimum TCP distance: 657.24 mm

## Shape

- Target layer-integrated volume: 31086145.215 mm³
- Deposited volume: 31085988.457 mm³
- Intersection volume: 31085966.012 mm³
- Underfill volume: 179.510 mm³
- Overfill volume: 22.610 mm³
- Coverage: 100.00%
- Underfill: 0.00%
- Overfill: 0.00%
- IoU: 100.00%
- Failed layers: 0 / 350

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
