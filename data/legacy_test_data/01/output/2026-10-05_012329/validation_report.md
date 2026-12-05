# WAAM Validator Report

## Overall Result

**PASS**

- WAAM Validator version: 1.0.1

## Input Summary

- Directory: `C:\Users\yenni\Downloads\AI-Algorithm-team-3\test_data\01`
- Trajectory rows: 4861
- Target watertight: True

## Schedule

- Makespan: 685.40 s
- R1: completion 685.40 s; Deposition 149.52 s; Travel 127.51 s; Wait 408.37 s
- R2: completion 685.40 s; Deposition 8.92 s; Travel 22.68 s; Wait 653.80 s
- R3: completion 685.40 s; Deposition 439.34 s; Travel 129.49 s; Wait 116.57 s

## Robot XY Reach

- Passed: True
- R1: max XY distance 1475.36 / 1500.00 mm; XY margin 24.64 mm; violating points 0
- R2: max XY distance 1475.49 / 1500.00 mm; XY margin 24.51 mm; violating points 0
- R3: max XY distance 1475.32 / 1500.00 mm; XY margin 24.68 mm; violating points 0

## Collision

- Arm Envelope events: 0
- Minimum Arm Envelope safety margin: 3.94 mm
- Arm centerline distance at worst case:
  253.94 mm
- Arm required centerline distance at worst case:
  250.00 mm
- TCP_RADIUS events: 0
- Minimum TCP distance: 253.94 mm

## Shape

- Target layer-integrated volume: 116840.445 mm³
- Deposited volume: 116983.723 mm³
- Intersection volume: 112142.396 mm³
- Underfill volume: 4698.033 mm³
- Overfill volume: 4841.325 mm³
- Coverage: 95.98%
- Underfill: 4.02%
- Overfill: 4.14%
- IoU: 92.16%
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
