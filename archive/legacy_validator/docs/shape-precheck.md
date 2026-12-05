# 적층 경로 형상 사전검사

`validator` 폴더에서 실행합니다. 기존 Validator와 같은 Python 환경을 사용합니다.

```powershell
python scripts/shape_precheck.py --input waam_sb3_baseline/validator_job_01
```

입력 폴더에는 `config.yaml`, `trajectory.csv`, `target.stl`이 필요합니다.
모든 D 구간을 비드 폭으로 확장해 레이어별 합집합을 만들고, 목표 STL의
단면과 비교합니다. 목표에만 있는 누락 레이어와 적층에만 있는 추가 레이어도
포함합니다. 설정된 Coverage, Overfill, IoU, 실패 레이어 비율 기준을 적용합니다.
입력 및 공정 위반도 검사합니다. 충돌 시뮬레이션과 Reach 검사는 별도로 실행해야 합니다.

기본 출력은 입력 폴더 아래 시간 이름의 새 폴더입니다.
`--output 새폴더경로`로 지정할 수도 있으며 기존 폴더는 덮어쓰지 않습니다.

- `summary.json`: PASS/FAIL/ERROR, 형상 지표, 실패 원인, 입력 SHA-256, 설정.
- `layer_metrics.csv`: 레이어별 Coverage, Underfill, Overfill, IoU.
- `interval_metrics.csv`: 전체 D 구간의 로봇 ID, 로봇 내 0부터 시작하는 구간 번호,
  시작·종료 시각과 좌표, 레이어, 목표 밖 비드 면적.

`interval_metrics.csv`의 `has_overfill`로 문제 구간을 찾습니다.
목표 밖 면적에는 외곽 침범과 구멍 침범이 모두 포함됩니다.
구간별 면적은 서로 겹칠 수 있으므로 합산해 전체 과적층량으로 사용하지 않습니다.
최종 판정은 레이어 합집합 기준입니다. 중복 적층량, 열변형, 층간 지지 여부는
이 명목 형상 모델의 검사 범위에 포함되지 않습니다.

종료 코드는 통과 `0`, 기준 미달 `1`, 입력·계산·출력 오류 `2`입니다.
오류 시 CSV는 일부만 작성됐을 수 있으므로 `summary.json`의 상태를 먼저 확인합니다.

전체 실행을 연결할 때는 사전검사가 통과한 경우에만 다음 명령을 실행합니다.

```powershell
python scripts/shape_precheck.py --input waam_sb3_baseline/validator_job_01
if ($LASTEXITCODE -ne 0) { throw "Shape precheck failed" }
# 여기에 전체 실행 명령을 배치합니다.
```

단위 검사:

```powershell
python -m unittest discover -s scripts -p test_shape_precheck.py
```
