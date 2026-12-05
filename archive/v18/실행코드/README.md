# 휴리스틱 v18 실행

## 주요 파일

- `heuristic_v18.py`: STL→윤곽 경로→안전한 순차 일정→CSV 생성
- `run_validation.py`: 모델별 생성 시간 측정 및 공식 Validator 실행
- `test_heuristic.py`: 형상·안전 조건 기본 테스트
- `Colab_v18.ipynb`: Colab 실행 노트북
- `WAAM_heuristic_v18_package.zip`: Colab 노트북에서 업로드할 패키지
- `WAAM_Validator-main`: 공식 Validator v1.0.2와 6개 참조 입력 (변경 없음)

## 현재 PC에서 실행

PowerShell을 이 실행코드 폴더에서 열고 실행합니다.

```powershell
$python = "$env:USERPROFILE\Downloads\.venv\Scripts\python.exe"
$out = Join-Path (Get-Location) ('새실행_' + (Get-Date -Format 'yyyyMMdd_HHmmss'))
& $python -B -X utf8 .\run_validation.py --out $out --cases '01,02,03,04,05,06' --budget 300
```

## Colab

`Colab_v18.ipynb`를 열고 `WAAM_heuristic_v18_package.zip`을 업로드한 뒤 셀을 순서대로 실행합니다.

모델당 생성 시간 제한은 300초이며 공식 Validator 시간은 별도로 측정합니다. 완료된 로컬 결과는 상위 `CSV_최종`, 결과표는 상위 `검증요약`에 있습니다. 이 코드는 PPO를 사용하지 않으며 순차 가동으로 안전성을 확보하는 기준 구현입니다. 최소 makespan을 보장하지 않습니다.
