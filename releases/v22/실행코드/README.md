# v22: 연속 작업·시간 기반 충돌 회피 실험

v21의 적층 경로·비드 폭·속도·원본 STL·config를 보존하고 로봇 배정, 비적층 이동, 대기 및 시작 시각을 개선했습니다. 6개 모델의 D 선분은 공식 로더의 float32 좌표로 시작점·끝점·방향·개수를 대조하여 동일함을 확인했습니다.

작업 묶음마다 HOME으로 돌아오는 대신, 로봇별 같은 층 작업을 직접 연결하고 안전하게 인증된 대기 지점을 사용합니다. 대기 지점의 XY는 고정하고 Z는 해당 층의 TCP 높이를 사용합니다. Arm·TCP의 시간 구간 전체에 대한 거리 하한으로 동시 실행을 검사합니다. 단순히 드문 시점만 샘플링해 안전하다고 처리하지 않습니다. HOME 출발·복귀와 대기 지점도 검사하며 층별 장벽은 유지합니다.

새 일정이 더 빠를 때만 채택합니다. 더 느리거나 탐색 예산을 소진하면 같은 적층 경로로 만든 기존 안전 후보를 유지합니다. 기존 v21은 보존했습니다. 최적해를 보장하지 않습니다.

| 폴더 | 내용 |
| --- | --- |
| `CSV_최종/01`~`06` | 새 CSV·원본 입력·공식 보고서·로그 |
| `비교결과/V22_REPORT.md` | v21 대비 Makespan·이동 시간·형상·생성 시간 |
| `비교결과/DEPOSITION_AUDIT.json` | 기존 v21과 적층 선분 동일성 검사 |
| `실행코드` | 코드·원본 Validator·Colab 노트북·업로드 ZIP |

6개 모두 공식 PASS, Coverage·IoU 및 모든 평가 층 IoU 98% 이상, Overfill 3% 이하, 충돌·실패 층 0개를 확인했습니다. 생성 시간은 로컬 실측이며 Colab 300초는 동봉 노트북에서 별도 측정해야 합니다. 실행 부하에 따라 후보 탐색 범위와 선택 일정이 달라질 수 있습니다.

## 핵심 파일

| 파일 | 역할 |
| --- | --- |
| `heuristic_v22.py` | 전체 생성 예산·기존 후보·새 후보 비교·CSV 출력 |
| `scheduler_v22.py` | 안전 대기 지점·연속 경로·시간 구간 충돌 인증 |
| `geometry_v21.py`, `path_reduction.py` | 변경하지 않은 v21 경로 생성 |
| `scheduler_v20.py`, `geometry_v18.py` | 공유 기능 및 기존 안전 스케줄 후보 |
| `run_validation.py` | 모델 선택·생성 시간 측정·공식 검증 |
| `validate_official.py` | 원본 공식 Validator 실행 |
| `test_v22.py` | 중간 충돌 탐지·시간 분리·D 선분과 속도 보존 시험 |

## 로컬 실행

실행코드 폴더의 Python 3.11 환경에서 실행합니다.

```powershell
python -m pip install -r .\WAAM_Validator-main\requirements.lock -r .\requirements_extra.txt
python -B -m unittest test_v22 -v
python -B -X utf8 .\run_validation.py --out .\new_results --cases '01,02,03,04,05,06' --budget 300
```

05번만 선택하려면 `--cases '05'`로 바꿉니다. 생성만 하려면 `--generation-only`를 추가합니다. `--out`은 기존 결과와 겹치지 않는 새 폴더를 사용합니다.

## Colab 실행

`Colab_v22_5min.ipynb`를 열고 모델 번호 하나를 선택합니다. `WAAM_heuristic_v22_package.zip`을 업로드하고 위에서 아래로 실행합니다. 라이브러리 설치 후 새 생성 프로세스의 시작부터 종료까지 재며, import·경로 생성·스케줄·CSV 저장을 포함합니다. 설치·업로드·입력 복사·공식 검증은 제외합니다. 300초가 지나면 생성 프로세스를 종료하고 실패로 기록합니다.

공식 검증 뒤 계산 시간(초·분), 5분 충족 여부, Makespan, PASS 및 CPU가 표시됩니다. 실제 Colab에서 실행하기 전에는 생성 시간이나 Makespan을 보장하지 않습니다. 이 패키지는 PPO 학습·checkpoint를 사용하지 않습니다.
