# 휴리스틱 v20 기반 다중 로봇 WAAM 경로 생성 및 안전 스케줄링

STL의 층별 단면에서 적층 경로를 생성하고, 형상 제약을 만족하는 경로에 로봇을 배정하여 이동·대기 시간을 줄입니다. 최신 버전은 **휴리스틱 v20**이며, 6개 공개 모델 모두 변경하지 않은 공식 **WAAM Validator v1.0.2**에서 PASS를 확인했습니다.

v20은 얇은 벽의 중심 경로, 성긴 등고선과 부족 영역 보완, 인접 층 경로 재사용을 사용합니다. 기존 v17에서 사용한 PPO 추론·학습 및 체크포인트는 v20 실행에 필요하지 않습니다. 저장소의 `waam_baseline/`은 이전 PPO·v17 실험 코드입니다.

## 모델별 적용 결과

Makespan은 생성된 일정에서 모든 로봇의 작업이 끝나는 시각입니다. **생성 시간**은 모델별 별도 Python 프로세스의 시작부터 종료까지 측정한 경과 시간으로, import·경로 생성·스케줄링·CSV 출력 등을 포함하며 설치 및 공식 Validator 실행 시간은 제외합니다.

아래 생성 시간은 **로컬 Windows 측정값**입니다. Colab 측정값이 아니며, Colab의 모델당 300초 제한 충족 여부는 동봉 노트북에서 별도로 확인해야 합니다. Makespan의 시간 표기는 `DD:HH:MM:SS`(일:시:분:초)이며 초 단위로 반올림했습니다.

| 모델 | Makespan (초) | Makespan (DD:HH:MM:SS) | 로컬 생성 시간 (초) | 공식 결과 |
| --- | ---: | --- | ---: | --- |
| 01 · Honeycomb | 1,130.15 | 00:00:18:50 | 9.63 | PASS |
| 02 · Spiral | 2,311.74 | 00:00:38:32 | 16.08 | PASS |
| 03 · Triangular truss | 1,772.85 | 00:00:29:33 | 9.97 | PASS |
| 04 · Motor inner | 67,938.37 | 00:18:52:18 | 40.91 | PASS |
| 05 · Twisted shell | 147,212.00 | 01:16:53:32 | 281.83 | PASS |
| 06 · Angle frame | 5,828.50 | 00:01:37:09 | 7.33 | PASS |

### v19 대비 Makespan 개선

동일한 원본 STL·config와 공식 Validator v1.0.2를 기준으로 비교했습니다. 경로 자체를 변경했으므로 v19와 형상 지표가 정확히 같지는 않습니다. 아래 개선율은 v19 기준이며, 형상 기준이 달랐던 이전 v17 표와 직접 비교하지 않습니다.

| 모델 | v19 Makespan (초) | v20 Makespan (초) | 감소율 |
| --- | ---: | ---: | ---: |
| 01 | 2,149.33 | 1,130.15 | 47.42% |
| 02 | 4,567.48 | 2,311.74 | 49.39% |
| 03 | 3,455.26 | 1,772.85 | 48.69% |
| 04 | 79,503.15 | 67,938.37 | 14.55% |
| 05 | 181,655.87 | 147,212.00 | 18.96% |
| 06 | 7,465.98 | 5,828.50 | 21.93% |

### 형상 및 안전 검증 결과

공식 합격 조건은 **전체 Coverage ≥ 98%, 전체 IoU ≥ 98%, 모든 평가 층의 IoU ≥ 98%, 전체 Overfill ≤ 3%**입니다. 로봇 도달 범위·속도·충돌 조건도 함께 충족해야 합니다. **Overfill은 낮을수록 좋으며, 98% 이상으로 높이는 지표가 아닙니다.**

| 모델 | Coverage | IoU | 최저 층 IoU | Overfill | 실패 층 | 충돌 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 01 | 99.7838% | 99.6838% | 99.6837% | 0.1004% | 0 | 0 |
| 02 | 99.9290% | 99.7834% | 99.7833% | 0.1459% | 0 | 0 |
| 03 | 99.1486% | 98.8576% | 98.8576% | 0.2943% | 0 | 0 |
| 04 | 99.9554% | 99.9523% | 99.8506% | 0.0031% | 0 | 0 |
| 05 | 99.5646% | 99.2500% | 98.4986% | 0.3170% | 0 | 0 |
| 06 | 99.5580% | 99.5580% | 99.5303% | 0.0000% | 0 | 0 |

표의 상세 수치는 v20 공식 검증 기록을 기준으로 하며, 아래 화면은 첨부 자료에 포함된 v20 검증 결과입니다. 화면 표시값은 반올림되어 있습니다.

## Validator 적용 결과

각 모델의 **검증 결과 화면 → 간트차트** 순서입니다. 이미지는 첨부 자료의 원본 이미지로 교체했으며 저장소 내부 상대 경로를 사용합니다.

간트차트의 `D`는 적층, `T`는 비가공 이동, `W`는 대기입니다. 긴 일정은 UI에서 시간 구간별로 묶어 표시될 수 있으므로, 차트의 색상 표시만으로 정확한 상태 시간을 계산하지 않고 공식 결과 파일을 확인합니다.

### Test 01 · Honeycomb

![Test 01 v20 공식 Validator PASS 결과](assets/validation_01.png)

![Test 01 v20 로봇별 적층·이동·대기 간트차트](assets/gantt_01.png)

### Test 02 · Spiral

![Test 02 v20 공식 Validator PASS 결과](assets/validation_02.png)

![Test 02 v20 로봇별 적층·이동·대기 간트차트](assets/gantt_02.png)

### Test 03 · Triangular truss

![Test 03 v20 공식 Validator PASS 결과](assets/validation_03.png)

![Test 03 v20 로봇별 적층·이동·대기 간트차트](assets/gantt_03.png)

### Test 04 · Motor inner

![Test 04 v20 공식 Validator PASS 결과](assets/validation_04.png)

![Test 04 v20 로봇별 적층·이동·대기 간트차트](assets/gantt_04.png)

### Test 05 · Twisted shell

![Test 05 v20 공식 Validator PASS 결과](assets/validation_05.png)

![Test 05 v20 로봇별 적층·이동·대기 간트차트](assets/gantt_05.png)

### Test 06 · Angle frame

![Test 06 v20 공식 Validator PASS 결과](assets/validation_06.png)

![Test 06 v20 로봇별 적층·이동·대기 간트차트](assets/gantt_06.png)

## 알고리즘 진행 과정

```text
STL + config.yaml
    ↓
층별 단면 추출 및 동일 단면 캐시 확인
    ↓
인접 층 경로 재사용 후보 생성 → 현재 단면의 형상·도달 조건 재검사
    ↓ 재사용 불가 시
얇은 벽: Voronoi 중심 경로
넓은 단면: 성긴 등고선 + 부족 영역의 중심 경로 보완
    ↓
형상·도달 조건을 만족하는 경로 채택 및 경로 연결 순서 정리
    ↓
연속 로봇 배정 일정 / 공간 분할 병렬 일정 후보 계산
    ↓
계산한 후보 중 Makespan이 가장 짧은 일정 선택
    ↓
D/T/W trajectory.csv 저장
    ↓
변경하지 않은 공식 Validator v1.0.2로 최종 검증
```

### 1. Task Generator: 적층 경로 생성

STL은 목표 물체의 표면 형상을 나타내며, 로봇이 따라갈 적층 선분을 직접 포함하지 않습니다. Task Generator가 원본 STL을 층별로 절단하고 비드 폭을 고려한 경로를 만듭니다.

| 처리 | 내용 |
| --- | --- |
| 단면 추출 | 원본 STL의 층 중앙 높이에서 목표 단면 생성 |
| 중심 경로 | 얇은 벽에서 Voronoi 기반 중심 경로로 중복 적층 감소 |
| 등고선·보완 경로 | 성긴 등고선을 만들고 덮이지 않은 영역만 중심 경로로 보완 |
| 추가 후보 | 필요하면 더 촘촘한 등고선·중심 경로 결합·기존 경로 생성 방식 검토 |
| 인접 층 재사용 | 이전 경로를 경계 정합·국소 변형으로 이동한 뒤 현재 원본 단면과 다시 비교 |
| 정밀도 처리 | 공식 입력 로더와 같은 float32 좌표 표현을 적용하고 지나치게 짧은 선분 정리 |
| 경로 순서 | 가까운 경로 끝점을 우선 연결하고 필요하면 진행 방향·폐곡선 시작점 조정 |

생성 단계에서는 Coverage와 IoU에 **최소 98.5%**의 내부 기준을 적용해 공식 기준 98%에 여유를 둡니다. config가 더 엄격하면 그 기준을 따릅니다. 후보 정리·단순화 후 형상을 평가하며, 부적합한 경로를 시간 절약을 위해 그대로 채택하지 않습니다.

동일 단면은 캐시를 사용합니다. 인접 층은 재사용 후보가 형상·도달 조건을 만족할 때만 재사용하고, 실패하면 현재 단면에서 경로를 새로 생성합니다. 새로 탐색한 후보 중에는 조건을 만족하면서 적층 경로 길이가 짧은 후보를 선택합니다.

### 2. Scheduler v20: 로봇 배정과 일정 결정

하나의 적층 선분은 Task이고, 연결된 선분은 연속 경로입니다. 공간 분할 일정에서는 같은 XY 격자 안에 있고 **공통으로 도달 가능한 로봇 집합이 같은 선분**을 작업 묶음으로 구성합니다. v17의 Chain·Bundle 순서 탐색과는 구성이 다릅니다.

| 일정 후보 | 처리 방식 |
| --- | --- |
| 연속 배정 일정 | 현재 로봇이 수행 가능한 연속 작업을 이어서 처리하고, 필요한 로봇 변경 때 HOME 복귀 |
| 공간 분할 병렬 일정 | 192·96·384 mm 격자 후보를 검토하여 작업을 묶고, 도달 범위와 안전한 시작 시각을 고려해 배정 |
| 최종 선택 | 남은 생성 시간 내 계산한 후보 중 Makespan이 가장 짧은 일정 선택 |

병렬 작업은 HOME에서 시작해 HOME으로 돌아옵니다. 두 작업의 전체 이동 영역으로 만든 Arm·TCP 포락선이 충분히 떨어져 있을 때만 동시 실행하고, 그 외에는 작업 시각을 분리합니다. 병렬 후보는 층별 장벽을 사용하며, 다음 층은 해당 층의 작업이 끝난 뒤 시작합니다.

로봇을 무조건 고르게 사용하는 것이 목적은 아닙니다. 작은 형상에서는 로봇 교대와 충돌 회피 비용 때문에 한 로봇의 연속 작업이 더 짧은 일정으로 선택될 수 있습니다.

### 3. 공식 Validator: 최종 판정

내부 생성·스케줄 검사는 후보를 만들기 위한 검사입니다. 최종 성공 여부는 공식 Validator의 `status: PASS`로 확인합니다. `CSV READY`만 출력되었다고 공식 검증을 통과한 것은 아닙니다.

| 검사 | 내용 |
| --- | --- |
| 입력·속도 | CSV 구조, 로봇 ID, 시간 증가, D/T/W 상태와 이동·적층 속도 |
| Reach | 로봇 Base 기준 XY 도달 범위 |
| Collision | Base–TCP Arm Envelope와 TCP 반경 침범 |
| Shape | 전체 Coverage·Overfill·IoU, 층별 IoU와 실패 층 |

## 주요 수식

목표 단면을 $A_ell$, 경로를 $P_ell$, 비드 폭을 $w$라 하면 적층 영역은 다음과 같습니다.

$$
D_ell=igcup_{pin P_ell}operatorname{Buffer}(p,w/2)
$$

$$
mathrm{Coverage}_ell=rac{|A_ellcap D_ell|}{|A_ell|},qquad
mathrm{Overfill}_ell=rac{|D_ellsetminus A_ell|}{|A_ell|},qquad
mathrm{IoU}_ell=rac{|A_ellcap D_ell|}{|A_ellcup D_ell|}
$$

이는 층별 면적 기준의 식입니다. 공식 전체 지표는 각 층의 면적과 높이를 반영한 체적을 이용해 계산합니다.

적층 경로의 길이와 선분별 소요 시간은 다음과 같습니다.

$$
L(P_ell)=sum_{ein P_ell}|mathbf p_e^{end}-mathbf p_e^{start}|_2,qquad
t_e=egin{cases}|Deltamathbf p_e|_2/v_D & (D)\|Deltamathbf p_e|_2/v_T & (T)end{cases}
$$

$v_D$는 적층 속도, $v_T$는 비가공 이동 속도이며, $W$는 위치를 유지하는 대기 구간입니다. 최종 목적은 로봇별 완료 시각 $C_r$의 최댓값인 Makespan을 줄이는 것입니다.

$$
C_{max}=max_r C_r
$$

## 알고리즘 수도코드

아래는 실제 v20 구현의 주요 흐름을 약 30줄로 정리한 것입니다. PPO 학습·추론 단계는 없습니다.

```text
Algorithm: Quality-gated Task Generator + Heuristic Scheduler v20
01 Input: 원본 STL M, 설정 C, 모델별 생성 예산 B=300초
02 타이머 시작; 경로 목록 T←∅, 단면 캐시 K←∅
03 For each layer ℓ:
04     Aℓ←Slice(M, zbase+(ℓ+1/2)h); 빈 단면은 건너뜀
05     정규화한 Aℓ가 K에 있으면 캐시 경로 사용
06     Else: Pℓ←이전 경로의 경계 정합·국소 변형 후보
07         Pℓ←단순화·float32 좌표화·짧은 선분 정리
08         Dℓ←⋃p∈Pℓ Buffer(p,w/2)
09         cov←|Aℓ∩Dℓ|/|Aℓ|; over←|Dℓ\Aℓ|/|Aℓ|
10         iou←|Aℓ∩Dℓ|/|Aℓ∪Dℓ|
11         F(P)←Reach(P) ∧ cov≥cgen ∧ iou≥igen ∧ over≤omax
12         If 재사용 후보가 없거나 F(Pℓ)가 거짓:
13             얇은 벽이면 Voronoi 중심 경로 후보 생성·평가
14             미채택이면 성긴 등고선 후보 생성·평가
15             미채택이면 부족 영역의 중심 경로로 보완·평가
16             필요 시 촘촘한 등고선·결합 경로·기존 방식 평가
17             평가한 실행 가능 후보 중 L(P)=Σe‖Δpe‖₂가 짧은 경로 채택
18             채택 후보가 없으면 실패 종료; 형상 기준은 낮추지 않음
19             가까운 끝점 우선으로 경로 순서·방향 정리
20         K[Aℓ]←채택 경로와 형상 지표
21     설정의 TCP 높이 기준을 적용해 (ℓ,zℓ,Pℓ)를 T에 추가
22 Sbest←도달 가능한 연속 작업을 유지하는 로봇 배정 일정
23 For pitch∈[192,96,384]:
24     남은 시간이 부족하면 추가 후보 계산 중단
25     XY 격자·공통 도달 로봇 집합별로 적층 선분을 묶음
26     작업을 배정하고 Arm·TCP 포락선 조건에 맞춰 동시 실행 또는 시각 분리
27     Cmax(S)=maxr Cr(S); 더 짧은 후보이면 Sbest←S
28 Sbest를 D/T/W trajectory.csv로 저장; 생성 예산 확인
29 생성 시간·경로·스케줄 지표를 generation.json에 기록
30 원본 M·C·CSV로 공식 Validator 실행 후 최종 PASS/FAIL 저장
```

$c_{gen}$·$i_{gen}$은 config 기준과 0.985 중 큰 값입니다. $o_{max}$는 config의 Overfill 상한입니다. 공식 최종 검증에는 원본 config의 기준을 그대로 사용합니다.

## 알고리즘의 특징과 장단점

| 구성 | 특징·장점 | 한계 |
| --- | --- | --- |
| Task Generator | 중복 적층을 줄이고 부족 영역을 선택적으로 보완 | 단면 형상에 따라 중심 경로·보완 경로 계산 비용 증가 |
| 인접 층 경로 재사용 | 유사한 층의 경로 계산을 줄이되 현재 단면의 품질 재검사 | 형상이 크게 변하면 재사용 불가, 새 경로 생성 필요 |
| 작업 묶음·스케줄러 | 연속 작업과 병렬 배정을 비교해 이동·대기 감소 | 보수적 포락선 검사로 일부 가능한 병렬 작업을 놓칠 수 있음 |
| 시간 제한 | 모델별 생성 예산 안에서 후보 수를 조절 | 모든 후보를 항상 계산하지 않으며 전역 최적해를 보장하지 않음 |

v20은 학습 모델을 사용하는 알고리즘이 아니라 **형상 제약을 검사하는 휴리스틱 알고리즘**입니다. 별도의 학습 데이터·PPO 체크포인트 없이 실행합니다.

# Validator 실행 방법

## 1. v20 실행 파일 준비

아래 실행 절차는 기존에 별도로 정리한 **v20 배포본의 `실행코드` 폴더**를 기준으로 합니다. 배포본은 생성 코드·테스트·원본 Validator 소스·공개 모델 입력과 Colab 노트북을 포함합니다.

```text
AI-Algorithm-team-3/
└── v20_개선본/
    ├── CSV_최종/
    ├── 비교결과/
    └── 실행코드/
```

현재 GitHub의 `waam_baseline/`은 이전 v17 코드입니다. 이번 README·사진 갱신에는 v20 실행 코드나 배포 ZIP의 업로드를 포함하지 않았습니다. 아래 명령을 실행하려면 기존 v20 배포본이 먼저 준비되어 있어야 합니다.

| 파일 | 역할 |
| --- | --- |
| `heuristic_v20.py` | 생성 예산 관리, 경로 생성, 스케줄 후보 비교, CSV 출력 |
| `geometry_v20.py` | 중심·등고선 경로, 형상 평가, 인접 층 재사용 |
| `scheduler_v20.py` | 로봇 배정, 병렬 안전 검사, 시간 계산 및 CSV 내보내기 |
| `geometry_v18.py` | 공통 STL slicing·등고선 생성과 경로 생성 fallback |
| `run_validation.py` | 선택 모델을 순서대로 생성·공식 검증하고 결과 집계 |
| `validate_official.py` | 동봉한 원본 공식 Validator API 실행 |
| `test_v20.py` | 경로 품질·재사용·좌표 정밀도·순서 변경 검사 |
| `WAAM_Validator-main/` | 변경하지 않은 공식 Validator v1.0.2 소스와 입력 |

## 2. 로컬에서 경로 생성부터 공식 검증까지 실행

Python 3.11 환경의 Windows PowerShell 기준입니다. v20 배포본을 둔 프로젝트 폴더에서 실행합니다.

```powershell
Set-Location .\v20_개선본\실행코드

py -3.11 -m venv .venv
$python = Join-Path (Get-Location) '.venv\Scripts\python.exe'
& $python -m pip install -r .\WAAM_Validator-main\requirements.lock -r .\requirements_extra.txt
& $python -B -m unittest test_v20 -v

$out = Join-Path (Get-Location) ('results_' + (Get-Date -Format 'yyyyMMdd_HHmmss'))
& $python -B -X utf8 .\run_validation.py --out $out --cases '01,02,03,04,05,06' --budget 300
```

`--out`에는 새 결과 폴더를 사용합니다. 기존 모델별 결과 폴더를 덮어쓰지 않습니다. 모델을 선택하려면 마지막 명령의 `--cases`만 변경합니다.

```powershell
# Test 05만 생성·검증
& $python -B -X utf8 .\run_validation.py --out .\results_test05 --cases '05' --budget 300

# CSV 생성만 수행: 공식 PASS 여부는 아직 확인되지 않음
& $python -B -X utf8 .\run_validation.py --out .\results_generate_only --cases '01' --budget 300 --generation-only
```

300초는 **모델 1개당 생성 제한**입니다. 설치·단위 테스트·공식 검증 시간을 포함한 명령 전체 경과 시간과 구분합니다. 05번의 공식 검증은 경로 생성보다 훨씬 오래 걸릴 수 있습니다. 실행 종료 후 `RESULTS.json`의 `generation_wall_s`, `within_budget`, 공식 `summary.status`를 함께 확인합니다.

## 3. Colab에서 실행

1. v20 배포본의 `실행코드/Colab_v20.ipynb`를 Google Colab에서 엽니다.
2. 업로드 셀에서 같은 폴더의 `WAAM_heuristic_v20_package.zip`을 업로드합니다.
3. 전체 셀을 순서대로 실행합니다. 의존성 설치는 생성 타이머 전에 수행합니다.
4. 모델별 생성 시간·Makespan·형상·충돌 결과를 확인합니다.
5. 마지막 셀에서 CSV와 공식 보고서를 포함한 결과 ZIP을 내려받습니다.

노트북은 CPU·메모리·실행 환경 정보를 `COLAB_HARDWARE.json`에 저장합니다. 같은 Colab 서비스라도 실제 CPU와 부하가 달라질 수 있으므로, 동일한 측정 조건인지 기록과 함께 비교합니다. 이 README의 로컬 생성 시간을 Colab 시간으로 대체해서 사용하지 않습니다.

## 4. 이미 생성된 CSV만 공식 검증

검증할 폴더에는 다음 세 파일이 있어야 합니다.

```text
my_job/
├── target.stl
├── config.yaml
└── trajectory.csv
```

v20 배포본의 `실행코드` 폴더에서 실행합니다.

```powershell
$python = Join-Path (Get-Location) '.venv\Scripts\python.exe'
$env:PYTHONPATH = Join-Path (Get-Location) 'WAAM_Validator-main\src'
& $python -B -X utf8 .\validate_official.py .\my_job

# 공식 Validator UI에서 결과·간트차트 확인
& $python -B -m waam_validator.cli ui .\my_job
```

## 5. 결과 파일 확인

```text
results_날짜_시간/
├── RESULTS.json
├── 01/
│   ├── target.stl
│   ├── config.yaml
│   ├── trajectory.csv
│   ├── generation.json
│   ├── generation.log
│   ├── validator.log
│   └── output/
│       └── 날짜_시간/
│           ├── summary.json
│           ├── validation_report.md
│           ├── robot_metrics.csv
│           ├── layer_metrics.csv
│           ├── collision_events.csv
│           ├── validation_inputs.json
│           └── run.log
└── 02/ ... 06/
```

| 파일 | 확인할 내용 |
| --- | --- |
| `trajectory.csv` | 로봇별 적층·이동·대기 일정 |
| `generation.json` | 생성 시간, 단면별 품질, 선택 스케줄, 입력 파일 해시 |
| `RESULTS.json` | 모델별 전체 생성 경과 시간·300초 여부·공식 결과 |
| `summary.json` | 최종 PASS/FAIL, Makespan, Reach, Collision, Shape |
| `layer_metrics.csv` | 최저 층 IoU와 실패 층을 포함한 층별 지표 |
| `validation_report.md` | 사람이 읽는 공식 검증 보고서 |

## 재현성과 적용 범위

- 최신 표는 v20 공식 검증 기록을 사용하며, 이전 v17 결과를 섞지 않습니다.
- 원본 STL·config와 공식 Validator 소스를 변경하지 않았습니다.
- 동봉한 공식 소스의 기준 ZIP SHA-256은 `95b0435907b4ee6b6e7bbdf5e984be9b23409108ce5aa30f8d8dfe30a4b9748f`입니다.
- 최종 판정은 공식 `PASS`와 세부 지표를 기준으로 하며, 생성 로그나 이미지 표시만으로 대체하지 않습니다.
- 이 검증은 계획 단계의 기하·속도·일정 조건을 대상으로 합니다. 실제 로봇 관절 자세, 열·용융풀·응력 등 물리 공정 전체를 모델링하지 않습니다.
