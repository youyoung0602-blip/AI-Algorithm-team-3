# 다중 로봇 WAAM 알고리즘 프로젝트

STL 형상의 적층 경로를 생성하고 로봇의 작업 배정·이동·대기 일정을 계산합니다. 현재 최종 실행 버전은 **v22**입니다.

## 자료 분류

| 카테고리 | 위치 | 내용 |
| --- | --- | --- |
| 최종 보고서 | [validator/README.md](validator/README.md) | 모델별 결과·검증 화면·Colab 시간·플로우차트 |
| v22 실행 코드 | [releases/v22/실행코드](releases/v22/실행코드) | 공통 진입점, 경로 생성, 스케줄러, 검증 실행 및 의존성 |
| v22 최종 CSV | [releases/v22/CSV_최종](releases/v22/CSV_최종) | 01~06번 입력, CSV, 생성·공식 검증 기록 |
| v22 비교·검증 요약 | [releases/v22/비교결과](releases/v22/비교결과) | Makespan 비교, 결과 JSON, 적층 선분 대조 |
| Colab 실행 | [colab/v22](colab/v22) | 실행 노트북, 업로드 ZIP, 사용 방법 |
| 입력 모델 | [data/input_models](data/input_models) | 로컬 test 폴더의 모델별 입력 자료 |
| 이전 테스트 자료 | [data/legacy_test_data](data/legacy_test_data) | 로컬 test_data 폴더 보관본 |
| v18 이전 실험 | [archive/v18](archive/v18) | 이전 실행 코드·CSV·검증 요약 |
| 기존 Validator·PPO 실험 | [archive/legacy_validator](archive/legacy_validator) | 로컬 validator 폴더 보관본. 최종 v22 실행 자료와 구분 |

## v22 실행

간편 실행은 `colab/v22`의 노트북과 함께 제공되는 ZIP을 사용합니다. 로컬 실행은 `releases/v22/실행코드`의 README를 참고합니다. 코드·입력·공식 Validator의 상대 경로 구조를 유지했습니다.

`geometry_v21.py`, `scheduler_v20.py`, `geometry_v18.py`는 v22가 사용하는 공통 모듈이므로 포함합니다. 별도 실험 폴더인 **v19_개선본, v20_개선본, v21_98.1검증은 이번 업로드에서 제외**했습니다.

기존 원격 `test/` 및 `validator/` 자료는 유지합니다. 과거 결과와 최종 결과를 혼동하지 않도록 v22 재현에는 위 `releases/v22` 또는 `colab/v22`를 사용합니다. 보관본의 기존 설명·파일 목록은 당시 기록입니다.

## 파일 대조

[FILE_CATALOG.json](FILE_CATALOG.json)에 원본 위치, 분류 위치, 크기, SHA-256을 기록했습니다. 실행 캐시와 Git 내부 파일은 업로드하지 않았습니다.
