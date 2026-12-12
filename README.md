# Cabin-Thermal-NSS-MPC
---
MATLAB `idNeuralStateSpace` 기반 차량 실내 온도 동특성 모델링 및 **폐루프 비선형 모델 예측 제어(NMPC)** 검증 프로젝트입니다.

> **참고:** 원본 시뮬레이션 데이터(`.csv`) 및 학습된 모델 파일(`.mat`)은 제외되었으며, 코드와 검증 결과 그래프만 포함합니다.

---

## 주요 결과

### 1. 오픈 루프 검증 (Free-Run Rollout)

#### 검증 세트(18개) Free-Run 예측 오차
![Validation RMSE](figures/val_rmse.png)

#### 섭씨(°C) 기준 자유 주행(Free-Run) 비교 예시
![Rollout Compare](figures/val_rollout_degC.png)

| 평가 항목 | 결과 |
| :--- | :--- |
| 검증 시퀀스 수 | 18개 (원본 9개 × offset 증강 2배) |
| 평균 Free-Run RMSE | 0.827 °C |
| 최소 / 최대 RMSE | 0.669 °C / 1.019 °C |

<img width="998" height="205" alt="image" src="https://github.com/user-attachments/assets/ea502309-4b81-4073-bd62-0aab1fde9c5b" />
<img width="1004" height="204" alt="image" src="https://github.com/user-attachments/assets/023687dd-4d5e-4b12-9787-a812633042b0" />
<img width="1004" height="226" alt="image" src="https://github.com/user-attachments/assets/5f6d9db4-2d05-4baa-8d27-4da56ad896c4" />

---

### 2. 폐루프 NMPC 추종 결과 (`Val #8`)

학습 데이터 평균 외기 온도와 가장 가까운 **`Val #8` (`Outdoor: -9.0 °C`, 실제 온도 범위 `-9.0 ~ 26.2 °C`)** 시퀀스에서 4구간 복합 목표 궤적(급속 난방 `19.0 °C` → 에코 하향 `15.5 °C` → 램프 승온 `15.5 → 20.5 °C` → 안정화 `17.5 °C`)을 추종했습니다.

![Closed-loop NMPC Dynamic Tracking](figures/nmpc_val8_tracking.png)

| 평가 항목 | 결과 |
| :--- | :--- |
| 검증 시퀀스 | `Val #8` (`Outdoor: -9.0 °C`) |
| 동적 궤적 추종 RMSE (`150 ~ 1800 s`) | `___ °C` *(콘솔 출력값 기입)* |
| 평균 1스텝 연산 시간 | `~22.9 ms` (`Ts = 10 s` 대비 실시간성 확보) |
| 가중치 추출 정합성 오차 | `7.05e-09` ~ `2.72e-08` (`predict` 대비) |

* **제어 전략 구현 확인:** 고효율 압축기(`Comp`)가 대부분 `1.0`으로 우선 구동되고, `PTC`는 `0.0 ~ 0.65` 범위에서 부족한 열량만 보충하며 목표 급락 구간(`450 s`, `1350 s`)에서 선제적으로 꺼집니다.
* **일시적 오버슈트 (`320 s`, `1220 s`):** 차속(`Speed`) 외란 변화 및 예측 지평(`150 s`) 내 선제 보상에 따른 `0.5 °C` 이내의 작은 편차입니다.

---

## 폴더 구조

```text
cabin-thermal-nss-mpc/
├── src/
│   ├── s01_preprocess.m      # CSV 로드, 10초 다운샘플링·증강, Z-score 정규화
│   ├── s02_train_nss.m       # NSS 모델 학습, Free-run 검증, 그래프·모델 저장
│   └── s03_run_mpc.m         # fastStateFcn 기반 폐루프 NMPC 시뮬레이션 및 시각화
├── figures/
│   ├── val_rmse.png          # 검증 세트별 RMSE 막대그래프
│   ├── val_rollout_degC.png  # 실제 vs 예측 실내 온도 비교 그래프
│   └── nmpc_val8_tracking.png# 폐루프 NMPC 동적 궤적 추종 결과 그래프
├── data/                     # (.gitignore 제외) raw/*.csv, processed/*.mat
├── models/                   # (.gitignore 제외) 학습 완료 .mat 파일
├── .gitignore
└── README.md
