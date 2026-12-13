# Cabin-Thermal-NSS-MPC

Amesim 기반 EV 히트펌프 모델링 및 비선형 모델 예측 제어(NMPC)를 위한 MATLAB `idNeuralStateSpace` 기반 대리 모델 개발 프로젝트입니다.

## 프로젝트 진행 [25.12.23(화) ~ 26.04.03(금)]
- 히트펌프 세미나 [25.12.23, 25.12.30]
- Simcenter Amesim 교육 [26.01.16]
- 1D 히트펌프 모델 구축 및 캘리브레이션
- 캐빈 룸, PTC 히터 모델 구축
- 데이터 추출
- 데이터 전처리 및 학습
- Closed-loop MPC 수행

## 사용 프로그램
- Simcenter Amesim v2404 (1D 히트펌프 모델링 및 캘리브레이션, 데이터 추출)
- MATLAB R2026b (데이터 전처리, 모델 학습, Closed-loop MPC 검증)

> **참고:** 원본 시뮬레이션 데이터(`.csv`) 및 학습된 모델 파일(`.mat`)은 제외되었으며, 코드와 검증 결과 그래프만 포함합니다.

---

## 주요 결과

### 1. 오픈 루프 검증 (Free-Run Rollout)

#### 검증 세트(18개) Free-Run 예측 오차
![Validation RMSE](figures/val_rmse.png)

#### 섭씨(°C) 기준 Free-Run 비교 예시
![Rollout Compare](figures/val_rollout_degC.png)

| 평가 항목 | 결과 |
| :--- | :--- |
| 검증 시퀀스 수 | 18개 (원본 9개 × offset 증강 2배) |
| 평균 Free-Run RMSE | 0.827 °C |
| 최소 / 최대 RMSE | 0.669 °C / 1.019 °C |

---

### 2. Closed-loop MPC 추종 (`Val #8`)

**`Val #8` (`Outdoor: -9.0 °C`)** 시퀀스에서 4구간 복합 목표 궤적(급속 난방 `19.0 °C` → 에코 하향 `15.5 °C` → 램프 승온 `15.5 → 20.5 °C` → 안정화 `17.5 °C`)을 추종했습니다.

<img width="998" height="205" alt="image" src="https://github.com/user-attachments/assets/ea502309-4b81-4073-bd62-0aab1fde9c5b" />
<img width="1004" height="204" alt="image" src="https://github.com/user-attachments/assets/023687dd-4d5e-4b12-9787-a812633042b0" />
<img width="1004" height="226" alt="image" src="https://github.com/user-attachments/assets/5f6d9db4-2d05-4baa-8d27-4da56ad896c4" />

| 평가 항목 | 결과 |
| :--- | :--- |
| 검증 시퀀스 | `Val #8` (`Outdoor: -9.0 °C`) |
| 동적 궤적 추종 RMSE (`150 ~ 1800 s`) | `___ °C` *(콘솔 출력값 기입)* |
| 평균 1스텝 연산 시간 | `~22.9 ms` (`Ts = 10 s` 대비 실시간성 확보) |
| 가중치 추출 정합성 오차 | `7.05e-09` ~ `2.72e-08` (`predict` 대비) |

* **제어 전략 구현 확인:** 고효율의 히트펌프 시스템(`Comp`)이 `1.0`으로 우선 구동되고, `PTC`는 `0.0 ~ 0.65` 범위에서 부족한 열량만 보충하며 급락 구간(`450 s`, `1350 s`)에서 선제적으로 꺼집니다.
* **일시적 오버슈트 (`320 s`, `1220 s`):** PTC 히터 가동에 의한 온도 오버슈트 현상으로 보완이 필요합니다.
---
## 모델 및 제어 아키텍처

### 1. 잔차 신경 상태 공간 모델 (`Residual idNeuralStateSpace`)

```mermaid
flowchart TB
    X["state (1)<br/>x(k) : State_Norm"]
    U["input (4)<br/>Comp, PTC, Speed, Outdoor_Norm"]
    CAT["concat (5)<br/>[x(k) ; u(k)]"]

    subgraph MLP["Residual MLP (총 17,409 params)"]
        FC1["fc1 (128) · 768 params"]
        SW1["swish1"]
        FC2["fc2 (128) · 16,512 params"]
        SW2["swish2"]
        FCO["fc_out (1) · 129 params"]
        TANH["tanh_out [-1, 1]"]
        SAT["sat (scalingLayer)<br/>Scale = sat_scale"]

        FC1 --> SW1 --> FC2 --> SW2 --> FCO --> TANH --> SAT
    end

    ADD(("addition<br/>(+)"))
    XNEXT["x(k+1) : State_Norm"]

    X --> CAT
    U --> CAT
    CAT --> FC1
    SAT --> ADD
    X -->|"Residual Skip"| ADD
    ADD --> XNEXT
```

### 2. 전체 파이프라인 및 폐루프 NMPC 연결 구조

```mermaid
flowchart TB
    subgraph PIPE["모델 생성 및 경량화"]
        S1["s01_preprocess.m<br/>5 s → 10 s (offset ×2) · Z-score 정규화"]
        S2["s02_train_nss.m<br/>Residual NSS · Adam · WindowSize = 100"]
        S3["s03_run_mpc.m (가중치 추출)<br/>double 행렬 → fastStateFcn(x, u)"]

        S1 --> S2 --> S3
    end

    subgraph LOOP["폐루프 NMPC 제어 루프 (Ts = 10 s)"]
        REF["목표 궤적 T_ref (°C)<br/>Z-score 변환"]
        MD["측정 외란 MD<br/>Speed, Outdoor_Norm"]
        MPC["nlmpc 최적화기<br/>Np = 15 (150 s), Nc = 3<br/>Comp [0.1~1.0], PTC [0.0~1.0]<br/>Rate: ±0.15 / step"]
        PLANT["가상 플랜트<br/>x(k+1) = fastStateFcn(x(k), u(k))"]
        OUT["실내 온도 T_cabin (°C)<br/>역정규화 출력"]

        REF -->|"y_ref_preview"| MPC
        MD -->|"md_preview"| MPC
        MPC -->|"mv_opt (Comp, PTC)"| PLANT
        MD -->|"MD(k)"| PLANT
        PLANT -->|"x(k+1) 피드백"| MPC
        PLANT --> OUT
    end

    S3 -->|"Model.StateFcn"| MPC
    S3 -.->|"동일 모델로 상태 갱신"| PLANT
```

---
## 폴더 구조

```text
cabin-thermal-nss-mpc/
├── src/
│   ├── s01_preprocess.m 
│   ├── s02_train_nss.m   
│   └── s03_run_mpc.m   
├── data/                    
├── models/                   
└── README.md
