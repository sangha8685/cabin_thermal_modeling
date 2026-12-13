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

### 잔차 신경 상태 공간 모델 (`Residual NeuralStateSpace`)

```mermaid
flowchart LR
    X["state (1)<br/>x(k) : State_Norm"]
    U["input (4)<br/>Comp, PTC, Speed, Outdoor_Norm"]
    CAT["concat (5)<br/>[x(k) ; u(k)]"]

    subgraph MLP["Residual MLP"]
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
## 수식 모델링 및 상태공간 변환 과정

### 1. 출발점: 고전 선형 상태공간 모델

제어공학에서 가장 기본이 되는 연속 시간 선형 시불변(LTI) 상태공간 모델은 다음과 같습니다.

$$\dot{x}(t) = A x(t) + B u(t), \qquad y(t) = C x(t) + D u(t)$$

그러나 차량 실내 온도 시스템은 **외기 온도에 따른 히트펌프 효율(COP) 변화, 차속에 따른 대류 열손실 결합, 구동기 포화** 등 비선형성이 강해, 고정 행렬 $(A, B)$ 하나로는 넓은 운전 영역을 정확히 표현하기 어렵습니다.

---

### 2. 비선형 일반화 및 이산화 (Forward Euler 근사)

선형 행렬 항을 비선형 함수 $f(\cdot)$로 일반화하면 연속 시간 비선형 상태공간 모델이 됩니다.

$$\dot{x}(t) = f\big(x(t),\, u(t)\big), \qquad y(t) = h\big(x(t),\, u(t)\big)$$

이를 디지털 제어 주기 $T_s = 10\,\text{s}$로 이산화(Forward Euler 근사)하면, 다음 스텝 상태는 **현재 상태에 10초 동안의 변화량($\Delta x_k$)을 더하는 형태**가 됩니다.

$$x_{k+1} = x_k + T_s \cdot f(x_k, u_k)$$

---

### 3. 본 프로젝트의 적용 모델: 잔차 신경 상태공간 (Residual NSS)

미지의 비선형 열역학 항 $T_s \cdot f(x_k, u_k)$을 신경망으로 직접 대체하되, 물리적 안정성과 수치 미분 특성을 확보하기 위해 **출력 포화(`tanh` + `sat_scale`)와 잔차 스킵 연결**을 결합한 구조로 변환했습니다 (`s02_train_nss.m`).

$$x_{k+1} = x_k + s \cdot \tanh\!\big(f_\theta(x_k, u_k)\big), \qquad y_k = x_k$$

#### 상태·입력 벡터 및 정규화 (`s01_preprocess.m`)

단일 존 실내 온도를 상태로 두고, 제어 입력과 외란을 4차원 입력 벡터로 묶었습니다. 이때 온도 단위의 스케일 차이를 맞추고 데이터 누수를 막기 위해 **학습 데이터(`base_train`)의 평균($\mu$)·표준편차($\sigma$)만 사용**해 Z-score 정규화를 적용했습니다.

$$x_k = \frac{T_{\mathrm{cab},k} - \mu_x}{\sigma_x} \in \mathbb{R}^1, \qquad u_k = \begin{bmatrix} \mathrm{Comp}_k \\ \mathrm{PTC}_k \\ \mathrm{Speed}_k \\ \dfrac{T_{\mathrm{out},k} - \mu_{\mathrm{out}}}{\sigma_{\mathrm{out}}} \end{bmatrix} \in \mathbb{R}^4$$

#### 잔차 신경망 $f_\theta$ 및 활성화 함수 (`s02_train_nss.m`)

상태와 입력을 결합한 벡터 $z_k = [x_k;\, u_k] \in \mathbb{R}^5$를 입력받아 2층 MLP(은닉층 각 128노드, 총 학습 파라미터 17,409개)를 통과시킵니다.

$$f_\theta(x_k, u_k) = W_{\mathrm{out}}\,\phi\!\Big(W_2\,\phi\!\big(W_1 z_k + b_1\big) + b_2\Big) + b_{\mathrm{out}}$$

- **Swish 활성화 함수** $\phi(h) = \dfrac{h}{1 + e^{-h}}$: ReLU와 달리 전 구간이 매끄럽게 미분 가능해, 이후 기울기 기반 NMPC 최적화의 수렴 안정성에 유리합니다.
- **변화율 포화 계수 $s$ (`sat_scale`)**: $\tanh(\cdot) \in (-1, 1)$ 출력에 상수 배율을 곱해 1스텝(10초) 최대 변화량을 $(-s, s)$ 안으로 물리적으로 제한했습니다.

$$s = \frac{\left\lceil 1.1 \cdot \max_{\text{train}}|\Delta x_k| \cdot 100 \right\rceil}{100}$$

#### 단계별 변환 요약

| 단계 | 수식 형태 | 본 프로젝트에서의 변경 이유 |
| :--- | :--- | :--- |
| 고전 선형 SS | $\dot{x} = Ax + Bu$ | 외기·차속 비선형성과 COP 변동을 표현하기 어려움 |
| 직접 신경망 예측 | $x_{k+1} = F_\theta(x_k, u_k)$ | 현재 온도 유지(항등 사상)까지 학습해야 하며 외삽 시 발산 위험 |
| **Residual NSS (적용)** | $x_{k+1} = x_k + s \cdot \tanh(f_\theta(x_k, u_k))$ | Forward Euler 적분기 구조 내장, 변화율 물리 포화, `Swish`로 미분 가능성 확보 |

> **학습 손실 구성:** 1스텝 오차가 아닌 **`WindowSize = 100` (1,000초) 다중 스텝 자유 주행(Rollout) 오차**와 L2 가중치 감쇠(`Lambda = 1e-5`)를 함께 최소화해, 장기 폐루프 예측 시 누적 오차(Drift)가 커지는 것을 억제했습니다.

---

### 4. 폐루프 NMPC 정식화 (`s03_run_mpc.m`)

학습된 입력 $u_k$를 조작 변수($u_{\mathrm{MV},k}$)와 측정 외란($d_k$)으로 분리하여 예측 제어기에 연결했습니다.

$$u_{\mathrm{MV},k} = \begin{bmatrix} \mathrm{Comp}_k \\ \mathrm{PTC}_k \end{bmatrix}, \qquad d_k = \begin{bmatrix} \mathrm{Speed}_k \\ T_{\mathrm{out,norm},k} \end{bmatrix}$$

예측 지평 $N_p = 15$ ($150\,\text{s}$), 제어 지평 $N_c = 3$ ($30\,\text{s}$) 동안 다음 이차 비용 함수를 최소화하는 최적 제어 시퀀스를 매 스텝 산출합니다.

$$\min_{\{u_{\mathrm{MV},k+j}\}}\; \sum_{j=1}^{N_p} w_y^2 \big(y_{k+j} - r_{k+j}\big)^2 + \sum_{j=0}^{N_p-1} \sum_{i=1}^{2} \Big(w_{u,i}^2\, u_{i,k+j}^2 + w_{\Delta u,i}^2\, \Delta u_{i,k+j}^2\Big)$$

$$\text{s.t.}\quad \begin{aligned}
x_{k+j+1} &= f_{\mathrm{fast}}(x_{k+j}, u_{\mathrm{MV},k+j}, d_{k+j}), & y_{k+j} &= x_{k+j} \\
0.1 &\le \mathrm{Comp}_{k+j} \le 1.0, & 0.0 &\le \mathrm{PTC}_{k+j} \le 1.0 \\
-0.15 &\le \Delta \mathrm{Comp}_{k+j},\; \Delta \mathrm{PTC}_{k+j} \le 0.15 & (\Delta u_{k+j} &= 0,\;\; j \ge N_c)
\end{aligned}$$

- **목표값 정규화:** 섭씨 기준 목표 온도 $T_{\mathrm{ref}}$는 $r = (T_{\mathrm{ref}} - \mu_x)/\sigma_x$로 변환해 입력합니다.
- **가중치 의도:** $w_y = 12.0$, $w_u = [0.2,\; 1.5]$, $w_{\Delta u} = [0.15,\; 0.15]$로 설정해, 고효율 히트펌프(`Comp`)를 우선 사용하고 `PTC`는 부족한 열량만 보충하도록 유도했습니다.
- **연산 최적화:** $f_{\mathrm{fast}}$(`fastStateFcn`)는 위 $x_{k+1}$ 수식과 수학적으로 동일하되, 학습된 가중치를 `double` 행렬로 직접 추출해 `dlnetwork` 추론 오버헤드를 제거한 함수입니다.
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
