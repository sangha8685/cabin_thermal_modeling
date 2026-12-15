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
- Simcenter Amesim v2404 (1D 히트펌프 모델링 및 캘리브레이션, 학습 데이터 생성)
- MATLAB R2026b (데이터 전처리, 모델 학습)

---

## 🧠 모델링 방법론 (Modeling Methodology)

본 프로젝트는 차량 실내 열관리 시스템(Cabin Thermal Management)의 동적 거동을 정밀하게 예측하기 위해 **물리 기반 모델(White-Box)**, **순수 신경망 모델(Black-Box)**, 그리고 두 접근법을 결합한 **하이브리드 모델(Grey-Box)**을 순차적으로 설계하고 비교했습니다.

* **상태 변수 ($x_k$):** Z-score 정규화된 차량 실내 온도 ($T_{\mathrm{cab}}$)
* **입력 및 외란 벡터 ($u_k$):** $u_k = [\mathrm{Comp}_k,\, \mathrm{PTC}_k,\, \mathrm{Speed}_k,\, T_{\mathrm{out},k}]^T$ (컴프레서, PTC 히터, 차속, 외기 온도, 샘플링 주기 $\Delta t = 10\text{ s}$)

### 1. Pure 1-RC Model (Physics-Based / White-Box)
열역학 제1법칙(에너지 보존 법칙)과 **집중용량법(Lumped Capacitance Method)**에 기반한 선형 물리 모델입니다. 차량 실내 공간 전체를 단일 열용량($C_{\mathrm{cab}}$) 노드로 가정하며, 직접 측정이 어려운 $C_{\mathrm{cab}}$과 등가 열저항($R_{\mathrm{eq}}$)은 집중 파라미터($\alpha, \beta_1, \beta_2$)로 재매개변수화하여 학습 데이터로부터 최소제곱법(Least Squares)으로 식별했습니다.

$$T_{k+1} = T_k + \alpha(T_{\mathrm{out},k} - T_k) + \beta_1 \mathrm{Comp}_k + \beta_2 \mathrm{PTC}_k$$

* **특징 및 한계:** 열평형 복원력 항($\alpha(T_{\mathrm{out},k} - T_k)$)이 명시되어 있어 미학습 외삽 구간에서도 발산하지 않는 물리적 안정성을 보장합니다. 그러나 차체·내장재의 다중 열관성(2-RC 이상 축열 효과), 차속에 따른 강제 대류 열전달 계수 변화, 구동기 비선형 효율을 반영하지 못해 구조적 편향(Model Mismatch)이 발생합니다.

### 2. Pure ResNSS Model (Residual Neural State-Space / Black-Box)
물리 방정식 없이 데이터만으로 시스템 동역학을 학습하는 비선형 상태공간 신경망 모델입니다. 다음 상태 $x_{k+1}$를 직접 예측할 때 발생하는 장기 누적 오차(Drift)를 줄이기 위해 한 스텝의 상태 변화량($\Delta x$)만 근사하는 잔차 전이 구조를 적용했습니다.

$$x_{k+1} = x_k + f_{\mathrm{MLP}}(x_k, u_k; \theta)$$

* **특징 및 한계:** 비선형 대류 및 구동기 특성을 데이터로부터 유연하게 포착하지만, 지배 방정식이 내장되어 있지 않아 장시간 Free-Run 예측이나 학습 분포 외 구간에서 미세 편향이 누적될 수 있습니다.

### 3. Grey-Box Model (Physics-Informed Residual Hybrid)
**1-RC 물리 모델의 구조적 안정성**과 **신경망의 비선형 표현력**을 결합한 하이브리드 상태공간 모델입니다. 1-RC 선형 백본이 전체 열전달의 1차 지배 거동을 먼저 예측하고, 잔차 MLP($f_{\mathrm{res}}$)는 **1-RC 모델이 설명하지 못한 미모델링 동역학(Unmodeled Dynamics)만을 보정**하도록 설계했습니다.

$$x_{k+1} = \underbrace{(W_{\mathrm{phys}} z_k + b_{\mathrm{phys}})}_{\text{1-RC Linear Backbone}} + \underbrace{f_{\mathrm{res}}(z_k; \theta)}_{\text{Residual MLP}}, \quad z_k = \begin{bmatrix} x_k \\ u_k \end{bmatrix}$$

* **설계 이점:** 신경망이 전체 온도 변화량 대신 이미 1차 물리 예측이 끝난 뒤 남는 **영점 중심화된(Zero-centered) 잔차 오차**만 학습하므로 학습 난이도와 과적합이 크게 줄어들며, 물리 백본이 기본 열평형 거동을 지지해 높은 일반화 성능을 확보합니다.

### 모델 아키텍처 요약

| 구분 | Pure 1-RC (White-Box) | Pure ResNSS (Black-Box) | Grey-Box (Hybrid) |
| :--- | :--- | :--- | :--- |
| **상태 전이 수식** | $T_k + \Delta T_{\mathrm{phys}}$ | $x_k + f_{\mathrm{MLP}}(x_k, u_k)$ | $x_{\mathrm{phys}}(x_k, u_k) + f_{\mathrm{res}}(x_k, u_k)$ |
| **핵심 원리** | 집중용량법 기반 1-노드 열회로 | 데이터 기반 상태 변화량 근사 | 1-RC 물리 백본 + 미모델링 잔차 학습 |
| **포착 가능 물리** | 1차 열평형, 선형 구동기 이득 | 비선형 대류·효율·열관성 (암묵적) | 1차 열평형(명시적) + 고차 비선형성(잔차) |
| **외삽 안정성** | 매우 높음 | 낮음 (장기 드리프트 위험) | 높음 (물리 백본이 기본 거동 지지) |

---

## 📊 주요 결과 (Key Results)

### 1. 정량적 예측 성능 비교 (Open-Loop Free-Run RMSE)
단기 1-스텝 오차가 아닌 모델의 장기 안정성을 평가하기 위해, 초기 상태 이후 센서 보정 없이 10,000초(1,000 steps) 연속으로 자율 예측하는 **Free-Run 시뮬레이션**을 수행했습니다. 학습에 전혀 사용되지 않은 미학습 테스트 시퀀스(`Val #2–#18`, 총 17개 케이스)에서의 평균 RMSE는 다음과 같습니다.

| 평가 항목 | Pure 1-RC (Physics) | Pure ResNSS (Black-Box) | **Grey-Box (1-RC + MLP)** | 개선율 (vs. 1-RC / ResNSS) |
| :--- | :---: | :---: | :---: | :---: |
| **대표 시퀀스 (`Val #2`) RMSE** | $2.10\,^\circ\mathrm{C}$ | $1.37\,^\circ\mathrm{C}$ | **$0.92\,^\circ\mathrm{C}$** | **-56.2% / -32.8%** |
| **전체 미학습 세트 (`N=17`) 평균 RMSE** | $2.74\,^\circ\mathrm{C}$ | $1.39\,^\circ\mathrm{C}$ | **$0.92\,^\circ\mathrm{C}$** | **-66.4% / -33.8%** |

### 2. 주요 분석 및 인사이트

![Free-Run Trajectory Comparison](figures/Fig1_FreeRun_Trajectory.png)

* **장기 동적 궤적 추종 및 오차 억제 (`Fig 1`):**
  * **Pure 1-RC**는 차체 축열 효과와 차속 대류 손실의 부재로 인해 급가열 구간에서 큰 오버슈트를 보이고 정상상태 편향이 지속됩니다.
  * **Pure ResNSS**는 전반적인 추세는 따라가나 외란이 급변하는 변곡점에서 과소예측(Under-prediction) 오차가 발생합니다.
  * **Grey-Box**는 10,000초 연속 Free-Run 환경에서도 누적 오차(Drift) 없이 실제 온도를 정밀하게 추종하며, 대부분의 시간 구간에서 예측 오차를 **$\pm 1\,^\circ\mathrm{C}$ 이내**로 유지합니다.

![Unseen Validation RMSE Summary](figures/Fig2_Validation_RMSE.png)

* **미학습 주행·외기 조건에서의 일반화 성능 (`Fig 2`):**
  * 외기 온도와 차속 프로파일이 서로 다른 17개의 미학습 시퀀스 전반에서 **Grey-Box 모델이 가장 낮은 평균 RMSE($0.92\,^\circ\mathrm{C}$)와 가장 좁은 편차**를 기록했습니다. 이는 물리 법칙을 신경망 구조의 귀납 편향(Inductive Bias)으로 결합하는 방식이 데이터 기반 단독 모델의 과적합을 효과적으로 억제함을 보여줍니다.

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
