# Cabin Thermal Modeling: 1-RC vs. ResNSS vs. Grey-Box

학부 인턴십 기간 중 수행한 전기차 열관리 시스템 모델링 프로젝트입니다. Simcenter Amesim으로 구축한 히트펌프-캐빈 모델을 바탕으로 Model Predicted Control(MPC)에 활용할 수 있는 Neural State-Space 기반 대리 모델(Surrogate Model)을 개발했습니다.

## ⏰ 프로젝트 진행 [25.12.23(화) ~ 26.04.03(금)]
- 히트펌프 세미나 [25.12.23, 25.12.30]
- Simcenter Amesim 교육 [26.01.16]
- 1D 히트펌프 모델 구축 및 캘리브레이션
- 캐빈 룸, PTC 히터 모델 구축
- 데이터 추출
- 데이터 전처리 및 학습

## 🖱️ 사용 프로그램
- Simcenter Amesim v2404 (1D 히트펌프 모델링 및 캘리브레이션, 학습 데이터 생성)
- MATLAB R2026b (데이터 전처리, 모델 학습)

## 🧠 모델링 방법론 (Modeling Methodology)

본 프로젝트는 차량 실내 열관리 시스템의 동적 거동을 정밀하게 예측하기 위해 물리 기반 모델(White-Box)과 순수 신경망 모델(Black-Box), 두 접근법을 결합한 하이브리드 모델(Grey-Box)을 순차적으로 설계하고 비교했습니다.

* **상태 변수 ($x_k$):** $x_k = T_{\mathrm{k}}$ (차량 실내 온도) 
* **입력 벡터 ($u_k$):** $`u_k = [\mathrm{Comp}_k,\, \mathrm{PTC}_k]^T`$ (컴프레서 RPM, PTC 히터 Duty Cycle)
* **외란 벡터 ($d_k$):** $`d_k = [T_{\mathrm{amb},k},\, d_k]^T`$ (외기 온도, 차속)
* **샘플링 주기 ($\Delta t$):** $\Delta t = 10\text{ s}$

### 1. 1-RC Model (Physics-Based / White-Box)
열역학 제1법칙인 에너지 보존 법칙과 Lumped Capacitance Method에 기반한 선형 물리 모델입니다. 차량 실내 전체를 단일 열용량으로 두고 외기와의 열교환을 단일 등가 열저항($R_{\mathrm{eq}}$)으로 모델링 했습니다. 상수 항 $\alpha, \beta_1, \beta_2$는 학습 데이터로부터 Least Squares Method로 도출했습니다.

$$T_{k+1} = T_k + \alpha(T_{\mathrm{amb},k} - T_k) + \beta_1 \mathrm{Comp}_k + \beta_2 \mathrm{PTC}_k$$

* **특징 및 한계:** 외기와의 열관류 항 $$\alpha(T_{\mathrm{amb},k} - T_k)$$ 이 명시되어 있어 내외기 온도 차에 의한 열전달을 모델링 합니다. 차체의 다중 열관성(2-RC 이상), 차속 변화에 따른 대류 열전달 계수 변화 등을 반영하지 못하는 한계가 있습니다.

### 2. ResNSS Model (Residual Neural State-Space / Black-Box)
물리 방정식을 가정하지 않고 데이터로부터 시스템의 상태 전이를 학습하는 Neural State-Space 모델입니다. 차량 실내는 열관성이 커서 인접 스텝 간 온도 변화량($\Delta T_k$)이 전체 운전 온도 범위에 비해 매우 작습니다. 따라서 전체 상태($T_{k+1}$)를 직접 예측하면 신경망이 현재 온도($T_k$)를 그대로 재현하는 항등 매핑까지 함께 학습해야 하는 비효율이 발생하고, 전체 온도 범위와 한 스텝 변화량 간의 스케일 차이로 인해 예측 오차도 커집니다. 이를 줄이고자 한 스텝 동안의 상태 증분($\Delta T_k = T_{k+1} - T_k$)만 학습하는 잔차 전이 구조를 적용했습니다.

$$T_{k+1} = T_k + f_{\mathrm{MLP}}(T_k, u_k, d_k)$$

* **특징 및 한계:** 차속($v_k$)에 따른 강제 대류 열전달 계수 변화나 구동부 비선형성 등 1-RC 모델이 포착하지 못하는 비선형 거동을 데이터로부터 직접 학습할 수 있습니다. 다만 에너지 보존이나 안정성 제약(예: 국소 수축 조건 $\left\vert{}1 + \partial f_{\mathrm{MLP}}/\partial T_k\right\vert{} < 1$)이 명시되지 않아, 장시간 Free-Run 예측에서 자기회귀 피드백에 의해 오차가 누적될 수 있으며 학습 분포 외(OOD) 구간에서는 비물리적 거동이나 발산이 발생할 수 있습니다.

### 3. Grey-Box Model (Physics-Aware Residual MLP)
1-RC 물리 모델의 구조적 안정성과 신경망의 비선형 표현력을 결합한 하이브리드 상태공간 모델입니다. 1-RC 선형 모델이 전체 열전달의 거동을 먼저 예측하고, 잔차 MLP($f_{\mathrm{res}}$)는 1-RC 모델이 설명하지 못한 Unmodeled Dynamics만을 보정하도록 설계했습니다.

$$T_{k+1} = \underbrace{f_{\mathrm{1-RC}}(T_k, u_k, T_{amb,k})}_{\text{1-RC Linear Backbone}} + \underbrace{f_{\mathrm{res}}(T_k, u_k, d_k)}_{\text{Residual MLP}}$$

* **특징 및 한계:** 신경망이 전체 온도 변화량 대신 이미 1차 물리 예측이 끝난 뒤 남는 잔차만 학습하므로 학습 난이도와 과적합이 줄어들며, 1-RC 모델이 기본 열평형 거동을 지지해 높은 미학습 구간에서도 성능을 확보할 수 있습니다.

### 모델 아키텍처 요약

| 구분 | 1-RC (White-Box) | ResNSS (Black-Box) | Grey-Box (Hybrid) |
| :--- | :--- | :--- | :--- |
| **상태 전이** | $T_k + \Delta T_{\mathrm{phys}}$ | $T_k + f_{\mathrm{MLP}}(T_k, u_k)$ | $T_{\mathrm{phys}}(T_k, u_k,T_{amb,k}) + f_{\mathrm{res}}(T_k, u_k)$ |
| **특징** | 집중용량법 기반 열회로 | 데이터 기반 상태 변화량 근사 | 1-RC 물리 백본 + 미모델링 잔차 학습 |
| **물리 기반** | 1차 열평형, 선형 구동기 이득 | 비선형 대류, 열관성 등 | 1차 열평형 + 고차 비선형성 |
| **외삽 안정성** | 매우 높음 | 낮음 | 높음 |

---

## 📊 주요 결과 (Key Results)

### 1. 정량적 예측 성능 비교 (Open-Loop Free-Run RMSE)
1 step 오차가 아닌 모델의 장기 안정성을 평가하기 위해, 초기 상태 이후 센서 보정 없이 10,000초(1,000 steps) 연속으로 자율 예측하는 Free-Run 시뮬레이션을 수행했습니다. 학습에 전혀 사용되지 않은 미학습 테스트 시퀀스(`Val #2–#18`, 총 17개 케이스)에서의 평균 RMSE는 다음과 같습니다.

| 평가 항목 | 1-RC (Physics) | ResNSS (Black-Box) | **Grey-Box (1-RC + MLP)** | 개선율 (vs. 1-RC / ResNSS) |
| :--- | :---: | :---: | :---: | :---: |
| **대표 시퀀스 (`Val #2`) RMSE** | $2.10\^\circ\mathrm{C}$ | $1.37\^\circ\mathrm{C}$ | **$0.92\^\circ\mathrm{C}$** | **-56.2% / -32.8%** |
| **전체 미학습 세트 (`N=17`) 평균 RMSE** | $2.74\^\circ\mathrm{C}$ | $1.39\^\circ\mathrm{C}$ | **$0.92\^\circ\mathrm{C}$** | **-66.4% / -33.8%** |

### 2. 주요 분석 및 인사이트

<img width="2934" height="1690" alt="Fig1_FreeRun_Trajectory" src="https://github.com/user-attachments/assets/39e6388c-a06d-4031-bbfe-946e0f5327a0" />

* **장기 동적 궤적 추종 및 오차 억제 (`Fig 1`):**
  * **1-RC**는 차체 축열 효과와 차속에 따른 대류 열전달 계수를 반영하지 못해 가열 구간에서 큰 오버슈트를 보이고 편향이 지속됩니다.
  * **ResNSS**는 전반적인 추세는 따라가나 외란이 급변하는 변곡점에서 과소예측(Under-prediction) 오차가 발생합니다.
  * **Grey-Box**는 10,000초 연속 Free-Run 환경에서도 누적 오차(Drift) 없이 실제 온도를 정밀하게 추종하며, 대부분의 시간 구간에서 예측 오차를 $\pm 1\,^\circ\mathrm{C}$ 이내로 유지합니다.

<img width="1646" height="1353" alt="Fig2_Validation_RMSE" src="https://github.com/user-attachments/assets/cf1a9392-155c-4af1-b368-d21df82e168c" />

* **미학습 주행·외기 조건에서의 일반화 성능 (`Fig 2`):**
  * 외기 온도와 차속 프로파일이 서로 다른 17개의 미학습 시퀀스에서 Grey-Box 모델이 가장 낮은 평균 RMSE($0.92\,^\circ\mathrm{C}$)와 가장 좁은 편차를 기록했습니다. 이는 물리 모델이 예측의 뼈대(기준점) 역할을 수행함으로써, 데이터 기반 단독 모델(ResNSS)의 과적합을 효과적으로 억제함을 보여줍니다.
