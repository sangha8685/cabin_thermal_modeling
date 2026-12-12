# Cabin-Thermal-NSS-MPC

MATLAB `idNeuralStateSpace` 기반 차량 실내 온도 동특성 모델링 및 MPC용 상태 함수(`stateFcn.m`) 생성 프로젝트입니다.

> **참고:** 원본 시뮬레이션 데이터(`.csv`, `.mat`, 모델 파일)는 제외되었으며, 코드와 검증 결과 그래프만 포함합니다.

---

## 주요 결과

### 검증 세트(18개) Free-Run 예측 오차
![Validation RMSE](figures/val_rmse.png)

### 섭씨(°C) 기준 자유 주행(Free-Run) 비교 예시
![Rollout Compare](figures/val_rollout_degC.png)

| 평가 항목 | 결과 |
| :--- | :--- |
| 검증 시퀀스 수 | 18개 (원본 9개 × offset 증강 2배) |
| 평균 Free-Run RMSE | <!-- 학습 후 예: 0.XX °C 로 기입 --> |
| 최소 / 최대 RMSE | <!-- 학습 후 예: 0.XX °C / 0.XX °C 로 기입 --> |
<img width="998" height="227" alt="image" src="https://github.com/user-attachments/assets/a3754661-ce8a-49e1-92db-6647875cbae0" />

<img width="1004" height="226" alt="image" src="https://github.com/user-attachments/assets/cd559e5a-dd64-4ae0-acf3-b829ff8baff0" />

<img width="1004" height="226" alt="image" src="https://github.com/user-attachments/assets/5f6d9db4-2d05-4baa-8d27-4da56ad896c4" />

---

## 폴더 구조

```text
cabin-thermal-nss-mpc/
├── src/
│   ├── s01_preprocess.m      # CSV 로드, 10초 다운샘플링·증강, Z-score 정규화
│   ├── s02_train_nss.m       # NSS 모델 학습, Free-run 검증, 그래프·stateFcn 저장
│   └── s03_run_mpc.m         # MPC 제어 시뮬레이션 (추후 추가)
├── generated/
│   └── stateFcn.m            # generateMATLABFunction으로 생성된 상태 전이 함수
├── figures/
│   ├── val_rmse.png          # 검증 세트별 RMSE 막대그래프
│   └── val_rollout_degC.png  # 실제 vs 예측 실내 온도 비교 그래프
├── data/                     # (.gitignore 제외) raw/*.csv, processed/*.mat
├── models/                   # (.gitignore 제외) 학습 완료 .mat 파일
├── .gitignore
└── README.md
```

---

## 요구 환경

* **MATLAB:** <!-- 사용 버전 기입 (MATLAB 명령 창에 version 입력) -->
* **필수 툴박스:**
  * System Identification Toolbox (`idNeuralStateSpace`, `nlssest`, `iddata`, `compare`)
  * Deep Learning Toolbox (`dlnetwork`, `layerGraph`, `swishLayer`)
* **선택 툴박스:**
  * Model Predictive Control Toolbox
  * Control System Toolbox
---

## 실행 방법

1. 원본 CSV 5개(`comp.csv`, `ptc.csv`, `speed.csv`, `outdoor.csv`, `x.csv`)를 `data/raw/`에 배치합니다.
2. 전처리 스크립트를 실행합니다. (`Dataset_10s_Zscore_D2only.mat` 생성)
   ```matlab
   run('src/s01_preprocess.m')
   ```
3. 학습 및 검증 스크립트를 실행합니다. (모델 저장, `figures/*.png` 갱신, `stateFcn.m` 생성)
   ```matlab
   run('src/s02_train_nss.m')
   ```

---

## 데이터 및 모델 요약

### 데이터 전처리
| 항목 | 설정 |
| :--- | :--- |
| 원본 시퀀스 | 45개 (5초 간격, 0~10,000초) |
| 다운샘플링·증강 | 10초 간격(`Ts = 10 s`), `offset = 1, 2` 적용 → **90개** |
| Train / Val 분할 | **72 : 18** (원본 시퀀스 단위 80:20 분할로 쌍둥이 누수 방지) |
| 외기온도(`outdoor.csv`) | 시퀀스별 상수, `-20 ~ 0°C` (평균 `-9.31°C`, 표준편차 `6.09°C`) |
| 정규화 | `Comp`, `PTC`, `Speed`: `[0, 1]` 유지 / `Outdoor`, `X`: Train 기준 Z-score |

### 모델 구조 및 학습 설정
* **상태(1개):** 정규화된 실내 온도 `State_Norm`
* **입력(4개):** `Comp`, `PTC`, `Speed`, `Outdoor`(정규화)
* **네트워크:** 잔차 구조 $x_{k+1} = x_k + s \cdot \tanh(\text{MLP}(x_k, u_k))$
  * 은닉층: `FC(128) → Swish → FC(128) → Swish → FC(1) → tanh → scalingLayer`
  * Saturation Scale($s$): 학습 데이터 10초 최대 $|\Delta x_{\text{norm}}|$ 기준 10% 여유 자동 산출
* **학습 옵션:** `adam`, `MaxEpochs = 800`, `WindowSize = 100`(1,000초), `NumWindowFraction = 0.25`, `Lambda = 1e-5`, `LearnRate = 0.002`
