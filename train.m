clc; clear;
rng(0); % 재현성을 위한 시드 고정

%% 1. 전처리 데이터셋 불러오기 (outdoor.csv 반영본)
load("Dataset_10s_Zscore_D2only.mat"); % U_train, X_train, U_val, X_val, norm_stats, Ts_target
Ts = Ts_target; % 10초

% 불러온 데이터에 outdoor.csv가 정상 반영·정규화됐는지 확인
all_out_train = cell2mat(cellfun(@(t) t.Outdoor, U_train', 'UniformOutput', false));
fprintf('Outdoor 기준: 평균 %.2f°C, 표준편차 %.2f°C\n', norm_stats.out_mean, norm_stats.out_std);
fprintf('X 기준:       평균 %.2f°C, 표준편차 %.2f°C\n', norm_stats.x_mean, norm_stats.x_std);
fprintf('U_train Outdoor(정규화): %.2f ~ %.2f (복원: %.2f ~ %.2f°C)\n', ...
    min(all_out_train), max(all_out_train), ...
    min(all_out_train)*norm_stats.out_std + norm_stats.out_mean, ...
    max(all_out_train)*norm_stats.out_std + norm_stats.out_mean);

%% 2. 모델 구조 정의 (상태 1개: T_cabin, 입력 4개: Comp, PTC, Speed, Outdoor)
obj = idNeuralStateSpace(1, NumInput=4, Ts=Ts);

lgraph = layerGraph();
lgraph = addLayers(lgraph, featureInputLayer(1, Name="state"));
lgraph = addLayers(lgraph, featureInputLayer(4, Name="input"));
lgraph = addLayers(lgraph, concatenationLayer(1, 2, Name="concat"));

% Saturation Scale을 현재 X_train 최대 10초 변화량 기준으로 자동 계산 (10% 여유)
max_dx = max(cellfun(@(t) max(abs(diff(t.State_Norm))), X_train));
sat_scale = ceil(max_dx * 1.1 * 100) / 100;
fprintf('적용 Saturation Scale: %.2f (최대 10초 Δx_norm = %.3f, ≈ %.2f°C)\n', ...
    sat_scale, max_dx, max_dx * norm_stats.x_std);

mainBranch = [
    fullyConnectedLayer(128, Name="fc1")
    swishLayer(Name="swish1")
    fullyConnectedLayer(128, Name="fc2")
    swishLayer(Name="swish2")
    fullyConnectedLayer(1, Name="fc_out")
    tanhLayer(Name="tanh_out")
    scalingLayer(Scale=sat_scale, Name="sat")
    ];

lgraph = addLayers(lgraph, mainBranch);
lgraph = addLayers(lgraph, additionLayer(2, Name="addition")); % x_{k+1} = Δx + x_k

lgraph = connectLayers(lgraph, "state", "concat/in1");
lgraph = connectLayers(lgraph, "input", "concat/in2");
lgraph = connectLayers(lgraph, "concat", "fc1");
lgraph = connectLayers(lgraph, "sat", "addition/in1");
lgraph = connectLayers(lgraph, "state", "addition/in2");

obj.StateNetwork = dlnetwork(lgraph);

%% 3. 학습 옵션 설정
opts = nssTrainingOptions("adam");
opts.MaxEpochs = 800;              % 정상 상태(열평형) 오차 축소
opts.WindowSize = 100;             % 100스텝 = 1,000초 단위 롤아웃 학습
opts.NumWindowFraction = 0.25;     % 전체 윈도우의 25%씩 미니배치 학습
opts.Lambda = 1e-5;                % 피크·평탄 구간 표현력 확보
opts.LearnRate = 0.002;
opts.LearnRateSchedule = "piecewise";
opts.LearnRateDropPeriod = 250;
opts.LearnRateDropFactor = 0.5;

% 학습 중 모니터링용으로 검증 세트의 첫 번째 시퀀스를 맨 뒤에 임시 부착
U_fit = [U_train, U_val(1)];
X_fit = [X_train, X_val(1)];

%% 4. 모델 학습 수행
disp('10초 주기 NSS 모델 학습을 시작합니다...');
nss = nlssest(U_fit, X_fit, obj, opts, "UseLastExperimentForValidation", true);

save('trained_nss_10s_D2only.mat', 'nss', 'norm_stats', 'Ts');
disp('학습 및 저장 완료!');

%% 5. [필수 검증] 아메심 없이 분리해둔 Val 세트(18개) 전체 롤아웃(Free-run) 평가
% 초기값(t=0)만 주고 시퀀스 끝까지 모델 혼자 예측했을 때의 오차 계산
n_val = numel(U_val);
rmse_list_C = zeros(1, n_val);

for k = 1:n_val
    [y_sim, ~] = compare(nss, iddata(X_val{k}, U_val{k}, Ts));

    % Z-score 역변환하여 실제 섭씨(°C) 오차 계산
    T_true_C = X_val{k}.State_Norm * norm_stats.x_std + norm_stats.x_mean;
    T_pred_C = y_sim.OutputData    * norm_stats.x_std + norm_stats.x_mean;

    rmse_list_C(k) = sqrt(mean((T_true_C - T_pred_C).^2));
end

fprintf('\n=== 검증 세트(%d개) 전체 구간 Free-Run 예측 RMSE ===\n', n_val);
fprintf('계단형 데이터 평균 RMSE: %.3f °C\n', mean(rmse_list_C));

% 계단형 검증 데이터 1개 시각화
figure('Name', 'Step Validation Rollout');
compare(nss, iddata(X_val{1}, U_val{1}, Ts));
title('계단형 검증 데이터 전체 구간 예측 비교 (Normalized)');

%% 6. MPC용 상태 함수 생성
generateMATLABFunction(nss, "stateFcn");
disp('stateFcn.m 생성 완료!');