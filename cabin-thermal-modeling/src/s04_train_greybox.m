rng(0);

%% 1. 데이터 및 1-RC 물리 파라미터 로드
load("Dataset_Zscore.mat", "U_train", "X_train", "U_val", "X_val", "norm_stats", "Ts_target");

x_mu  = norm_stats.x_mean;
x_std = norm_stats.x_std;

% 1번 스크립트에서 저장한 trained_1rc.mat이 있으면 그대로 로드, 없으면 즉시 계산
if isfile("trained_1rc.mat")
    load("trained_1rc.mat", "alpha", "beta1", "beta2", "out_mu", "out_std");
else
    if isfield(norm_stats, "out_mean")
        out_mu = norm_stats.out_mean; out_std = norm_stats.out_std;
    elseif isfield(norm_stats, "outdoor_mean")
        out_mu = norm_stats.outdoor_mean; out_std = norm_stats.outdoor_std;
    else
        out_mu = norm_stats.u_mean(4); out_std = norm_stats.u_std(4);
    end
    A_tr = []; y_tr = [];
    for k = 1:numel(X_train)
        Tc = X_train{k}.State_Norm * x_std + x_mu;
        U  = U_train{k}.Variables;
        To = U(:, 4) * out_std + out_mu;
        A_tr = [A_tr; To(1:end-1) - Tc(1:end-1), U(1:end-1, 1), U(1:end-1, 2)];
        y_tr = [y_tr; Tc(2:end) - Tc(1:end-1)];
    end
    th = A_tr \ y_tr;
    alpha = th(1); beta1 = th(2); beta2 = th(3);
end

%% 2. 정규화 공간 1-RC 고정 가중치 계산
% 입력 순서: z = [State_Norm; Comp; PTC; Speed; Outdoor_Norm] (5x1)
W_phys = [1 - alpha,  beta1 / x_std,  beta2 / x_std,  0,  alpha * out_std / x_std];
b_phys = alpha * (out_mu - x_mu) / x_std;

%% 3. Grey-Box 모델 구조 정의 (고정 1-RC 분기 + 학습 잔차 MLP 분기)
lgraph = layerGraph(featureInputLayer(1, Name="state"));
lgraph = addLayers(lgraph, featureInputLayer(4, Name="input"));
lgraph = addLayers(lgraph, concatenationLayer(1, 2, Name="concat"));

% (A) 비선형 잔차 보정 분기 (학습 대상) - 초기 출력을 0 근처로 두어 1-RC 기준선에서 출발
lgraph = addLayers(lgraph, [
    fullyConnectedLayer(128, Name="fc1")
    swishLayer(Name="swish1")
    fullyConnectedLayer(128, Name="fc2")
    swishLayer(Name="swish2")
    fullyConnectedLayer(1, Name="fc_out", Weights=1e-3*randn(1, 128), Bias=0)
    ]);

% (B) 1-RC 물리 뼈대 분기 (학습률=0, L2감쇠=0으로 완전 고정)
lgraph = addLayers(lgraph, fullyConnectedLayer(1, Name="phys_1rc", ...
    Weights=W_phys, Bias=b_phys, ...
    WeightLearnRateFactor=0, BiasLearnRateFactor=0, ...
    WeightL2Factor=0, BiasL2Factor=0));

lgraph = addLayers(lgraph, additionLayer(2, Name="addition"));

lgraph = connectLayers(lgraph, "state",    "concat/in1");
lgraph = connectLayers(lgraph, "input",    "concat/in2");
lgraph = connectLayers(lgraph, "concat",   "fc1");
lgraph = connectLayers(lgraph, "concat",   "phys_1rc");
lgraph = connectLayers(lgraph, "fc_out",   "addition/in1");
lgraph = connectLayers(lgraph, "phys_1rc", "addition/in2");

obj = idNeuralStateSpace(1, NumInput=4, Ts=Ts_target);
obj.StateNetwork = dlnetwork(lgraph);

%% 4. 학습
opts = nssTrainingOptions("adam");
opts.MaxEpochs = 350;
opts.WindowSize = 100;
opts.NumWindowFraction = 0.25;
opts.Lambda = 1e-5;
opts.LearnRate = 0.002;
opts.LearnRateSchedule = "piecewise";
opts.LearnRateDropPeriod = 120;
opts.LearnRateDropFactor = 0.5;

nss = nlssest([U_train, U_val(1)], [X_train, X_val(1)], obj, opts, ...
    "UseLastExperimentForValidation", true);

% 1-RC 물리 층이 학습 중 변하지 않았는지 무결성 검증
L_tbl = nss.StateNetwork.Learnables;
w_after = double(extractdata(L_tbl.Value{L_tbl.Layer == "phys_1rc" & L_tbl.Parameter == "Weights"}));
b_after = double(extractdata(L_tbl.Value{L_tbl.Layer == "phys_1rc" & L_tbl.Parameter == "Bias"}));
assert(max(abs(w_after - W_phys)) < 1e-6 && abs(b_after - b_phys) < 1e-6, ...
    "경고: phys_1rc 고정 가중치가 변경되었습니다.");

%% 5. 검증
n_val = numel(U_val);
rmse_list_C = zeros(1, n_val);

for k = 1:n_val
    [y_sim, ~] = compare(nss, iddata(X_val{k}.Variables, U_val{k}.Variables, Ts_target));
    err_C = (y_sim.OutputData - X_val{k}.State_Norm) * x_std;
    rmse_list_C(k) = sqrt(mean(err_C.^2));

    if k == 1
        T_true_1 = X_val{1}.State_Norm * x_std + x_mu;
        T_pred_1 = y_sim.OutputData    * x_std + x_mu;
    end
end

fprintf('=== [3번: Grey-Box (1-RC + 잔차 MLP) 검증 결과] ===\n');
fprintf('전체 검증(%d개) 평균 RMSE: %.3f °C | 순수 검증(%d개) 평균 RMSE: %.3f °C\n', ...
    n_val, mean(rmse_list_C), n_val - 1, mean(rmse_list_C(2:end)));

figure('Name', 'Grey-Box Validation Rollout');
t_sec = seconds(X_val{1}.Time);
plot(t_sec, T_true_1, 'k', 'LineWidth', 1.3); hold on;
plot(t_sec, T_pred_1, '--r', 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('Cabin Temp (°C)');
legend('True', 'Grey-Box (1-RC + MLP)', 'Location', 'best');
title(sprintf('Grey-Box Val #1 Free-Run (RMSE: %.3f °C)', rmse_list_C(1)));
grid on;

save("models/trained_greybox.mat", "nss", "W_phys", "b_phys", ...
    "alpha", "beta1", "beta2", "out_mu", "out_std", "norm_stats", "Ts_target");