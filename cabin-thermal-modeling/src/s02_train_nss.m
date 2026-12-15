rng(0);

%% 1. 데이터 로드
load("Dataset_Zscore.mat", "U_train", "X_train", "U_val", "X_val", "norm_stats", "Ts_target");

%% 2. 모델 구조 정의 (상태 1개, 입력 4개)
lgraph = layerGraph(featureInputLayer(1, Name="state"));
lgraph = addLayers(lgraph, featureInputLayer(4, Name="input"));
lgraph = addLayers(lgraph, concatenationLayer(1, 2, Name="concat"));
lgraph = addLayers(lgraph, [
    fullyConnectedLayer(128, Name="fc1")
    swishLayer(Name="swish1")
    fullyConnectedLayer(128, Name="fc2")
    swishLayer(Name="swish2")
    fullyConnectedLayer(1, Name="fc_out")
    ]);
lgraph = addLayers(lgraph, additionLayer(2, Name="addition"));

lgraph = connectLayers(lgraph, "state", "concat/in1");
lgraph = connectLayers(lgraph, "input", "concat/in2");
lgraph = connectLayers(lgraph, "concat", "fc1");
lgraph = connectLayers(lgraph, "fc_out", "addition/in1");
lgraph = connectLayers(lgraph, "state", "addition/in2");

obj = idNeuralStateSpace(1, NumInput=4, Ts=Ts_target);
obj.StateNetwork = dlnetwork(lgraph);

%% 3. 학습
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

%% 4. 검증 (Free-run 평가 및 시각화)
n_val = numel(U_val);
rmse_list_C = zeros(1, n_val);

for k = 1:n_val
    [y_sim, ~] = compare(nss, iddata(X_val{k}.Variables, U_val{k}.Variables, Ts_target));
    err_C = (y_sim.OutputData - X_val{k}.State_Norm) * norm_stats.x_std;
    rmse_list_C(k) = sqrt(mean(err_C.^2));

    if k == 1
        T_true_1 = X_val{1}.State_Norm * norm_stats.x_std + norm_stats.x_mean;
        T_pred_1 = y_sim.OutputData    * norm_stats.x_std + norm_stats.x_mean;
    end
end

fprintf('전체 검증(%d개) 평균 RMSE: %.3f °C | 순수 검증(%d개) 평균 RMSE: %.3f °C\n', ...
    n_val, mean(rmse_list_C), n_val - 1, mean(rmse_list_C(2:end)));

figure('Name', 'Validation Rollout');
t_sec = seconds(X_val{1}.Time);
plot(t_sec, T_true_1, 'k', t_sec, T_pred_1, '--r', 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('Cabin Temp (°C)');
legend('True', 'NSS Pred', 'Location', 'best');
title(sprintf('Val #1 Free-Run (RMSE: %.3f °C)', rmse_list_C(1)));
grid on;

save("models/trained_nss.mat", "nss", "norm_stats", "Ts_target");