rng(0);

%% 1. 데이터 로드 (2번 ResNSS와 동일 데이터셋)
load("Dataset_Zscore.mat", "U_train", "X_train", "U_val", "X_val", "norm_stats", "Ts_target");

x_mu  = norm_stats.x_mean;
x_std = norm_stats.x_std;

% Outdoor 정규화 통계치 자동 추출 (필드명이 다를 경우 안내)
if isfield(norm_stats, "out_mean")
    out_mu  = norm_stats.out_mean;
    out_std = norm_stats.out_std;
elseif isfield(norm_stats, "outdoor_mean")
    out_mu  = norm_stats.outdoor_mean;
    out_std = norm_stats.outdoor_std;
elseif isfield(norm_stats, "u_mean")
    out_mu  = norm_stats.u_mean(4);
    out_std = norm_stats.u_std(4);
else
    disp(fieldnames(norm_stats));
    error("norm_stats에서 외기온도 평균/표준편차 필드명을 확인해 out_mu, out_std에 지정하세요.");
end

%% 2. 1-RC 물리 모델 파라미터 식별 (학습 데이터 최소제곱법)
% 입력 순서 가정: U = [Comp, PTC, Speed, Outdoor_Norm]
A_train = [];
y_train = [];

for k = 1:numel(X_train)
    T_cab = X_train{k}.State_Norm * x_std + x_mu;   % [°C]
    U     = U_train{k}.Variables;
    Comp  = U(:, 1);
    PTC   = U(:, 2);
    T_out = U(:, 4) * out_std + out_mu;             % [°C]

    % dT(k) = alpha * (T_out(k) - T_cab(k)) + beta1 * Comp(k) + beta2 * PTC(k)
    Phi_k = [T_out(1:end-1) - T_cab(1:end-1), Comp(1:end-1), PTC(1:end-1)];
    dT_k  = T_cab(2:end) - T_cab(1:end-1);

    A_train = [A_train; Phi_k];
    y_train = [y_train; dT_k];
end

theta_1rc = A_train \ y_train;
alpha = theta_1rc(1);
beta1 = theta_1rc(2);
beta2 = theta_1rc(3);

rmse_1step = sqrt(mean((y_train - A_train * theta_1rc).^2));
fprintf('=== [1번: 순수 1-RC 물리 모델 식별 결과] ===\n');
fprintf('alpha (외기 열전달) = %.5f  |  1-step 학습 RMSE = %.4f °C\n', alpha, rmse_1step);
fprintf('beta1 (Comp 이득)   = %.5f °C/10s\n', beta1);
fprintf('beta2 (PTC  이득)   = %.5f °C/10s\n', beta2);
if alpha > 0 && alpha < 1
    tau_eff = -Ts_target / log(1 - alpha);
    fprintf('유효 열시정수 tau_eff = %.1f s (%.1f min)\n', tau_eff, tau_eff / 60);
end

%% 3. 검증 (Free-run 평가 및 시각화)
n_val = numel(U_val);
rmse_list_C = zeros(1, n_val);

for k = 1:n_val
    T_true = X_val{k}.State_Norm * x_std + x_mu;
    U_k    = U_val{k}.Variables;
    Comp_k = U_k(:, 1);
    PTC_k  = U_k(:, 2);
    Tout_k = U_k(:, 4) * out_std + out_mu;

    N_step = length(T_true);
    T_pred = zeros(N_step, 1);
    T_pred(1) = T_true(1); % 초기 실제 온도에서 시작 (compare와 동일 조건)

    for t = 1:(N_step - 1)
        dT = alpha * (Tout_k(t) - T_pred(t)) + beta1 * Comp_k(t) + beta2 * PTC_k(t);
        T_pred(t + 1) = T_pred(t) + dT;
    end

    err_C = T_pred - T_true;
    rmse_list_C(k) = sqrt(mean(err_C.^2));

    if k == 1
        T_true_1 = T_true;
        T_pred_1 = T_pred;
    end
end

fprintf('전체 검증(%d개) 평균 RMSE: %.3f °C | 순수 검증(%d개) 평균 RMSE: %.3f °C\n', ...
    n_val, mean(rmse_list_C), n_val - 1, mean(rmse_list_C(2:end)));

figure('Name', '1-RC Validation Rollout');
t_sec = seconds(X_val{1}.Time);
plot(t_sec, T_true_1, 'k', t_sec, T_pred_1, '--b', 'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('Cabin Temp (°C)');
legend('True', '1-RC Pred', 'Location', 'best');
title(sprintf('1-RC Val #1 Free-Run (RMSE: %.3f °C)', rmse_list_C(1)));
grid on;

save("models/trained_1rc.mat", "theta_1rc", "alpha", "beta1", "beta2", "out_mu", "out_std", "norm_stats", "Ts_target");