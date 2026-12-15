%% s06_figures.m
clc; close all;

save_figs = true;

%% 1. 데이터 및 학습된 모델 로드
load("Dataset_Zscore.mat", "U_val", "X_val", "norm_stats", "Ts_target");

m1 = load("trained_1rc.mat");       % 모델 1: 1-RC 물리 모델
m2 = load("trained_nss.mat");       % 모델 2: ResNSS 모델
m3 = load("trained_greybox.mat");   % 모델 3: Grey-Box (1-RC + 잔차 MLP)

x_mu    = norm_stats.x_mean;
x_std   = norm_stats.x_std;
out_mu  = m1.out_mu;
out_std = m1.out_std;

% 그래프 스타일
set(groot, 'defaultAxesFontSize', 10.5, 'defaultAxesLineWidth', 0.9);
c_1rc = [0.20 0.45 0.85];
c_nss = [0.15 0.68 0.38];
c_gb  = [0.85 0.22 0.22];

%% 2. Free-Run 평가
n_val = numel(U_val);

rmse_1rc = zeros(n_val, 1);  maxe_1rc = zeros(n_val, 1);
rmse_nss = zeros(n_val, 1);  maxe_nss = zeros(n_val, 1);
rmse_gb  = zeros(n_val, 1);  maxe_gb  = zeros(n_val, 1);

T_true_all = cell(n_val, 1);
T_1rc_all  = cell(n_val, 1);
T_nss_all  = cell(n_val, 1);
T_gb_all   = cell(n_val, 1);

for k = 1:n_val
    T_true = X_val{k}.State_Norm * x_std + x_mu;
    U_k    = U_val{k}.Variables;
    N_step = length(T_true);

    % [모델 1] 1-RC Free-Run
    Comp_k = U_k(:, 1);
    PTC_k  = U_k(:, 2);
    Tout_k = U_k(:, 4) * out_std + out_mu;

    T_1rc = zeros(N_step, 1);
    T_1rc(1) = T_true(1);
    for t = 1:(N_step - 1)
        dT = m1.alpha * (Tout_k(t) - T_1rc(t)) + m1.beta1 * Comp_k(t) + m1.beta2 * PTC_k(t);
        T_1rc(t + 1) = T_1rc(t) + dT;
    end

    % [모델 2] ResNSS Free-Run
    val_id = iddata(X_val{k}.Variables, U_k, Ts_target);
    [y_nss, ~] = compare(m2.nss, val_id);
    T_nss = y_nss.OutputData * x_std + x_mu;

    % [모델 3] Grey-Box (1-RC + 잔차 MLP) Free-Run
    [y_gb, ~] = compare(m3.nss, val_id);
    T_gb = y_gb.OutputData * x_std + x_mu;

    % 오차 계산 (°C)
    rmse_1rc(k) = sqrt(mean((T_1rc - T_true).^2));
    maxe_1rc(k) = max(abs(T_1rc - T_true));

    rmse_nss(k) = sqrt(mean((T_nss - T_true).^2));
    maxe_nss(k) = max(abs(T_nss - T_true));

    rmse_gb(k)  = sqrt(mean((T_gb  - T_true).^2));
    maxe_gb(k)  = max(abs(T_gb  - T_true));

    T_true_all{k} = T_true;
    T_1rc_all{k}  = T_1rc;
    T_nss_all{k}  = T_nss;
    T_gb_all{k}   = T_gb;
end

% 정량 비교 요약표 콘솔 출력
ModelName = ["1. 1-RC (Physics)"; "2. ResNSS (Black-Box)"; "3. Grey-Box (1-RC + MLP)"];
if n_val > 1
    Unseen_RMSE = [mean(rmse_1rc(2:end)); mean(rmse_nss(2:end)); mean(rmse_gb(2:end))];
    Unseen_MaxE = [max(maxe_1rc(2:end));  max(maxe_nss(2:end));  max(maxe_gb(2:end))];
else
    Unseen_RMSE = [rmse_1rc(1); rmse_nss(1); rmse_gb(1)];
    Unseen_MaxE = [maxe_1rc(1); maxe_nss(1); maxe_gb(1)];
end
SummaryTable = table(ModelName, ...
    [rmse_1rc(1); rmse_nss(1); rmse_gb(1)], Unseen_RMSE, ...
    [mean(rmse_1rc); mean(rmse_nss); mean(rmse_gb)], Unseen_MaxE, ...
    'VariableNames', {'Model', 'Val1_RMSE_C', 'Unseen_RMSE_C', 'All_RMSE_C', 'Unseen_MaxErr_C'});
disp(SummaryTable);

%% ========================================================================
%  [Figure 1] Free-Run 온도 궤적 및 시간별 예측 오차 비교 (핵심 구간 확대)
% =========================================================================
k_fig1 = min(2, n_val);
t_sec1 = seconds(X_val{k_fig1}.Time);
t_win  = [2700, 6200]; % 표시 구간 [시작(s), 끝(s)] — 더 짧게 보려면 [2700, 4800] 등으로 조절

fig1 = figure('Name', 'Fig 1: Free-Run Trajectory & Error', ...
    'Position', [60, 80, 1150, 620], 'Color', 'w');

subplot(3, 1, [1 2]);
p_true = plot(t_sec1, T_true_all{k_fig1}, '-k', 'LineWidth', 1.6); hold on;
p_1rc  = plot(t_sec1, T_1rc_all{k_fig1},  ':',  'Color', c_1rc, 'LineWidth', 1.5);
p_nss  = plot(t_sec1, T_nss_all{k_fig1},  '-.', 'Color', c_nss, 'LineWidth', 1.3);
p_gb   = plot(t_sec1, T_gb_all{k_fig1},   '--', 'Color', c_gb,  'LineWidth', 1.6);
xlim(t_win);
grid on;
ylabel('Cabin Temp (°C)');
title(sprintf('Fig 1. Free-Run Prediction on Val #%d (Full RMSE — 1-RC: %.2f°C | ResNSS: %.2f°C | Grey-Box: %.2f°C)', ...
    k_fig1, rmse_1rc(k_fig1), rmse_nss(k_fig1), rmse_gb(k_fig1)), 'FontWeight', 'bold');
legend([p_true, p_1rc, p_nss, p_gb], ...
    {'Ground Truth', '1-RC (Physics)', 'ResNSS', 'Grey-Box (1-RC + MLP)'}, ...
    'Orientation', 'horizontal', 'Location', 'northoutside');

subplot(3, 1, 3);
patch([t_sec1(1) t_sec1(end) t_sec1(end) t_sec1(1)], [-1 -1 1 1], ...
    [0.85 0.85 0.85], 'FaceAlpha', 0.45, 'EdgeColor', 'none', 'HandleVisibility', 'off'); hold on;
plot(t_sec1, T_1rc_all{k_fig1} - T_true_all{k_fig1}, ':',  'Color', c_1rc, 'LineWidth', 1.5);
plot(t_sec1, T_nss_all{k_fig1} - T_true_all{k_fig1}, '-.', 'Color', c_nss, 'LineWidth', 1.3);
plot(t_sec1, T_gb_all{k_fig1}  - T_true_all{k_fig1}, '--', 'Color', c_gb,  'LineWidth', 1.6);
yline(0, '-k', 'LineWidth', 0.8, 'HandleVisibility', 'off');
xlim(t_win);
ylim([-4.5, 4.5]);
grid on;
xlabel('Time (s)'); ylabel('Error (°C)');
title('Prediction Error (T_{pred} - T_{true})', 'FontWeight', 'bold');

%% ========================================================================
%  [Figure 2] 검증 세트 RMSE
% =========================================================================
fig2 = figure('Name', 'Fig 2: Unseen Validation RMSE Summary', ...
    'Position', [120, 140, 620, 460], 'Color', 'w');

if n_val > 1
    idx_eval = 2:n_val;
    sub_tag  = sprintf('Val #2', n_val, numel(idx_eval));
else
    idx_eval = 1;
    sub_tag  = 'Val #1';
end

data_mat = [rmse_1rc(idx_eval), rmse_nss(idx_eval), rmse_gb(idx_eval)];
means = mean(data_mat, 1);
stds  = std(data_mat, 0, 1);
cats  = {'1-RC\newline(Physics)', 'ResNSS\newline(Black-Box)', 'Grey-Box\newline(1-RC + MLP)'};
cols  = [c_1rc; c_nss; c_gb];

hold on;
for m = 1:3
    bar(m, means(m), 0.48, 'FaceColor', cols(m, :), 'EdgeColor', 'none');
end
errorbar(1:3, means, stds, '.k', 'LineWidth', 1.4, 'CapSize', 12);

for m = 1:3
    text(m, means(m) + stds(m) + 0.14, sprintf('%.2f °C', means(m)), ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold', 'FontSize', 11);
end

set(gca, 'XTick', 1:3, 'XTickLabel', cats);
xlim([0.4, 3.6]);
ylim([0, max(means + stds) * 1.24]);
grid on;
ylabel('Free-Run RMSE (°C)');
title(sprintf('Fig 2. Free-Run RMSE (%s)', sub_tag), 'FontWeight', 'bold');

%% 3. PNG 저장
if save_figs
    exportgraphics(fig1, 'figures/Fig1_FreeRun_Trajectory.png', 'Resolution', 300);
    exportgraphics(fig2, 'figures/Fig2_Validation_RMSE.png',    'Resolution', 300);
end