clear; clc; close all;

%% 1. 학습된 모델 및 데이터 로드
load('trained_nss_10s.mat');
load('Dataset_10s_Zscore.mat');

% stateFcn.m 파일이 없으면 nss 객체에서 자동 생성
if ~exist('stateFcn.m', 'file')
    generateMATLABFunction(nss, 'stateFcn');
end

x_mean = norm_stats.x_mean;     % 15.2321 [°C]
x_std  = norm_stats.x_std;      % 11.2705 [°C]
Ts     = Ts_target;             % 10 [s]

%% 2. 비선형 MPC (nlmpc) 객체 설정
% 입력 순서: 1:Comp [0.1~1], 2:PTC [0~1], 3:Speed [0~1], 4:Outdoor [Z-score]
nlobj = nlmpc(1, 1, 'MV', [1 2], 'MD', [3 4]);
nlobj.Ts = Ts;
nlobj.PredictionHorizon = 15;   % 150초 미래 예측
nlobj.ControlHorizon = 3;

nlobj.Model.StateFcn = "stateFcn";
nlobj.Model.IsContinuousTime = false;

%% 3. 구동기 물리 한계 제약 설정 (학습 데이터 스케일 일치)
nlobj.MV(1).Min = 0.1;   nlobj.MV(1).Max = 1.0;   % Comp (정규화 0.1~1.0)
nlobj.MV(2).Min = 0.0;   nlobj.MV(2).Max = 1.0;   % PTC  (정규화 0.0~1.0)

% 급격한 구동기 변동(Slew-rate) 제한
nlobj.MV(1).RateMin = -0.15;  nlobj.MV(1).RateMax = 0.15;
nlobj.MV(2).RateMin = -0.15;  nlobj.MV(2).RateMax = 0.15;

%% 4. 목적함수 가중치 (압축기 우선 구동 & PTC 보조 사용 전략)
nlobj.Weights.OutputVariables = 12.0;                 % 동적 목표 온도 정밀 추종
nlobj.Weights.ManipulatedVariables = [0.2 1.5];       % Comp(고효율) 우선, PTC(고비용) 억제
nlobj.Weights.ManipulatedVariablesRate = [0.15 0.15]; % 부드러운 응답을 위한 변화율 가중치

%% 5. 역동적 목표 온도 궤적(Step + Eco + Ramp) 및 폐루프 시뮬레이션
trans_indices = find(seq_source_val == 2);   % Transient(유형 2) 시퀀스 선택
val_idx = trans_indices(1);

U_mat   = U_val{val_idx}.Variables;          % timetable -> 숫자 행렬
MD_traj = U_mat(:, 3:4);                     % Speed, Outdoor 외란
N_sim   = min(180, size(MD_traj, 1) - 20);   % 1,800초(30분) 시뮬레이션

% 4구간 복합 목표 온도 프로파일 설계
T_init_phys = 15.0;
T_ref_vec   = zeros(N_sim, 1);
T_ref_vec(1:45)    = 19.0;                          % 1구간(0~450s)   : 19.0°C 급속 난방
T_ref_vec(46:90)   = 15.5;                          % 2구간(450~900s) : 15.5°C 에코 하향 (PTC 오프 유도)
T_ref_vec(91:135)  = linspace(15.5, 20.5, 45)';     % 3구간(900~1350s): 15.5 -> 20.5°C 램프(Ramp) 승온
T_ref_vec(136:end) = 17.5;                          % 4구간(1350~1800s): 17.5°C 재안정화

x_curr  = (T_init_phys - x_mean) / x_std;
mv_prev = [0.7; 0.3];   % 초기 과도 강하 방지를 위한 초기 구동기 상태

X_hist  = zeros(N_sim, 1);
MV_hist = zeros(N_sim, 2);
solve_times = zeros(N_sim, 1);

options = nlmpcmoveopt;

for k = 1:N_sim
    md_preview = MD_traj(k : k + nlobj.PredictionHorizon - 1, :);
    
    % 예측 구간(Prediction Horizon) 동안의 미래 목표 궤적을 함께 전달하여 선제 대응
    ref_end_idx = min(k + nlobj.PredictionHorizon - 1, N_sim);
    ref_horizon = T_ref_vec(k:ref_end_idx);
    if numel(ref_horizon) < nlobj.PredictionHorizon
        ref_horizon(end+1:nlobj.PredictionHorizon) = T_ref_vec(end);
    end
    y_ref_preview = (ref_horizon(:) - x_mean) / x_std;

    tic;
    [mv_opt, options] = nlmpcmove(nlobj, x_curr, mv_prev, y_ref_preview, md_preview, options);
    solve_times(k) = toc * 1000; % [ms]
    
    % 가상 플랜트(stateFcn) 1스텝 진행
    u_full = [mv_opt; MD_traj(k, :)'];
    x_next = stateFcn(x_curr, u_full);
    
    % 물리 단위로 역변환하여 기록
    X_hist(k)    = x_curr * x_std + x_mean;
    MV_hist(k,:) = mv_opt';
    
    x_curr  = x_next;
    mv_prev = mv_opt;
end

%% 6. 정량 지표 출력, 저장 및 그래프 생성
% 초기 승온(0~150s) 이후 전체 동적 구간(150~1800s) 추종 RMSE 계산
nmpc_tracking_rmse = sqrt(mean((X_hist(16:end) - T_ref_vec(16:end)).^2));
nmpc_avg_time_ms   = mean(solve_times);

fprintf('동적 궤적 전체 추종 RMSE (150~1800s) : %.3f °C\n', nmpc_tracking_rmse);
fprintf('평균 1스텝 최적화 연산 시간          : %.2f ms (제어주기 Ts = %d s)\n', nmpc_avg_time_ms, Ts);

save('NMPC_Result_Dynamic.mat', 'X_hist', 'MV_hist', 'T_ref_vec', 'nmpc_tracking_rmse', 'nmpc_avg_time_ms');

time_vec = (0:N_sim-1) * Ts;
figure('Color', 'w', 'Position', [100 100 760 540]);

subplot(3,1,1);
plot(time_vec, X_hist, 'b-', 'LineWidth', 1.8); hold on;
plot(time_vec, T_ref_vec, 'r--', 'LineWidth', 1.5);
ylabel('Cabin Temp [°C]');
legend('NMPC Controlled', 'Dynamic Target Ref.', 'Location', 'northwest');
title('Closed-loop NMPC Dynamic Tracking Performance (Virtual NSS Plant)'); grid on;

subplot(3,1,2);
plot(time_vec, MV_hist(:,1), 'k-', 'LineWidth', 1.5);
ylim([0 1.1]); ylabel('Comp Command [-]'); grid on;

subplot(3,1,3);