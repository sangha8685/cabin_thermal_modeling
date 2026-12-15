clc; clear;
rng(0);

Ts_target = 10; % 목표 샘플 타임 (초)
step2 = Ts_target / 5; % 5초 -> 10초
read_ame = @(fname) readmatrix(fname, 'NumHeaderLines', 4);

%% 1. 데이터 로드 (1열 시간축 제거)
c2 = read_ame('comp.csv');    c2(:, 1) = [];
p2 = read_ame('ptc.csv');     p2(:, 1) = [];
s2 = read_ame('speed.csv');   s2(:, 1) = [];
o2 = read_ame('outdoor.csv'); o2(:, 1) = [];
x2 = read_ame('x.csv');       x2(:, 1) = [];

[n_rows, num_seq] = size(x2);

%% 2. Train / Validation 분할 (80:20, 원본 시퀀스 기준)
perm = randperm(num_seq);
n_train = round(0.8 * num_seq);
base_train = perm(1:n_train);
base_val   = perm(n_train+1:end);

%% 3. Train 기준 Z-score 통계치 계산 및 전체 정규화
norm_stats.out_mean = mean(o2(:, base_train), 'all');
norm_stats.out_std  = std(o2(:, base_train), 0, 'all');
norm_stats.x_mean   = mean(x2(:, base_train), 'all');
norm_stats.x_std    = std(x2(:, base_train), 0, 'all');

out_norm = (o2 - norm_stats.out_mean) / norm_stats.out_std;
x_norm   = (x2 - norm_stats.x_mean)   / norm_stats.x_std;

%% 4. 다운샘플링(offset 증강) 및 timetable 변환
splits = {base_train, base_val};
U_sets = cell(1, 2);
X_sets = cell(1, 2);

for s = 1:2
    ids = splits{s};
    n = numel(ids);
    U_tmp = cell(1, n * step2);
    X_tmp = cell(1, n * step2);

    for offset = 1:step2
        rows = offset:step2:n_rows;
        n_r = numel(rows);
        tVec = seconds(0 : Ts_target : (n_r-1)*Ts_target)';

        for i = 1:n
            col = ids(i);
            k = (offset - 1) * n + i;

            U_tmp{k} = array2timetable([c2(rows, col), p2(rows, col), s2(rows, col), out_norm(rows, col)], ...
                'RowTimes', tVec, 'VariableNames', {'Comp', 'PTC', 'Speed', 'Outdoor'});
            X_tmp{k} = array2timetable(x_norm(rows, col), ...
                'RowTimes', tVec, 'VariableNames', {'State_Norm'});
        end
    end

    U_sets{s} = U_tmp;
    X_sets{s} = X_tmp;
end

[U_train, U_val] = U_sets{:};
[X_train, X_val] = X_sets{:};

save("src/Dataset_Zscore.mat", "U_train", "X_train", "U_val", "X_val", "norm_stats", "Ts_target");