%% 定义物理参数以及状态空间系数
J = 1.2e6;        % 总横摇转动惯量 [kg·m^2]
B_phi = 8.5e4;    % 横摇阻尼系数 [N·m·s/rad]
C_phi = 3.2e5;    % 横摇恢复力矩系数 [N·m/rad]

% 采样周期
Ts = 0.1;         % 采样时间 [s]

% 连续时间状态空间矩阵
Ac = [0, 1;
      -C_phi/J, -B_phi/J];
Bc = [0; 1/J];
Ec = [0; 1/J];
Cc = [1, 0];

% 离散化（零阶保持）
sysc = ss(Ac, [Bc, Ec], Cc, 0);  % 连续时间系统 相当于[Bc Ec][Uc;d],0是D为0
sysd = c2d(sysc, Ts, 'zoh');     % 离散化

% 提取离散矩阵
A = sysd.A;
Bu = sysd.B(:,1);    % 控制输入通道（B的第一列，即Bc)
Bd = sysd.B(:,2);    % 扰动输入通道（B的第二列，即Ec)
Cc = sysd.C;

% 非增广增量状态空间模型
% 状态方程: Δx(k+1) = A * Δx(k) + Bu * Δu_c(k) + Bd* Δd(k)
% 输出方程: y(k) = Cc * Δx(k) + y(k-1)
% 状态变量: Δx(k) = x(k) - x(k-1)
% 控制输入: Δu_c(k) = u_c(k) - u_c(k-1)
% 扰动输入: Δd(k) = d(k) - d(k-1)

%% 初始化：计算预测方程矩阵系数
p = 30;  % 预测时域 (Prediction Horizon) 3秒
m = 5;   % 控制时域 (Control Horizon) 0.5秒 -> 通常 m << p

n_c = size(Cc,1);%输出维数
n_x = size(A,1);%状态变量维数
n_u = size(Bu,2);%输入维数
n_d = size(Bd, 2);%可测扰动维数


% --- 生成 Sx 矩阵 ---
% 预分配结果矩阵
Sx = zeros(p * n_c, n_x);
% 初始化
cum_sum = zeros(n_c, n_x);  % 累积和
Ak = A;            % 初始为 A^1

for k = 1:p
    % 计算当前块的索引范围
    row_start = (k-1) * n_c + 1;
    row_end = k * n_c;
    
    % 更新累积和：cum_sum = cum_sum + Cc * A^k
    cum_sum = cum_sum + Cc * Ak;
    
    % 将累积和赋给当前块
    Sx(row_start:row_end, :) = cum_sum;
     Ak = Ak * A;
end

% --- 生成 I 矩阵 ---
I_ny = eye(n_c);
I = repmat(I_ny, p, 1);

% --- 生成 Sd 矩阵 ---
%预分配结果矩阵
Sd = zeros(p * n_c, n_d);
% 初始化
cum_sum = zeros(n_c, n_d);  
Ak = eye(n_x);            
for k = 1:p
    % 计算当前块的索引范围
    row_start = (k-1) * n_c + 1;
    row_end = k * n_c;
    
    % 更新累积和：cum_sum = cum_sum + Cc * A^(k-1)*Bd
    cum_sum = cum_sum + Cc * Ak*Bd;
    
    % 将累积和赋给当前块
    Sd(row_start:row_end, :) = cum_sum;
     Ak = Ak * A;
end

% --- 生成 Su 矩阵 ---
%使用三维数组存储所有H(k) (n_y × n_u × p)
H_array = zeros(n_c, n_u, p);
% 计算阶跃响应矩阵序列
Ak = eye(n_x);  % A^0
H_array(:,:,1) = Cc * Ak * Bu;  % H(1) = Cc * Bu
for k = 2:p
    Ak = A * Ak;  % 更新到 A^(k-1)
    H_array(:,:,k) = H_array(:,:,k-1) + Cc * Ak * Bu;  % 累积和
end
Su = zeros(p*n_c, m*n_u);
for i = 1:p
    for j = 1:m
        idx = i - j + 1;
        if idx >= 1
            Su(i, j) = H_array(idx);
        else
            Su(i, j) = 0;
        end
    end
end

% 定义初始向量
delta_x = zeros(n_x, 1);      
y_c =   zeros(n_c,1);                  
delta_d = zeros(n_d,1);               

%% 计算预测控制增益 (归一化)

% === 1. 定义物理量纲的缩放因子 ===
% 设定一个标称的最大值，用于将数据映射到 [0, 1] 区间附近
deg2rad_factor = pi/180;
y_max_scale = 20 * deg2rad_factor;  % 假设允许最大横摇为 20度 (转换为弧度)
u_max_scale = 5e6;                  % 假设最大控制力矩/增量约为 5*10^6 N·m (根据J和C_phi估算)

% === 2. 定义无量纲的权重系数 ===
% 现在这两个参数可以在 0.1 到 20 之间调整，意义更直观
% weight_y 越大，越看重减摇效果
% weight_u 越大，越看重节省能量/保护执行机构
%为了简单起见，采取恒值的加权因子
weight_y = 1;     %默认为1
weight_u = 1;     %默认为1

% === 3. 构建加权矩阵 (包含归一化) ===
% 误差加权因子
% 创建一个 n_c×n_c 的对角块模板
block_template = eye(n_c)*weight_y/y_max_scale; 
% 初始化总矩阵
Fy = zeros(n_c * p, n_c * p);
% 填充对角块
for i = 1:p
    % 计算当前块在总矩阵中的位置
    row_start = (i-1)*n_c + 1;
    row_end = i*n_c;
    col_start = (i-1)*n_c + 1;
    col_end = i*n_c;
    
    % 放置对角块（这里每个块相同，也可不同）
    Fy(row_start:row_end, col_start:col_end) = block_template;
end

% 控制增量加权因子 Fu 
% 创建一个 n_u×n_u 的对角块模板
block_template = eye(n_u)*weight_u/u_max_scale; 
% 初始化总矩阵
Fu = zeros(n_u * m, n_u * m);
% 填充对角块
for i = 1:m
    % 计算当前块在总矩阵中的位置
    row_start = (i-1)*n_u + 1;
    row_end = i*n_u;
    col_start = (i-1)*n_u + 1;
    col_end = i*n_u;
    
    % 放置对角块（这里每个块相同，也可不同）
    Fu(row_start:row_end, col_start:col_end) = block_template;
end

% === 4. 计算 K_mpc ===
H = (Su' * (Fy') * Fy * Su) + (Fu' * Fu);
G = Su' * (Fy' * Fy);
% 建议使用左除 '\' 代替 inv() 以提高数值稳定性
K_mpc_total = H \ G; 
% 只取第一个控制增量
K_mpc = K_mpc_total(1:n_u, :);

%% 判定闭环系统稳定性
% 计算闭环系统特征值
e = eig(A - Bu * K_mpc * (Sx + I * Cc));

% 判断稳定性
max_abs_eig = max(abs(e));
if max_abs_eig < 1 - eps
    disp('系统稳定！所有特征值都在单位圆内。');
    fprintf('  最大特征值模长: %.6f\n', max_abs_eig);
    fprintf('  特征值个数: %d\n', length(e));
elseif max_abs_eig < 1 + 1e-10  % 考虑数值误差
    disp('系统处于临界稳定（特征值在单位圆边界）。');
    fprintf('  最大特征值模长: %.6f\n', max_abs_eig);
    fprintf('  特征值个数: %d\n', length(e));
else
    disp(' 系统不稳定！存在特征值在单位圆外。');
    fprintf('  最大特征值模长: %.6f\n', max_abs_eig);
    fprintf('  不稳定特征值数量: %d\n', sum(abs(e) >= 1));
end

%% 主程序
% 初始化
k = 0;
x_prev = [0;0]; %x(k-1)
x_k = [0;0];  % 当前状态 x(k)，初始值0°
u_prev = 0;         % u(k-1)
d_prev = 0 ;            %d(k-1)
total_steps = 600;     %仿真总步长
y_c_history = zeros(1, total_steps);
u_history = zeros(1, total_steps);
d_history = zeros(1, total_steps);
% 主循环
while k < total_steps
    %第一步：扰动初始化
    d_k = simple_wave_disturbance(k, Ts);   %调用海浪扰动代码
    d_history(k+1) = d_k;
    % 第二步：计算输出和状态增量
    y_c = Cc * x_k;                     % yc(k)
    degree_yc = rad2deg(y_c);
    delta_x = x_k - x_prev;            % Δx(k)，首次循环 x_prev 初始为[0:0]
    y_c_history(k+1) = degree_yc;
    % 第三步：计算预测误差
    R = zeros(p, 1);                   % 参考输入序列
    delta_d = d_k - d_prev;
    Ep = R - Sx * delta_x - I * y_c - Sd * delta_d; %若是不可测的干扰，"Sd * delta_d"这一项需要去掉
    
    % 第四步：计算控制增量
    delta_u = K_mpc * Ep;               % Δu(k)
    
    % 第五步：计算并施加控制量
    u_k = u_prev + delta_u;            % u(k)
    u_history(k+1) = u_k;
 
    % 将 u_k 作用于系统：计算下一时刻状态
    x_next = A * x_k + Bu * u_k + Bd * d_k;
    
    % 第六步：更新状态，准备下一时刻
    x_prev = x_k;     % 保存当前状态用于下一时刻计算 Δx
    x_k = x_next;     % 更新为下一时刻状态
    u_prev = u_k;     % 保存当前控制量
    d_prev = d_k;
    k = k + 1;
end
%% 调用无MPC控制仿真函数
y_c_history_Open_loop = Open_loop_simulation(A, Bd, Cc, d_history,total_steps);
%% 调用PID控制仿真函数
[y_c_history_PID, u_history_PID] = PID_control(A, Bu, Bd, Cc, d_history, Ts, total_steps);

%% 绘图
figure;

% 第1子图：控制量
subplot(2,2,[1,2]);
plot((0:total_steps-1)*Ts, u_history);
xlabel('时间 (s)');
ylabel('控制力矩 (N·m)');
title('控制量变化');
grid on;

% 第2子图：扰动
subplot(2,2,3);
plot((0:total_steps-1)*Ts, d_history);
xlabel('时间 (s)');
ylabel('扰动 (N·m)');
title('扰动变化');
grid on;

% 第3子图：三种控制方式对比
subplot(2,2,4);
h1 = plot((0:total_steps-1)*Ts, y_c_history, 'b-', 'LineWidth', 1.5);
hold on;
h2 = plot((0:total_steps-1)*Ts, y_c_history_Open_loop, 'r-', 'LineWidth', 1.5);
h3 = plot((0:total_steps-1)*Ts, y_c_history_PID, 'g-', 'LineWidth', 1.5);
hold off;

xlabel('时间 (s)');
ylabel('横摇角度 (°)');
title('三种控制方式横摇角度对比');
legend([h1, h2, h3], {'MPC控制', '开环响应', 'PID控制'}, 'Location', 'best');
grid on;

% 根据实际数据调整纵坐标范围
y_min = min([min(y_c_history), min(y_c_history_Open_loop), min(y_c_history_PID)]) * 1.1;
y_max = max([max(y_c_history), max(y_c_history_Open_loop), max(y_c_history_PID)]) * 1.1;
ylim([y_min, y_max]);

% 计算减摇百分比并标注
% 计算RMS值
mpc_rms = sqrt(mean(y_c_history.^2));
Open_loop_rms = sqrt(mean(y_c_history_Open_loop.^2));
pid_rms = sqrt(mean(y_c_history_PID.^2));

% 相对于开环响应的减摇效果
reduction_vs_open = (1 - mpc_rms/Open_loop_rms) * 100;
% 相对于PID控制的减摇效果
reduction_vs_pid = (1 - mpc_rms/pid_rms) * 100;

% 在图上添加文本标注
text_x = total_steps*Ts*0.1;
text_y = y_max*0.85;

text(text_x, text_y, sprintf('MPC vs 开环: %.1f%%', reduction_vs_open), ...
     'Color', 'b', 'FontSize', 9, 'FontWeight', 'bold', ...
     'BackgroundColor', 'white');

text(text_x, text_y - (y_max-y_min)*0.08, sprintf('MPC vs PID: %.1f%%', reduction_vs_pid), ...
     'Color', 'b', 'FontSize', 9, 'FontWeight', 'bold', ...
     'BackgroundColor', 'white');
