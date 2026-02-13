function [y_history, u_history] = PID_control(A, Bu, Bd, Cc, d_history, Ts, total_steps)
    % PID控制器仿真函数 (基于物理参数整定)
    
    % --- 1. 物理参数反推 (用于自动整定 PID) ---
    J_est = 1.2e6;  % 估计的船体惯量
    % --- 2. 期望的闭环性能指标 ---
    % 海浪周期约 6秒 (大约1 rad/s)。
    % 控制带宽应大于海浪频率，设为 2~3 rad/s。
    desired_bw = 2.5;     % 期望带宽 (rad/s)
    damping_ratio = 0.8;  % 期望阻尼比 (0.7~1.0 之间，防超调)
    % --- 3. 计算 PID 参数 (基于弧度) ---
    Kp_rad = J_est * desired_bw^2;          % 针对弧度的 Kp
    Kd_rad = J_est * 2 * damping_ratio * desired_bw; % 针对弧度速率的 Kd
    Ki_rad = Kp_rad / 5;                    % Ki 通常取 Kp 的 1/5 到 1/10
    % 将参数转换为针对“角度(degree)”的参数
    % 1弧度对应57.3°，即误差放大了57.3倍，故参数除57.3
    deg2rad = pi/180;
    Kp = Kp_rad * deg2rad; 
    Kd = Kd_rad * deg2rad;
    Ki = Ki_rad * deg2rad;

    % --- 初始化 ---
    x_k = [0; 0];           
    u_k = 0;               
    integral = 0;          
    prev_y = 0;             
    y_history = zeros(1, total_steps);
    u_history = zeros(1, total_steps);
    reference = 0;  %给定参考为0
    % 物理限制
    u_max = 5e6;   % 与 MPC 保持一致的物理限制
    u_min = -5e6;
    
    % 积分抗饱和限幅 (让积分项最大贡献 50% 的控制力)
    max_integral_val = (0.5 * u_max) / Ki; %实现了“归一化”,无论怎么调整Ki的参数大小，
%积分项所能输出的最大物理力矩永远被限制在0.5 * u_max
    
    for k = 1:total_steps
        % 测量输出 (度)
        y_k_rad = Cc * x_k;
        y_deg = y_k_rad * (1/deg2rad);
        
        % 误差计算
        error = reference - y_deg;
        
        % 积分项
        integral = integral + error * Ts;
        % 抗饱和
        if integral > max_integral_val, integral = max_integral_val; end
        if integral < -max_integral_val, integral = -max_integral_val; end
        
        % 微分项 (对输出微分)
        if k == 1
            derivative = 0; %模拟真实控制器：实际控制器第一拍不输出微分.解决离散微分的“启动边界问题”
        else
            derivative = (y_deg - prev_y) / Ts;%微分先行
        end
        
        % 计算控制量
        u_pid = Kp * error + Ki * integral - Kd * derivative; 
        
        % 执行器饱和
        u_pid = max(min(u_pid, u_max), u_min);
        
        % 存储
        y_history(k) = y_deg;
        u_history(k) = u_pid;
        
        % 物理仿真步 (使用传入的扰动 d_history)
        x_next = A * x_k + Bu * u_pid + Bd * d_history(k);
        x_k = x_next;
        
        prev_y = y_deg;
    end
end