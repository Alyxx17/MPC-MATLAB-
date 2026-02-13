function d_k = simple_wave_disturbance(k, Ts)
% 简易海浪扰动生成函数
% 输入：
%   k - 当前时间步 (从0开始)
%   Ts - 采样时间 [s]
% 输出：
%   d_k - 当前时间步的海浪扰动力矩 [N·m]

    % 海浪参数
    base_amplitude = 100000;     % 基础波浪幅值 [N·m]
    wave_freq = 2*pi/6;         % 波浪频率 (周期约6秒)
    random_amp = 30000;          % 随机扰动幅值 [N·m]
    
    time = k * Ts;              % 当前时间
    
    % 1. 基础正弦波
    base_wave = base_amplitude * sin(wave_freq * time);
    
    % 2. 随机扰动
    random_wave = random_amp * randn;
    
    % 3. 大浪冲击（在5秒和10秒时）
    storm_wave = 0;
    if time >= 5 && time < 6
        t_rel = time - 5;
        storm_wave = 150000 * sin(pi*t_rel);
    end
    if time >= 10 && time < 11
        t_rel = time - 10;
        storm_wave = 150000 * sin(pi*t_rel);
    end
    
    % 4. 基础扰动（避免为0）
    bias = 10000;
    
    % 5. 组合扰动
    d_k = bias + base_wave + random_wave + storm_wave;  
end