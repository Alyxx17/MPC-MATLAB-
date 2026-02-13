function y_c_history_Open_loop = Open_loop_simulation(A, Bd, Cc, d_history,total_steps)
% 无MPC控制的仿真
% 输入参数：
%   A, Bd, Cc - 离散系统矩阵
%   d_history - 扰动序列
%   total_steps - 总步数
% 输出：
%   y_c_history_noMPC - 无MPC控制的横摇角度历史（度）

% 初始化
x_k_Open_loop = [0;0];  % 初始状态
y_c_history_Open_loop = zeros(1, total_steps);

% 运行无MPC控制的仿真
for k = 0:total_steps-1
    % 使用相同的扰动
    d_k_Open_loop = d_history(k+1);
    
    % 计算输出
    y_c_Open_loop = Cc * x_k_Open_loop;
    degree_yc_Open_loop = y_c_Open_loop * 57.3;
    y_c_history_Open_loop(k+1) = degree_yc_Open_loop;
    
    % 无控制输入，只考虑扰动影响
    x_next_Open_loop = A * x_k_Open_loop + Bd * d_k_Open_loop;
    
    % 更新状态
    x_k_Open_loop = x_next_Open_loop;
end
end