# MPC控制入门
本项目将介绍无约束MPC控制的基本原理并附带一个matlab仿真，非常适合入门。~~本人也刚学习不久，但分享欲爆发，欢迎大佬指出错误~~
## 📑目录

[无约束MPC控制的基本原理](#无约束MPC控制的基本原理)  
  
[基于MATLAB的三体船减摇控制](#基于MATLAB的三体船减摇控制)  

[参考](#参考)  


## 📄 无约束MPC控制的基本原理  
鉴于此处不方便渲染数学公式，请参考：https://alyxx17.github.io/posts/%E6%97%A0%E7%BA%A6%E6%9D%9FMPC%E5%9F%BA%E6%9C%AC%E5%8E%9F%E7%90%86/  

$$
\begin{aligned}
\Delta x(k+1|k) &= A\Delta x(k) + B_u\Delta u(k) + B_d\Delta d(k), \\
\Delta x(k+2|k) &= A\Delta x(k+1|k) + B_u\Delta u(k+1) + B_d\Delta d(k+1) \\
&= A^2\Delta x(k) + AB_u\Delta u(k) + B_u\Delta u(k+1) + AB_d\Delta d(k), \\
\Delta x(k+3|k) &= A\Delta x(k+2|k) + B_u\Delta u(k+2) + B_d\Delta d(k+2) \\
&= A^3\Delta x(k) + A^2B_u\Delta u(k) + AB_u\Delta u(k+1) + B_u\Delta u(k+2) + A^2B_d\Delta d(k).
\end{aligned}
$$ 

## 🚢基于MATLAB的三体船减摇控制
  [三体船的数学模型](#三体船的数学模型)
### 三体船的数学模型
