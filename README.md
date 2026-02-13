<img width="1920" height="940" alt="MPC without feed-forward" src="https://github.com/user-attachments/assets/7a3fa5e0-2ab8-4158-9e82-75548f439117" /># MPC控制入门
本项目将介绍无约束MPC控制的基本原理并附带一个matlab仿真，非常适合入门。
 
## 📄 无约束MPC控制的基本原理  
鉴于此处不方便渲染数学公式，请参考个人博客：https://alyxx17.github.io/posts/%E6%97%A0%E7%BA%A6%E6%9D%9FMPC%E5%9F%BA%E6%9C%AC%E5%8E%9F%E7%90%86/  


## 🚢基于MATLAB的三体船减摇控制  

**三体船的横摇模型**  

为简单起见，三体船的横摇模型被简化为二阶模型，即：  

$J \ddot\phi+B_{\phi}\dot\phi+C_{\phi}\phi=d+u_c$

其中,  

$J = 1.2e6$;        总横摇转动惯量 [kg·m^2]  

$B_\phi = 8.5e4$;    横摇阻尼系数 [N·m·s/rad]  

$C_\phi = 3.2e5$;    横摇恢复力矩系数 [N·m/rad]


**扰动（海浪）模拟**  

为简单起见，扰动被设置为以正弦波为基础加上随机数的形式。  

**对比与结果**



为了体现MPC的优势，分别对比了与开环控制和PID控制的效果。  

第一张图是有前馈的MPC,第二张图是无前馈的MPC。

<img width="1920" height="941" alt="MPC with feed-forward" src="https://github.com/user-attachments/assets/92afb651-5e55-460f-9381-2fa6aebd826c" />


<img width="1920" height="940" alt="MPC without feed-forward" src="https://github.com/user-attachments/assets/87f7be8f-0ead-4481-8b8a-d9d869eefea1" />  


