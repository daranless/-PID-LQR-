clear;
%% cart-pole properties
global M m l K_LQR g  %定义全局变量
M = 0.5;%小车质量
m = 0.5;%负载重量
l = 0.3;%摆杆长度
g = 9.81;
%% cart-pole initial condition
x_0 = 0;%初始x位置
y_0 = 0.155;%初始y位置
InitDeg = 0   ;%初始角度
wheel_damping = 1e-4;%阻尼系数
joint_damping = 1e-4;
%% Lagrange Analysis
% 小车位置(x,y)
% 小车速度(dx,dy)
% 倒立摆重物质心位置(x-lsin(q),y+h_cart/2+l*cos(q))
% 拉格朗日量=系统总动能T-系统总势能V
% T = 0.5*M*dx^2 + 0.5*((dx-l*cos(q)*dq)^2+(-l*sin(q)*dq)^2)
% 只考虑重力势能：
% V = m*g*l*cos(q)+h_cart*0.5
% L = 0.5*(M+m)*(dx^2)+0.5*m*(l^2)*(dq)^2-m*l*cos(q)*dq*dx-m*g*l*cos(q)
% 有：
% (M+m)*ddx+m*l*sin(q)*(dq)^2-m*l*cos(q)*ddq=F
% m*l*l*ddq+m*l*cos(q)*ddx-m*g*l*sin(q)=0
% 进行线性化即q->0有sin(q)=q cos(q)=1
% (M+m)*ddx-m*l*ddq=F
% m*l*l*ddq-m*l*ddx-m*g*l*q=0
% 因此可以得到状态方程
% d[x;q;dx;dq]/dt=[0 0 1 0;0 0 0 1;0 mg/M 0 0;0 ((M+m)*g)/(m*l) 0 0]*[x;q;dx;dq] + [0;0;1/M;1/(M*l)]
% output = [x;q;dx;dq] = eye(4)*[x;q;dx;dq]+[0;0;0;0]
%% Controller
LQR = 1;

if LQR
    K_LQR = cartPoleLQR;%其中，K_LQR就是lqr所计算出来的反馈矩阵
    disp(K_LQR);
end

