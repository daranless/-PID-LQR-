clear;
%% cart-pole properties
%设定系统参数
global M m l
M = 0.5;%机体重量（不算轮子）
m = 0.5;%顶部重物重量（不算摆杆）
l = 0.3;%摆杆长度
g = 9.81;
%% cart-pole initial condition
x_0 = 0;%起始x位置
y_0 = 0.155;%起始y位置
InitDeg = 0;%起始摆杆位置
wheel_damping = 1e-4;%阻尼系数
joint_damping = 1e-4;%阻尼系数