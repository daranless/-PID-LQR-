function Fx = LQRControl(states)

global K_LQR
%% desired commands:
%用于计算输出值，其中X_des即期望值
X_des = [0;0;0;0];
Fx = K_LQR*(X_des - states);

end