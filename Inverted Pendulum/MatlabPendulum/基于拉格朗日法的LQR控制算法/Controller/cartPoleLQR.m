function K = cartPoleLQR
global M m l g
%% state space matrices:
%其中ABCD分别是系统状态空间方程四个矩阵
A = [0 0 1 0;
    0 0 0 1;
    0 (0.5*9.81/0.5) 0 0;
    0 (0.5*9.81+0.5*9.81)/(0.5*0.3) 0 0];
B = [0;0;1/0.5;1/(0.5*0.3)];
C = eye(4);
D = 0;
%% build ss system:
cartPole = ss(A,B,C,D);

%% LQR:
Q = diag([300 300 10 10]);%x q dx dq
R = 100;%f
K = lqr(cartPole,Q,R);
end