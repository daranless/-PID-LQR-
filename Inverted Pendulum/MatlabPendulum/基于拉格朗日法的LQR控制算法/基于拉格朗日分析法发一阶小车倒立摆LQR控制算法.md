# 基于拉格朗日分析法的一阶小车倒立摆LQR控制算法

## 小车倒立摆的欧拉-拉格朗日动态推导

本文来自于：[小车倒立摆最优控制教程 - Part2 动态推导，LQR控制器设计以及在Simulink Simscape仿真验证_哔哩哔哩_bilibili](https://www.bilibili.com/video/BV1AF411R7T6/?spm_id_from=333.1365.top_right_bar_window_history.content.click&vd_source=8898853860539cfca35e3068ed109ca1)

![image-20250806203017422](C:\Users\daran\Desktop\LQR Inverted Pendulum\MatlabPendulum\基于拉格朗日法的LQR控制算法\图片\小车倒立摆模型.png)

状态量：
$$
x,q,\dot{x},\dot{q}
$$
控制量：
$$
F
$$
小车质心位置：
$$
(x,y)
$$
小车速度：
$$
(\dot{x},\dot{y})
$$
这里，模型简化了摆杆的质量，以简化模型

倒立摆重物质心位置：
$$
x_m = x - lsin(q)\\
y_m = y + \frac{h_{cart}}{2}+lcos(q)
$$
倒立摆重物的质心位置，即对其求导。

接下来利用欧拉-拉格朗日知道：
$$
拉格朗日量 = 系统总动能T-系统总势能V
$$
先计算系统的总动能T：
$$
T = \frac{1}{2}M\dot{x}^2+\frac{1}{2}m[(\dot{x}-lcos(q)\dot{q}^2)+(-lsin(q)\dot{q})^2]
$$
其中，第一项为小车的势能，后一项为倒立摆的势能

化简后可以得到系统的总动能：
$$
T =\frac{1}{2} (M+m)\dot{x}^2+\frac{1}{2}ml^2\dot{q}^2-mlcos(q)\dot{q}\dot{x}
$$
接下来计算系统的总势能，只考虑重力势能，这里我们将小车和重物的参考均为小车的质心：
$$
V = 0 + mglcos(q)+\frac{h_{cart}}{2}
$$
这样就看呀得到拉格朗日方程：
$$
\frac{d(\frac{\partial\mathcal{L}}{\partial\dot{q_j}})}{dt}-\frac{\partial\mathcal{L}}{\partial\dot{q_j}}=\mathcal{T}_i
$$

$$
\mathcal{L} =\frac{1}{2} (M+m)\dot{x}^2+\frac{1}{2}ml^2\dot{q}^2-mlcos(q)\dot{q}\dot{x}-mglcos(q)
$$

将状态量x和q带入公式可以得到：
$$
\frac{d(\frac{\partial\mathcal{L}}{\partial\dot{q_j}})}{dt}-\frac{\partial\mathcal{L}}{\partial\dot{q_j}}=F \\
\frac{d(\frac{\partial\mathcal{L}}{\partial\dot{q_j}})}{dt}-\frac{\partial\mathcal{L}}{\partial\dot{q_j}}=0
$$
由于只有X方向的力，旋转关节是不受控制的所以第二个公式的右侧为0

化简后可以得到两个动力学方程：
$$
(m+M)\ddot{x}+mlsin(q)\dot{q}^2-mlcos(q)\ddot{q} = F\\
ml^2\ddot{q}-mlcos(q)\ddot{x}-mglsin(q)=0
$$
由于旋转关节的角度q的三角函数，使得整个系统是非线性的，因此要进行线性化，在倒立摆模型中，由于倾斜角度q值不会太大，因此进行局部线性化：
$$
假设q趋向于0\\
可以得到sin(q)=q\\cos(q)=1
$$
进而上述的动力学方程可以化简为：
$$
(M+m)\ddot{x}-ml\ddot{q}=F\\
ml^2\ddot{q}-ml\ddot{x}-mglq=0
$$
这样就得到了线性化的动态模型，进而可以设计LQR控制器。

状态空间方程可以得到：
$$
\frac{d}{dt}
\begin{bmatrix}x\\q\\\dot{x}\\\dot{q}
\end{bmatrix}
=\begin{bmatrix}0&0&1&0\\0 & 0 &0&1\\0&mg/M&0&0\\0&(m+M)g/(Ml)&0&0
\end{bmatrix}
\begin{bmatrix}x\\q\\\dot{x}\\\dot{q}
\end{bmatrix}
+
\begin{bmatrix}0\\0\\1/M\\1/(ML)
\end{bmatrix}
$$
这样就得到了状态矩阵A和输入矩阵B:

输出矩阵为：
$$
output=\begin{bmatrix}x\\q\\\dot{x}\\\dot{q}
\end{bmatrix}=\begin{bmatrix}1&0&0&0\\0 & 1 &0&0\\0&0&1&0\\0&0&0&1
\end{bmatrix}
\begin{bmatrix}x\\q\\\dot{x}\\\dot{q}
\end{bmatrix}+\begin{bmatrix}0\\0\\0\\0
\end{bmatrix}
$$
这样就得到了单位矩阵C和前馈矩阵D

接下来就可以设计LQR控制器了

LQR算法待写...

这里我们期望：
$$
x_{des} = \begin{bmatrix}0\\0\\0\\0
\end{bmatrix} \\
则 u=K(x_d-x)
$$
则就获得了期望的输出u