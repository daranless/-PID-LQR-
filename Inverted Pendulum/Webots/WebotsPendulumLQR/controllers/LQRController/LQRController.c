#include "stdio.h"
#include "math.h"
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include "LQRController.h"
#include <webots/gps.h>


static float delta_t;//时间差
static const float A[4] = {   -1.7321f,   25.2166f,   -2.3538f,    3.4481f};//LQRK矩阵

//结构体命名
static Device devices;
static Observer Pendulum;
static Output OutputMotor;
static BodyData Body;

/**
 * 
 * @brief  Webots设备与参数初始化。
 * 
 */
static void WB_Devices_Init(void){

const int time_step = wb_robot_get_basic_time_step();//设定系统时间

//设备命名
devices.A1Motor = wb_robot_get_device("A1Motor");
devices.A2Motor = wb_robot_get_device("A2Motor");
devices.A3Motor = wb_robot_get_device("A3Motor");
devices.A4Motor = wb_robot_get_device("A4Motor");
devices.PendulumSensor = wb_robot_get_device("PendulumSensor");
devices.PendulumGps = wb_robot_get_device("BodyGps");


//设备使能
wb_position_sensor_enable(devices.PendulumSensor,time_step);
wb_gps_enable(devices.PendulumGps,time_step);

}

/**
 * 
 * @brief  LQR控制器
 * 
 */
float LQRController(const float a[4], const BodyData *b) {

    OutputMotor.Force = a[0] * b->x  +//计算矩阵
           a[1] * b->q  +
           a[2] * b->dx +
           a[3] * b->dq;
    return OutputMotor.Force;
    
}

/**
 * 
 * @brief  监视器
 * 
 */
void Monitor(){

  printf("Body.x: %.4f\n",Body.x);
  printf("Pendulum.GPSx: %.4f\n",Pendulum.GPSx);
  printf("Body.dx: %.4f\n",Body.dx);
  printf("Body.q: %.4f\n",Body.q);
  printf("Body.dq: %.4f\n",Body.dq);

  printf("OutputMotor.Force:%.4f\n",OutputMotor.Force);

  printf("-----------------\n");

}

/**
 * 
 * @brief  获取传感器数据——观测器
 * 
 */
static void WB_Get_Pos_Sensor_Info(){

delta_t = 0.001f * TIME_STEP;//转为单位时间
Pendulum.q = wb_position_sensor_get_value(devices.PendulumSensor);//获取摆杆转动角度（rad）
const double *position = wb_gps_get_values(devices.PendulumGps);  // 获取三维坐标x（m）
Pendulum.GPSx = position[0];//仅仅读取x的值

// 计算速度
Pendulum.DGPSx = (Pendulum.GPSx - Pendulum.GPS_last) / delta_t;  // 线速度 (m/s)
Pendulum.Dq = (Pendulum.q - Pendulum.q_last) / delta_t;   // 角速度 (rad/s)

Pendulum.GPS_last = Pendulum.GPSx;//存储参数
Pendulum.q_last = Pendulum.q;


  Body.x = Pendulum.GPSx;//传递参数至Body结构体
  Body.dx = Pendulum.DGPSx;
  Body.q = Pendulum.q;
  Body.dq = Pendulum.Dq;

}


/**
 * 
 * @brief  电机控制
 * 
 */
void MotorFcn(){

//设定滤波器，角度超过一定值不予执行

  wb_motor_set_force(devices.A1Motor, -OutputMotor.Force);
  wb_motor_set_force(devices.A2Motor, -OutputMotor.Force);
  wb_motor_set_force(devices.A3Motor, -OutputMotor.Force);
  wb_motor_set_force(devices.A4Motor, -OutputMotor.Force);

}

/**
 * 
 * @brief  控制主函数
 * 
 */
void BalanceTask(){

WB_Get_Pos_Sensor_Info();//获取传感器数据
Monitor();//启动监视器
LQRController(A, &Body);
MotorFcn();//电机控制启动

}

int main(int argc, char **argv) {

  wb_robot_init();//软件初始化
  WB_Devices_Init();//设备初始化

  while (wb_robot_step(TIME_STEP) != -1) {
    BalanceTask();//任务执行
  };

  wb_robot_cleanup();

  return 0;
}
