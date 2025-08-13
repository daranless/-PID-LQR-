#include "stdio.h"
#include "math.h"
#include <webots/robot.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include "PIDController.h"
#include <webots/gps.h>

static float delta_t;//设定时间差

//结构体命名
static Device devices;
static Observer Pendulum;
static Output OutputMotor;

//双环PID参数初始化
static PID_IncTypeDef DistancePIDController = { .Kp = 0.15f  ,  .Ki = 0.0f, .Kd = 0.1f  };//位置环
static PID_IncTypeDef AnglePIDController    = { .Kp = 100.0f,  .Ki = 1.0f, .Kd = 30.0f };//角度环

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
 * @brief  增量PID控制算法
 * 
 */
float PID_Inc(float SetValue, float ActualValue, PID_IncTypeDef *pid)
{

  float err = SetValue - ActualValue;//误差计算

  float err_difference = err - pid->last_err;//差分
  pid->err_sum += err;//积分

  pid->output =  pid->Kp * (err) //计算PID
               + pid->Ki * (pid->err_sum) 
               + pid->Kd * (err_difference);  

  pid->last_err = err;//传递参数
  
  return pid->output;
}


/**
 * 
 * @brief  监视器
 * 
 */
void Monitor(){

    printf("PendulumSensor: %.4f\n",OutputMotor.Distance);//倾斜角度
    printf("OutputMotor.Force:%.4f\n",OutputMotor.Force);//PID输出
    printf("Pendulum.GPSx:%.4f\n",Pendulum.GPSx);//位移大小
    printf("-----------------\n");

}

/**
 * 
 * @brief  获取传感器数据——观测器
 * 
 */
static void WB_Get_Pos_Sensor_Info(){

  delta_t = 0.001f * TIME_STEP;//转为单位时间
  Pendulum.ecd = wb_position_sensor_get_value(devices.PendulumSensor);//获取摆杆转动角度
  const double *position = wb_gps_get_values(devices.PendulumGps);  // 获取三维坐标
  Pendulum.GPSx = position[0];//仅获取X方向的位移
}

/**
 * 
 * @brief  PID控制器
 * 
 */
float PIDController(float x,float Angle){

  float Targetx = 0;//设定期望距离
  float DistancePIDOutPut;//初始化距离PID输出值

  DistancePIDOutPut = PID_Inc(Targetx , x ,&DistancePIDController); //计算距离输出值
  OutputMotor.Force = PID_Inc(DistancePIDOutPut,Angle,&AnglePIDController);//计算角度控制环

  return OutputMotor.Force;

}

/**
 * 
 * @brief  电机控制
 * 
 */
void MotorFcn(){

  wb_motor_set_force(devices.A1Motor, OutputMotor.Force);
  wb_motor_set_force(devices.A2Motor, OutputMotor.Force);
  wb_motor_set_force(devices.A3Motor, OutputMotor.Force);
  wb_motor_set_force(devices.A4Motor, OutputMotor.Force);

}


/**
 * 
 * @brief  控制主函数
 * 
 */
void BalanceTask(){

  WB_Get_Pos_Sensor_Info();//获取传感器数据
  Monitor();//启动监视器
  PIDController(Pendulum.GPSx,Pendulum.ecd);//双环控制
  MotorFcn();//电机控制启动

}




/**
 * 
 * @brief  主函数
 * 
 */
int main(int argc, char **argv) {

  wb_robot_init();//软件初始化
  WB_Devices_Init();//设备初始化


  while (wb_robot_step(TIME_STEP) != -1) {

    BalanceTask();//任务执行

  };

  wb_robot_cleanup();

  return 0;
}
