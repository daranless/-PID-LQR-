#include <stdio.h>
#include <webots/robot.h>

//设定参数
#define TIME_STEP 4
#define WheelRadius 0.1 //车轮半径
#define PI 3.1415926


/**
 * @brief 设备结构体
 */
typedef struct{

    WbDeviceTag A1Motor;
    WbDeviceTag A2Motor;
    WbDeviceTag A3Motor;
    WbDeviceTag A4Motor;
    WbDeviceTag PendulumSensor;
    WbDeviceTag PendulumGps;

}Device;

/**
 * @brief 观测器
 */
typedef struct 
{

  float ecd;/**读取的电机编码器数值 */
  float ecd_last;/**电机编码器上一次的数值 */
  float w_ecd;/**电机编码器速度 */

  float x;/**移动距离 */
  float dx;/**移动速度 */
  float GPSx;/**GPS反馈x */
  
}Observer;


/**
 * @brief PID结构体
 */
typedef struct 
{

    float Kp;/**比例增益 */
    float Ki;/**积分增益 */
    float Kd;/**微分增益 */

    float err;/*误差*/
    float err_sum;/*误差积分*/
    float last_err;/*前项误差*/
    float output;/*PID输出*/

}PID_IncTypeDef;

/**
 * @brief 输出参数结构体
 */
typedef struct 
{

  float Force;/**电机输入 */
  float Distance;/**电机输入 */
  float Speed;/**速度输入 */

}Output;