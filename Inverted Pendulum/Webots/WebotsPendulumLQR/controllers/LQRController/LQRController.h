#include <stdio.h>
#include <webots/robot.h>

#define TIME_STEP 2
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
  float q;/**读取的电机编码器数值 */
  float q_last;/**电机编码器上一次的数值 */
  float Dq;/**电机编码器速度 */

  float GPSx;/**移动距离 */
  float DGPSx;/**移动速度 */
  float GPS_last;/**GPS上一次的数值 */
}Observer;

/**
 * @brief 传入控制器的数值（再次确认）
 */
typedef struct {
    float x;   // 位置
    float q;   // 角度
    float dx;  // 速度
    float dq;  // 角速度
} BodyData;

/**
 * @brief 输出参数结构体
 */
typedef struct 
{
  float Force;/**电机输入 */
  float Distance;/**电机输入 */

}Output;