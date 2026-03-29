#ifndef __RUN_H__
#define __RUN_H__

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "RobStride2.h"
#include "motorEx.h"

#define Transmission 2.8f
#pragma pack(1)

typedef struct{
    float rad;
    float omega;
    float torque;
}Motor_t;

typedef struct{
    int pack_type;
    Motor_t joints[6];
}Arm_t;

#pragma pack()

typedef struct{
    RobStride_t   Rs_motor;
    float pos_offset;
    int8_t inv_motor;// 电机方向取反标志位

    float exp_rad;   // 期望弧度
    float exp_omega; // 期望角速度
    float exp_torque;// 期望扭矩

    PID pos_pid;     // 位置环PID
    PID vel_pid;     // 速度环PID
}Joint_t;




void Motor_Drive(void *param);
void MotorSendTask(void *param);// 将电机的数据发送到PC上
void MotorRecTask(void *param);// 从PC接收电机的期望值

#endif
