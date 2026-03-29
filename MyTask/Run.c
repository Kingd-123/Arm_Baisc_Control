#include "Run.h"
#include "usb_trans.h"
#include "usbd_cdc_if.h"

extern uint8_t ready;					   // 电机是否就绪标志位
Joint_t Joint[5];						   // 5个关节
uint8_t enable_Joint[5] = {1, 1, 1, 1, 1}; // 5个关节的使能标志位
uint8_t enable_feedforward[5] = {1};	   // 5个关节的前馈使能标志位
GPIO_PinState sttb; 				       // 吸盘开关状态
TaskHandle_t Motor_Drive_Handle;
void Motor_Drive(void *param)
{
	TickType_t Last_wake_time = xTaskGetTickCount();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET);// 开启吸盘

	for (;;)
	{
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, sttb); // 吸盘开关使能
		for (uint8_t i = 0; i < 5; i++)
		{
			PID_Control(Joint[i].Rs_motor.state.rad, Joint[i].exp_rad + Joint[i].pos_offset, &Joint[i].pos_pid);
			PID_Control(Joint[i].Rs_motor.state.omega, Joint[i].pos_pid.pid_out + Joint[i].exp_omega, &Joint[i].vel_pid);
			RobStrideMotionControl(&Joint[i].Rs_motor,Joint[i].Rs_motor.motor_id , ((Joint[i].vel_pid.pid_out * enable_Joint[i])+ (Joint[i].exp_torque*enable_feedforward[i])), 0, 0, 0,0);
			if(i==2)
			vTaskDelay(1);
		}
		vTaskDelayUntil(&Last_wake_time, pdMS_TO_TICKS(2));
	}
}

Arm_t arm_t;
TaskHandle_t MotorSendTask_Handle;

SemaphoreHandle_t cdc_recv_semphr;
Arm_t arm_Rec_t;
uint16_t cur_recv_size;

void CDC_Recv_Cb(uint8_t *src, uint16_t size)
{
	cur_recv_size = size;
	if (((Arm_t *)src)->pack_type == 0x01)
	{
		memcpy(&arm_Rec_t, src, sizeof(arm_Rec_t));
		xSemaphoreGive(cdc_recv_semphr);
	}
}

void MotorSendTask(void *param) // 将电机的数据发送到PC上
{
	TickType_t Last_wake_time = xTaskGetTickCount();
	USB_CDC_Init(CDC_Recv_Cb, NULL, NULL);
	arm_t.pack_type = 1;

	for (;;)
  {
		for (uint8_t i = 0; i < 5; i++)
	{
		float raw_rad   = (Joint[i].Rs_motor.state.rad - Joint[i].pos_offset) * Joint[i].inv_motor;
		float raw_omega = Joint[i].Rs_motor.state.omega * Joint[i].inv_motor;
		float raw_torque = Joint[i].Rs_motor.state.torque * Joint[i].inv_motor;

		if (i == 0) // 云台关节有 2.8 的减速比
		{
        float ratio = 2.8f;
        arm_t.joints[i].rad    = raw_rad / ratio;
        arm_t.joints[i].omega  = raw_omega / ratio;  
        arm_t.joints[i].torque = raw_torque * ratio; 
		}
		else 
		{
        arm_t.joints[i].rad    = raw_rad;
        arm_t.joints[i].omega  = raw_omega;
        arm_t.joints[i].torque = raw_torque;
		}
	}
		CDC_Transmit_FS((uint8_t *)&arm_t, sizeof(arm_t));
		vTaskDelayUntil(&Last_wake_time, pdMS_TO_TICKS(20));
  }
}

uint8_t count = 0; // 接收数据的次数
TaskHandle_t MotorRecTask_Handle;
void MotorRecTask(void *param) // 从PC接收电机数据
{
	TickType_t last_wake_time = xTaskGetTickCount();

	cdc_recv_semphr = xSemaphoreCreateBinary();
	xSemaphoreTake(cdc_recv_semphr, 0);

	for (;;)
	{
		if (xSemaphoreTake(cdc_recv_semphr, pdMS_TO_TICKS(200)) == pdTRUE)
		{
			count++;
			Joint[0].exp_rad = arm_Rec_t.joints[0].rad*Transmission* Joint[0].inv_motor;
			Joint[0].exp_omega = arm_Rec_t.joints[0].omega*Transmission* Joint[0].inv_motor;
			Joint[0].exp_torque = arm_Rec_t.joints[0].torque/Transmission* Joint[0].inv_motor;

			Joint[1].exp_rad = arm_Rec_t.joints[1].rad* Joint[1].inv_motor;
			Joint[1].exp_omega = arm_Rec_t.joints[1].omega* Joint[1].inv_motor;
			Joint[1].exp_torque = arm_Rec_t.joints[1].torque* Joint[1].inv_motor;

			Joint[2].exp_rad = arm_Rec_t.joints[2].rad * Joint[2].inv_motor;
			Joint[2].exp_omega = arm_Rec_t.joints[2].omega * Joint[2].inv_motor;
			Joint[2].exp_torque = arm_Rec_t.joints[2].torque * Joint[2].inv_motor;

			Joint[3].exp_rad = arm_Rec_t.joints[3].rad * Joint[3].inv_motor;
			Joint[3].exp_omega = arm_Rec_t.joints[3].omega * Joint[3].inv_motor;
			Joint[3].exp_torque = arm_Rec_t.joints[3].torque * Joint[3].inv_motor;

			Joint[4].exp_rad = arm_Rec_t.joints[4].rad * Joint[4].inv_motor;
			Joint[4].exp_omega = arm_Rec_t.joints[4].omega* Joint[4].inv_motor;
			Joint[4].exp_torque = arm_Rec_t.joints[4].torque* Joint[4].inv_motor;
		}
	}
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	if (hcan->Instance == CAN1)
	{
		uint8_t buf[8];
		uint32_t ID = CAN_Receive_DataFrame(&hcan1, buf);

		RobStrideRecv_Handle(&Joint[1].Rs_motor, &hcan1, ID, buf);
		RobStrideRecv_Handle(&Joint[2].Rs_motor, &hcan1, ID, buf);
	}
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	if (hcan->Instance == CAN2)
	{
		uint8_t buf[8];
		uint32_t ID = CAN_Receive_DataFrame(&hcan2, buf);
		RobStrideRecv_Handle(&Joint[0].Rs_motor, &hcan2, ID, buf);
		RobStrideRecv_Handle(&Joint[3].Rs_motor, &hcan2, ID, buf);
		RobStrideRecv_Handle(&Joint[4].Rs_motor, &hcan2, ID, buf);
	}
}
