#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Timer.h"
#include "Key.h"
#include "AD.h"
#include "NRF24L01.h"

uint8_t KeyNum;

uint16_t AD_LH, AD_LV, AD_RH, AD_RV;
int8_t LH, LV, RH, RV;
uint8_t KEY;

uint8_t Flag;

uint8_t SendFlag;
uint8_t SuccessRatio;

uint8_t Mode;

int8_t DataProcess(uint16_t ADValue);
uint8_t CalculateSuccessRatio(uint8_t SendFlag);

// 遥控器主循环采集操纵量，按定时标志发包，并刷新当前页面。
int main(void)
{
	OLED_Init();
	NRF24L01_Init();
	Key_Init();
	AD_Init();
	
	Timer_Init();
	
	
	while (1)
	{
		KeyNum = Key_GetNum();
		if (KeyNum)
		{
			// 保留最新键码，发送成功后再清零，避免两次发包之间的短按丢失。
			KEY = KeyNum;
		}
		// 9 号键切换摇杆页和车辆状态页，同时改变下一帧的回传请求。
		if (KeyNum == 9)
		{
			Mode = !Mode;
			OLED_Clear();
		}
		
		// 按左横、左纵、右横、右纵的顺序读取四路摇杆。
		AD_LH = AD_GetValue(ADC_Channel_0);
		AD_LV = AD_GetValue(ADC_Channel_1);
		AD_RH = AD_GetValue(ADC_Channel_2);
		AD_RV = AD_GetValue(ADC_Channel_3);
		
		LH = DataProcess(AD_LH);
		LV = DataProcess(AD_LV);
		RH = DataProcess(AD_RH);
		RV = DataProcess(AD_RV);
		
		// 每 100 ms 请求一次发送。字节 0 为模式，1 到 4 为摇杆，5 为按键。
		if (Flag == 1)
		{
			NRF24L01_TxPacket[0] = Mode;
			NRF24L01_TxPacket[1] = LH;
			NRF24L01_TxPacket[2] = LV;
			NRF24L01_TxPacket[3] = RH;
			NRF24L01_TxPacket[4] = RV;
			NRF24L01_TxPacket[5] = KEY;
			
			SendFlag = NRF24L01_Send();
			
			SuccessRatio = CalculateSuccessRatio(SendFlag);
			
			if (SendFlag == 1)
			{
				KEY = 0;
			}
			
			Flag = 0;
		}
		
		OLED_Printf(0, 0, OLED_8X16, "Sig:%02d", SuccessRatio);
		
		if (Mode == 0)
		{
			OLED_Printf(0, 16, OLED_8X16, "LH:%+04d", LH);
			OLED_Printf(0, 32, OLED_8X16, "LV:%+04d", LV);
			OLED_Printf(64, 16, OLED_8X16, "RH:%+04d", RH);
			OLED_Printf(64, 32, OLED_8X16, "RV:%+04d", RV);
		}
		else
		{
			if (NRF24L01_Receive() == 1)
			{
				uint8_t ID = NRF24L01_RxPacket[0];
				// 车端回复中，两个 PWM 按有符号字节读取，三个浮点数从偏移 4 开始。
				if (ID == 0x02)
				{
					int8_t LeftPWM = NRF24L01_RxPacket[1];
					int8_t RightPWM = NRF24L01_RxPacket[2];
					float Angle = *(float *)&NRF24L01_RxPacket[4];
					float LeftSpeed = *(float *)&NRF24L01_RxPacket[8];
					float RightSpeed = *(float *)&NRF24L01_RxPacket[12];
					
					OLED_Printf(0, 16, OLED_8X16, "Angle:%+06.1f", Angle);
					OLED_Printf(0, 32, OLED_8X16, "PWM:%+05d %+05d", LeftPWM, RightPWM);
					OLED_Printf(0, 48, OLED_8X16, "Spd:%+05.1f %+05.1f", LeftSpeed, RightSpeed);
				}
			}
		}
		
		OLED_Update();
	}
}

// 以 2048 为中心设置正负 100 的死区，再将有效行程缩放至 -100 到 100。
int8_t DataProcess(uint16_t ADValue)
{
	int16_t Value;
	
	Value = ADValue - 2048;
	
	//-2048 ~ 2047
	
	if (Value > 100)
	{
		Value -= 100;
	}
	else if (Value < -100)
	{
		Value += 100;
	}
	else
	{
		Value = 0;
	}
	
	//-1948 ~ 1947
	
	Value = Value * 101 / 1949;
	
	//-100 ~ 100
	
	return Value;
}

// 循环记录最近十次发送结果。屏幕 Sig 显示成功次数，范围为 0 到 10。
uint8_t CalculateSuccessRatio(uint8_t SendFlag)
{
	static uint8_t SendFlagArray[10];
	static uint8_t p;
	uint8_t i, SuccessCount;
	
	SendFlagArray[p] = SendFlag;
	p ++;
	p %= 10;
	
	SuccessCount = 0;
	for (i = 0; i < 10; i ++)
	{
		if (SendFlagArray[i] == 1)
		{
			SuccessCount ++;
		}
	}
	
	return SuccessCount;
}

// 每毫秒更新按键状态，每累计 100 次通知主循环发包。
void TIM1_UP_IRQHandler(void)
{
	static uint16_t Count;
	
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		Key_Tick();
		
		Count ++;
		if (Count >= 100)
		{
			Count = 0;
			
			Flag = 1;
		}
		
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
	}
}
