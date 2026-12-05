#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "LED.h"
#include "Timer.h"
#include "Key.h"
#include "RP.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "AD.h"
#include "PID.h"

#define CENTER_ANGLE		2020
#define CENTER_RANGE        500
#define START_PWM           40
#define START_TIME          100

uint8_t KeyNum;
uint8_t RunState;
uint16_t Angle;
int16_t Speed,Location;


PID_t AngleInner = {
	.Target = CENTER_ANGLE,
	
	.Kp = 0.4,
	.Ki = 0.05,
	.Kd = 0.3,
	
	.OutMax = 100,
	.OutMin = -100,
};

PID_t LocationOut = {
	.Target = 0,
	
	.Kp = 0.4,
	.Ki = 0,
	.Kd = 2,
	
	.OutMax = 100,
	.OutMin = -100,
};

int main(void)
{

	OLED_Init();
	LED_Init();
	Key_Init();
	RP_Init();
	Motor_Init();
	Encoder_Init();
	Serial_Init();
	AD_Init();
	
	Timer_Init();
	
	while (1)
	{	
		KeyNum = Key_GetNum();
		
		if(KeyNum == 1)
		{
			if(RunState == 0)
			{
				RunState = 21;
			}
			else
			{
				RunState = 0;
			}
		}
		if (KeyNum == 2)			
		{
			LocationOut.Target += 408;		
			if (LocationOut.Target > 4080)	
			{
				LocationOut.Target = 4080;	
			}
		}
		if (KeyNum == 3)			
		{
			LocationOut.Target -= 408;		
			if (LocationOut.Target < -4080)	
			{
				LocationOut.Target = -4080;	
			}
		}
		if(RunState)
		{
			LED_ON();
		}
		else
		{
			LED_OFF();
		}
		
//		AngleInner.Kp = RP_GetValue(1) / 4095.0 * 1;
//		AngleInner.Ki = RP_GetValue(2) / 4095.0 * 1;
//		AngleInner.Kd = RP_GetValue(3) / 4095.0 * 1;
//		LocationOut.Kp = RP_GetValue(1) / 4095.0 * 1;
//		LocationOut.Ki = RP_GetValue(2) / 4095.0 * 1;
//		LocationOut.Kd = RP_GetValue(3) / 4095.0 * 1;
		
		OLED_Printf(0,0,OLED_6X8,"Angle");
		OLED_Printf(0,12,OLED_6X8,"Kp:%05.3f",AngleInner.Kp);
		OLED_Printf(0,20,OLED_6X8,"Ki:%05.3f",AngleInner.Ki);
		OLED_Printf(0,28,OLED_6X8,"Kd:%05.3f",AngleInner.Kd);
		OLED_Printf(0,40,OLED_6X8,"Tar:%04.0f",AngleInner.Target);
		OLED_Printf(0,48,OLED_6X8,"Act:%04d",Angle);
		OLED_Printf(0,56,OLED_6X8,"Out:%+04.0f",AngleInner.Out);
	
		OLED_Printf(64,0,OLED_6X8,"Location");
		OLED_Printf(64,12,OLED_6X8,"Kp:%05.3f",LocationOut.Kp);
		OLED_Printf(64,20,OLED_6X8,"Ki:%05.3f",LocationOut.Ki);
		OLED_Printf(64,28,OLED_6X8,"Kd:%05.3f",LocationOut.Kd);
		OLED_Printf(64,40,OLED_6X8,"Tar:%+05.0f",LocationOut.Target);
		OLED_Printf(64,48,OLED_6X8,"Act:%05d",Location);
		OLED_Printf(64,56,OLED_6X8,"Out:%+04.0f",LocationOut.Out);
		OLED_Update();

	}
}

void TIM1_UP_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) == SET)
	{
		static uint16_t count0,count1, count2,CountTime;
		static uint16_t Angle0,Angle1,Angle2;
		Key_Tick();
		
		Angle = AD_GetValue();
		Speed = Encoder_Get();
		Location += Speed;
		
		if (RunState == 0)
		{
			Motor_SetPWM(0);
		}
		else if(RunState == 1)
		{
			count0++;
			if(count0 >= 40)
			{
				count0 = 0;
				Angle2 = Angle1;
				Angle1 = Angle0;
				Angle0 = AD_GetValue();
				
				if(Angle0 > CENTER_ANGLE + CENTER_RANGE 
				&& Angle1 > CENTER_ANGLE + CENTER_RANGE 
				&& Angle2 > CENTER_ANGLE + CENTER_RANGE
				&& Angle1 < Angle0
				&& Angle1 < Angle2)
				{
					RunState = 21;
				}
				if(Angle0 < CENTER_ANGLE - CENTER_RANGE 
				&& Angle1 < CENTER_ANGLE - CENTER_RANGE 
				&& Angle2 < CENTER_ANGLE - CENTER_RANGE
				&& Angle1 > Angle0
				&& Angle1 > Angle2)
				{
					RunState = 31;
				}
				if(Angle0 > CENTER_ANGLE - CENTER_RANGE + 80
				&& Angle0 < CENTER_ANGLE + CENTER_RANGE - 80
				&& Angle1 > CENTER_ANGLE - CENTER_RANGE + 80
				&& Angle1 < CENTER_ANGLE + CENTER_RANGE - 80)
				{
					Location = 0;
					AngleInner.ErrorInt = 0;
					LocationOut.ErrorInt = 0;
					//带积分项的PID控制器启动时，先将误差累积清零
					RunState = 4;
				}
			}
		}
		else if(RunState == 21)
		{
			Motor_SetPWM(START_PWM);
			CountTime = START_TIME;
			RunState = 22;
		}
		else if(RunState == 22)
		{
			CountTime--;
			if(CountTime == 0)
			{
				RunState = 23;
			}	
		}
		else if(RunState == 23)
		{
			Motor_SetPWM(-START_PWM);
			CountTime = START_TIME;
			RunState = 24;
		}
		else if(RunState == 24)
		{
			CountTime--;
			if(CountTime == 0)
			{
				Motor_SetPWM(0);
				RunState = 1;
			}
		}
		else if(RunState == 31)
		{
			Motor_SetPWM(-START_PWM);
			CountTime = START_TIME;
			RunState = 32;
		}
		else if(RunState == 32)
		{
			CountTime--;
			if(CountTime == 0)
			{
				RunState = 33;
			}
		}
		else if(RunState == 33)
		{
			Motor_SetPWM(START_PWM);
			CountTime = START_TIME;
			RunState = 34;
		}
		else if(RunState == 34)
		{
			CountTime--;
			if(CountTime == 0)
			{
				Motor_SetPWM(0);
				RunState = 1;
			}
		}
		else if(RunState == 4)
		{	
			if( !(Angle < CENTER_ANGLE + CENTER_RANGE 
				&& Angle > CENTER_ANGLE - CENTER_RANGE))
			{
				RunState = 0;
			}
			
			count1 ++;
			if(count1 >= 5)
			{
				count1 = 0;
				AngleInner.Actual = Angle;	
				PID_Update(&AngleInner);
				Motor_SetPWM(AngleInner.Out);
				
			}	
			
			count2 ++;
			if(count2 >= 15)
			
				count2 = 0;
				LocationOut.Actual = Location;
				PID_Update(&LocationOut);
				AngleInner.Target = CENTER_ANGLE - LocationOut.Out;
			}
		
		}
		TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
}


