//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : External_INT.C
//[*]	Date : 2016-07-20
//[*]	Program version : 1.0	Copyright U&I inc,co.
//[*]	Program by Mok Jinmin(DaeGal)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#include "main.h"
	#include "ETC_Define.h"
	#include "External_INT.h"

//									   3,  5,  10,       20,       30,       40,       50,         60,         70,   75		       [m/sec]
const int16_t	JY_WS161B_TABLE[] = { 54, 90, 193, 287, 382, 470, 558, 651, 743, 832, 921, 1020, 1119, 1198, 1276, 1355		};	// [  Hz ]
const int16_t	WL_WS100H_TABLE[] = { 54, 90, 193, 287, 382, 470, 558, 651, 743, 832, 921, 1020, 1119, 1198, 1276, 1355		};	// [  Hz ]

void EXTI0_Configuration(void)
{
	NVIC_InitTypeDef	NVIC_InitStructure;
	EXTI_InitTypeDef	EXTI_InitStructure;

	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource0);

	EXTI_InitStructure.EXTI_Line    = EXTI_Line0;
	EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);

	EXTI_ClearITPendingBit(EXTI_Line0);

	NVIC_InitStructure.NVIC_IRQChannel                   = EXTI0_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x0F;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0x0F;
	NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

void EXTI0_IRQHandler(void)
{
	uint8_t		i, cnt = 0;

	if(EXTI_GetITStatus(EXTI_Line0) != RESET)	{

		for(i=0; i<200; i++)	{
			if(WS1_PIN != 0)	cnt++;
			else				cnt = 0;
		}
		if(cnt >= 200)	Measure[WS1].PulseCountNow++;

		LED1_TG;

		EXTI_ClearITPendingBit(EXTI_Line0);
	}
}

void EXTI2_Configuration(void)
{
	NVIC_InitTypeDef	NVIC_InitStructure;
	EXTI_InitTypeDef	EXTI_InitStructure;

	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource2);

	EXTI_InitStructure.EXTI_Line    = EXTI_Line2;
	EXTI_InitStructure.EXTI_Mode    = EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);

	EXTI_ClearITPendingBit(EXTI_Line2);

	NVIC_InitStructure.NVIC_IRQChannel                   = EXTI2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0x0F;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 0x0F;
	NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
}

void EXTI2_IRQHandler(void)
{
	uint8_t		i, cnt = 0;

	if(EXTI_GetITStatus(EXTI_Line2) != RESET)	{

		for(i=0; i<200; i++)	{
			if(WS2_PIN != 0)	cnt++;
			else				cnt = 0;
		}
		if(cnt >= 200)	Measure[WS2].PulseCountNow++;

		EXTI_ClearITPendingBit(EXTI_Line2);
	}
}

void Sample_Frequency(uint8_t pos)
{
	uint16_t	i, MaxFre;
	double		cVal;

	switch(Measure[pos].SensorModel)	{
		case WS_RM_Young_05103		:
		case WS_RM_Young_05106		:	MaxFre =    820;
										break;

		case WS_WL_WS100H			:	MaxFre =   2000;
										break;

		case WS_WWA_100				:	MaxFre =   2200;
										break;

		default						:	MaxFre =  65535;
										break;
	}

	if(Measure[pos].PulseCount < MaxFre)	{
		Measure[pos].Frequency03[Measure[pos].FrequencyP03++] = Measure[pos].PulseCount;
		if(Measure[pos].FrequencyP03 >= 3)	Measure[pos].FrequencyP03 = 0;

		cVal = 0.0;
		for(i=0; i< 3; i++)	cVal += Measure[pos].Frequency03[i];
		Measure[pos].FreValue = cVal / 3.0;

		Measure[pos].FreValue -= 1.0;

		if(Measure[pos].FreValue < 1.0)		Measure[pos].FreValue  = 0.0;
		if(Measure[pos].FreValue > 0.0)		Measure[pos].FreValue += 4.0;
	}
}

float Fre_Calculate(uint8_t CH, double FreVal)
{
	short int	i, iVal;
	float		a_d, t_u, t_v, t_s, t_d = 0.0;
	float		RetrunVal = -999.9;

	if(Measure[CH].SensorCode == Etc)	{
		switch(Measure[CH].SensorModel)		{
			case RPM_Detect				:	RetrunVal = (FreVal / Measure[CH].PoleSuu) * 60.0;
											RetrunVal += CFG.P.CH[CH].Offset;
											if(RetrunVal < 0.0)		RetrunVal = 0.0;
											break;
			default						:	RetrunVal = -999.9;
											break;
		}
	}

	if(Measure[CH].SensorCode == Wind_Speed)	{
		switch(Measure[CH].SensorModel)		{
			case WS_RM_Young_05103		:
			case WS_RM_Young_05106		:	RetrunVal = FreVal * Measure[CH].ValPerPuls;
											break;

			case WS_WL_WS100H			:	if(FreVal <= 0.0)	RetrunVal = 0.0;
											else	if(FreVal <= (float)(WL_WS100H_TABLE[0]))	{
												Measure[CH].WsVal = 3.0 / (float)(WL_WS100H_TABLE[0]);
												RetrunVal = Measure[CH].WsVal * FreVal;
											} else	if(FreVal > (float)(WL_WS100H_TABLE[0]) && FreVal <= (float)(WL_WS100H_TABLE[1]))	{
												Measure[CH].NewValue = WL_WS100H_TABLE[1];
												Measure[CH].OldValue = WL_WS100H_TABLE[0];
												Measure[CH].WsVal  = 2.0 / (float)(Measure[CH].NewValue - Measure[CH].OldValue);
												RetrunVal = ((Measure[CH].WsVal * FreVal) - (Measure[CH].WsVal * (float)(Measure[CH].OldValue)) + 3.0);
											} else	{
												Measure[CH].OldValue = WL_WS100H_TABLE[1];
												Measure[CH].WsBy = 5.0;
												for(i=2; i<16; i++)		{
													Measure[CH].WsBy += 5.0;
													Measure[CH].NewValue  = WL_WS100H_TABLE[i];
													if(FreVal < (float)(Measure[CH].NewValue) && FreVal >= (float)(Measure[CH].OldValue))	{
														Measure[CH].WsVal = (float)(Measure[CH].WsBy - (Measure[CH].WsBy - 5.0)) / ((float)(Measure[CH].NewValue - Measure[CH].OldValue));
														RetrunVal = (Measure[CH].WsVal * FreVal)-(Measure[CH].WsVal * (float)(Measure[CH].OldValue))+( Measure[CH].WsBy - 5.0);
														break;
													} else	Measure[CH].OldValue = Measure[CH].NewValue;
												}
											}
											break;

			case WS_WWA_100				:	RetrunVal = FreVal * Measure[CH].ValPerPuls;
											break;

			default						:	RetrunVal = -999.9;
											break;
		}

		Measure[CH].Sen_spd = RetrunVal;

		if((Measure[CH-1].Car_dir >= 0.0) && (Measure[CH].Car_spd >= 0.0))	{
			iVal = (short int)((Measure[CH-1].MeasureData + Measure[CH-1].Car_dir + 180.0) * 10.0);
			iVal = iVal % 3600;
			a_d = (double)(iVal) /10.0;

			t_u = cos((Measure[CH-1].Car_dir * (M_PI / 180))) * ABS(Measure[CH].Car_spd) + cos((a_d * (M_PI / 180))) * ABS(Measure[CH].Sen_spd);
			t_v = sin((Measure[CH-1].Car_dir * (M_PI / 180))) * ABS(Measure[CH].Car_spd) + sin((a_d * (M_PI / 180))) * ABS(Measure[CH].Sen_spd);

			t_s = sqrt(pow(t_u, 2.0) + pow(t_v, 2.0));

			RetrunVal = t_s;

			if(t_s < 0.05)	t_d = 0.0;
			else	{
				if(t_u == 0. && t_v  > 0.)	t_d = 0.0;
				if(t_u == 0. && t_v  < 0.)	t_d = 180.0;
				if(t_v == 0. && t_u  > 0.)	t_d = 19.0;
				if(t_v == 0. && t_u  < 0.)	t_d = 270.0;
				if(t_u == 0. && t_v == 0.)	t_d = a_d;
				t_d = atan2(t_v, t_u) * (180 / M_PI);
				iVal = (short int)((t_d + 180.0) * 10.0);
				iVal = iVal % 3600;
				t_d = (double)(iVal) /10.0;
			}
			if(t_d >= 359.9)	t_d = 0.0;
			Measure[CH-1].MeasureData = t_d;
		}
		if(RetrunVal != -999.9)		{
			RetrunVal += CFG.P.CH[CH].Offset;
			if(RetrunVal >= 100.0)	RetrunVal = 100.0;
			if(RetrunVal <    0.0)	RetrunVal =   0.0;
		}
	}
	return	RetrunVal;
}
