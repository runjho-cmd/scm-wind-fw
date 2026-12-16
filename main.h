#ifndef __MAIN_H__
#define __MAIN_H__

	#ifdef __cplusplus
		extern "C" {
	#endif

	#include "stm32f10x.h"

	#include <math.h>
	#include <stdio.h>
	#include <stdlib.h>
	#include <string.h>

	#define	WD1			0
	#define	WS1			1
	#define	WD2			2
	#define	WS2			3

//	#define	BD_Ver1		1
	#define	BD_Ver2		1

	#define LED1_LO		GPIOB->BRR  = GPIO_Pin_0
	#define LED1_HI		GPIOB->BSRR = GPIO_Pin_0
	#define LED1_TG		GPIOB->ODR ^= GPIO_Pin_0

	#define LED2_LO		GPIOB->BRR  = GPIO_Pin_1
	#define LED2_HI		GPIOB->BSRR = GPIO_Pin_1
	#define LED2_TG		GPIOB->ODR ^= GPIO_Pin_1

	#define	RY_WS1_LO	GPIOC->BRR  = GPIO_Pin_13
	#define	RY_WS1_HI	GPIOC->BSRR = GPIO_Pin_13
	#define	JY_WS1_LO	GPIOC->BRR  = GPIO_Pin_14
	#define	JY_WS1_HI	GPIOC->BSRR = GPIO_Pin_14

	#define	RY_WS2_LO	GPIOB->BRR  = GPIO_Pin_13
	#define	RY_WS2_HI	GPIOB->BSRR = GPIO_Pin_13
	#define	JY_WS2_LO	GPIOB->BRR  = GPIO_Pin_12
	#define	JY_WS2_HI	GPIOB->BSRR = GPIO_Pin_12

#ifdef	BD_Ver1
	#define	SET_PIN		(GPIOB->IDR & GPIO_Pin_0)
#endif

#ifdef	BD_Ver2
	#define	SET_PIN		(GPIOB->IDR & GPIO_Pin_6)
#endif

	#define	WS1_PIN		(GPIOA->IDR & GPIO_Pin_0)
	#define	WS2_PIN		(GPIOA->IDR & GPIO_Pin_2)

#pragma pack(push, 1)

typedef struct		{
	int16_t		ADvalue   [9];
	float		ReferValue[9];
	float		Offset;
}	field_t;

typedef struct		{
	uint8_t		ChkFLASH;
	uint8_t		ClientID;
	field_t		CH[4];
}	Config_t;

typedef union	{
	Config_t	P;
	uint8_t		Bytes[sizeof(Config_t)];
}	Config_u;

#pragma pack(pop)

	#define	BUF_SIZE	120

typedef	struct		{
	uint8_t		StPos;
	uint8_t		StFlag;
	uint8_t		RxSp,RxEp;
	uint8_t		TxSp,TxEp;
	uint8_t		R_Buff[BUF_SIZE];
	uint8_t		T_Buff[BUF_SIZE];
}	ComPort_t;

	#define		SensorMAX		8
	#define		SampleBUFF		10

typedef struct	{
	double			Speed_BL[12];
	uint8_t			Speed_pos;
	double			Speed_MAX;
	double			WdDir_Max;
	double			aDirSinTot;
	double			aDirCosTot;
}	WindGust_t;

typedef	struct	{
	uint8_t		SensorCode;
	uint8_t		SensorModel;
	uint8_t		SampleType;
	uint16_t	DeadTime;
	float		ValPerPuls;
	uint8_t		CH1_PullUp;
	float		StaMinValue;
	float		StaMaxValue;

	uint16_t	Cheater_Flag;
	float		PLS_Value;
	float		DI_Value;
	uint16_t	Port_Cheater;
	int32_t		Port_Set;

	 int32_t	SampleAD[SampleBUFF];
	 int8_t		SamplePos;
	 int32_t	NowAD_Val;
	 double		ResultVal;

	uint16_t	PulseCount;
	uint16_t	PulseCountNow;
	uint16_t	PulseCountOld;

	uint16_t	DeadFrequency;
	uint16_t	Frequency03[10];
	uint8_t		FrequencyP03;
	uint16_t	Frequency10[20];
	uint8_t		FrequencyP10;

	double		FreValue;

	int16_t		OldValue;
	int16_t		NewValue;

	float		WsBy;
	float		WsVal;
	float		PoleSuu;

	uint8_t		SensorStatus;
	float		MeasureData;
	float		RealData;

	float		Car_dir;
	float		Sen_spd;
	float		Car_spd;
}	Measure_t;

	extern	Config_u	CFG;
	extern	ComPort_t	Com1;
	extern	Measure_t	Measure[SensorMAX];
	extern	WindGust_t	WindGust[2];
	extern	volatile uint16_t	WdFastTick;

	extern	void		GPIO_Configuration		(void);
	extern	void		RCC_Configuration		(void);

	extern	void		Delay_us				(uint32_t nCount);
	extern	void		Delay_ms				(uint32_t nCount);

	extern	void		VariableInitialize		(void);

	extern	void		CheckEvent_Com1			(void);
	extern	void		SendMaster				(uint8_t Cmd, uint8_t CH);
	extern	void		FactorySet				(uint8_t CH, int8_t Mode);

#ifdef __cplusplus
}
#endif
#endif	// __MAIN_H__
