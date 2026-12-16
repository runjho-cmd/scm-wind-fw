//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : main.c
//[*]	Date : 2017-02-26 (Updated: RM Young 05103/05106 Deadband Boundary Filter)
//[*]	Program Version : V7.055
//[*]	Program By U&I Mok-JINMIN
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#include "main.h"
	#include "ETC_Define.h"
	#include "uart.h"
	#include "External_INT.h"
	#include "MCP3426_WDD.h"

	ComPort_t				Com1;
	ClientAckProtocol_u		TxProtocol;
	ClientCmdProtocol_u		RxProtocol;
	CommonVal_t				CommonVal;
	Config_u				CFG;
	Measure_t				Measure[SensorMAX];
	MCP3426_u				MCP3426;
	WindGust_t				WindGust[2];
	volatile uint16_t			WdFastTick = 0;

	#define StartAddr ((u32) 0x0800FC00)
	#define EndAddr   ((u32) 0x0800FCFF)

void ConfigRead(void)
{
	memcpy(&CFG, (Config_t* ) StartAddr, sizeof(Config_t));
}

void ConfigWrite(void)
{
	unsigned int	*p_w = (unsigned int *) & CFG;
	unsigned int	i, word_count;

	word_count = (sizeof(Config_t) + 3) / 4;
	CFG.P.ChkFLASH = 250;

	FLASH_Unlock();
	FLASH_ErasePage(StartAddr);

	for(i=0; i<word_count; i++)	{
		FLASH_ProgramWord(StartAddr + (i*4), p_w[i]);
	}

	FLASH_Lock();
}

void TMR2_Interrupt_Config(void)
{
	NVIC_InitTypeDef			NVIC_InitStructure;
	TIM_TimeBaseInitTypeDef		TIM_TimeBaseStructure;

	NVIC_InitStructure.NVIC_IRQChannel                   = TIM2_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
	NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

	TIM_TimeBaseStructure.TIM_Period		= 7200;
	TIM_TimeBaseStructure.TIM_Prescaler		=    9;
	TIM_TimeBaseStructure.TIM_ClockDivision	=    0;
	TIM_TimeBaseStructure.TIM_CounterMode	= TIM_CounterMode_Up;
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructure);

	TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);
	TIM_Cmd(TIM2, ENABLE);
}

void TIM2_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)	{
		if(WdFastTick < 1000)	WdFastTick++;
		if(++CommonVal.mSecCounter >= 250)	{
			CommonVal.mSecCounter = 0;
			if(++CommonVal.mSec >= 4)	{
				CommonVal.mSec = 0;
				CommonVal.Sec++;

				if(Measure[WS1].PulseCountNow < Measure[WS1].PulseCountOld)		Measure[WS1].PulseCount = (65535 - Measure[WS1].PulseCountOld) + Measure[WS1].PulseCountNow;
				else															Measure[WS1].PulseCount = Measure[WS1].PulseCountNow - Measure[WS1].PulseCountOld;
				Measure[WS1].PulseCountOld = Measure[WS1].PulseCountNow;

				if(Measure[WS2].PulseCountNow < Measure[WS2].PulseCountOld)		Measure[WS2].PulseCount = (65535 - Measure[WS2].PulseCountOld) + Measure[WS2].PulseCountNow;
				else															Measure[WS2].PulseCount = Measure[WS2].PulseCountNow - Measure[WS2].PulseCountOld;
				Measure[WS2].PulseCountOld = Measure[WS2].PulseCountNow;
			}
			CommonVal.SampleTime++;
		}

		if(CommonVal.TxLedDel > 0)		CommonVal.TxLedDel--;
		else							LED2_HI;

		TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
	}
}

void Delay_us(u32 nCount)
{
	volatile int	i, tmp = 0;
	for(; nCount != 0; nCount--)	{
		for(i=0;i<11;i++)	tmp += i;
	}
}

void Delay_ms(u32 nCount)
{
	for(; nCount != 0; nCount--)	Delay_us(1000);
}

void GPIO_Configuration(void)
{
	GPIO_InitTypeDef	 GPIO_InitStructure;

	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_2;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_6;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;

#ifdef	BD_Ver1
	GPIO_InitStructure.GPIO_Pin   =              GPIO_Pin_1 | GPIO_Pin_12 | GPIO_Pin_13;
#endif
#ifdef	BD_Ver2
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_12 | GPIO_Pin_13;
#endif
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_13 | GPIO_Pin_14;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
}

void RCC_Configuration(void)
{
	SystemInit();
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO, ENABLE);
}

void CheckEvent_Com1(void)
{
	 int16_t	RxChar;
	uint16_t	i, CH, CheckSum = 0;

	RxChar = Com1_GetChar();
	if(RxChar == BUFFER_EMPTY)		return;

	if(Com1.RxSp >= BUF_SIZE)	Com1.RxSp = 0;
	if(RxChar	   == 0x5E)		Com1.StFlag = ON;
	if(Com1.StFlag ==   ON)		RxProtocol.Bytes[Com1.StPos++] = RxChar;

	if((Com1.StPos > 4) && (RxProtocol.P.Header != 0xFA5E))		{	Com1.StFlag = OFF;		Com1.StPos  = 0;	}
	if(Com1.StPos < sizeof(ClientCmdProtocol_u))	return;

	Com1.StFlag = OFF;
	Com1.StPos  = 0;
	if(RxProtocol.P.Header != 0xFA5E)			return;
	if(RxProtocol.P.Tail   != 0x5AFE)			return;

	for(i=0; i<sizeof(ClientCmdProtocol_u)-4; i++)		CheckSum += RxProtocol.Bytes[i];

	RxProtocol.P.Header = 0;
	RxProtocol.P.Tail   = 0;
	if(RxProtocol.P.CheckSum != CheckSum)		return;

	if(RxProtocol.P.ReferPos > 8)	RxProtocol.P.ReferPos = 8;

	CH = RxProtocol.P.ClientCH;
	if(CH >= SensorMAX)							return;

	if(SET_PIN == _ON)	{
		switch(RxProtocol.P.Command)	{
			case CLIENT_CMD_MANU_DATA		:	SendMaster(CLIENT_ACK_MANU_DATA, CH);
												break;

			case CLIENT_CMD_MODULE_ID_SET	:	CFG.P.ClientID = RxProtocol.P.ClientID;
												ConfigWrite();
												SendMaster(CLIENT_ACK_MODULE_ID_SET, 0);
												break;

			case CLIENT_CMD_RAING_SET		:	CFG.P.CH[CH].ADvalue   [RxProtocol.P.ReferPos] = Measure[CH].NowAD_Val;
												CFG.P.CH[CH].ReferValue[RxProtocol.P.ReferPos] = RxProtocol.P.ReferValue;
												SendMaster(CLIENT_ACK_RAING_SET, CH);
												ConfigWrite();
												break;

			case CLIENT_CMD_CLEAR_CFG		: 	FactorySet(CH, OFF);
												SendMaster(CLIENT_ACK_CLEAR_CFG, 0);
												break;

			case CLIENT_CMD_OFFSE_SET		:	CFG.P.CH[CH].Offset = RxProtocol.P.Offset;
												SendMaster(CLIENT_ACK_OFFSE_SET, CH);
												ConfigWrite();
												break;

			default							:	break;
		}
	} else	{
		if(RxProtocol.P.ClientID == CFG.P.ClientID)		{
			CommonVal.TxLedDel		= 2;	LED2_LO;
			CommonVal.RxMin			= RxProtocol.P.Minute;
			CommonVal.RxSec			= RxProtocol.P.Sec;

			Measure[CH].StaMaxValue	= RxProtocol.P.StatusMAX;
			Measure[CH].StaMinValue	= RxProtocol.P.StatusMIN;
			Measure[CH].SensorCode	= RxProtocol.P.SensorCode;
			Measure[CH].SensorModel	= RxProtocol.P.SensorModel;
			Measure[CH].PoleSuu		= RxProtocol.P.SetValue;
			Measure[CH].ValPerPuls	= RxProtocol.P.SetValue;

			if(CommonVal.MasterRxCNT < 100)		CommonVal.MasterRxCNT++;
			if(RxProtocol.P.SensorCode == Wind_Derection)	Measure[CH].Car_dir = RxProtocol.P.ReferValue;
			if(RxProtocol.P.SensorCode == Wind_Speed    )	Measure[CH].Car_spd = RxProtocol.P.ReferValue;

			switch(RxProtocol.P.Command)	{
				case CLIENT_CMD_CALL_DATA	:	SendMaster(CLIENT_ACK_CALL_DATA, CH);
												break;

				case CLIENT_CMD_SET_VALUE	:	SendMaster(CLIENT_ACK_SET_VALUE, CH);
												break;

				case CLIENT_CMD_DT_SET		:	SendMaster(CLIENT_ACK_DT_SET, 0);
												break;

				default						:	break;
			}
		}
	}
	CommonVal.MasterRxSTA = 0;
}

void SendMaster(uint8_t Cmd, uint8_t CH)
{
	uint16_t	i;

	if(CH >= SensorMAX)		return;

	TxProtocol.P.Header			= 0xFA5E;
	TxProtocol.P.Command		= Cmd;
	TxProtocol.P.ClientID		= CFG.P.ClientID;
	TxProtocol.P.ModuleType		= SCM_WIN;
	TxProtocol.P.ModuleVersion	= WIN_VERSION;
	TxProtocol.P.ProtocolPOS	= RxProtocol.P.ProtocolPOS;
	TxProtocol.P.SensorCode		= RxProtocol.P.SensorCode;
	TxProtocol.P.SensorModel	= RxProtocol.P.SensorModel;

	switch(CH)		{
		case WD1 :
		case WD2 :	TxProtocol.P.NowAD = Measure[CH].NowAD_Val;
					TxProtocol.P.SetAD = CFG.P.CH[CH].ADvalue[RxProtocol.P.ReferPos];
					break;
		case WS1 :
		case WS2 :	TxProtocol.P.NowAD = (int32_t)(Measure[CH].FreValue);
					break;
		default  :	break;
	}

	TxProtocol.P.ReferPos		= RxProtocol.P.ReferPos;
	TxProtocol.P.ReferValue		= CFG.P.CH[CH].ReferValue[RxProtocol.P.ReferPos];
	TxProtocol.P.Offset			= CFG.P.CH[CH].Offset                           ;

	TxProtocol.P.SensorStatus	= Measure[CH].SensorStatus;
	TxProtocol.P.ResultData[0]	= Measure[CH].RealData;
	TxProtocol.P.ResultData[1]	= Measure[CH].RealData;

	TxProtocol.P.CheckSum		= 0;
	TxProtocol.P.Tail			= 0x5AFE;

	for(i=0; i<sizeof(ClientAckProtocol_u); i++)	{
		if(i < sizeof(ClientAckProtocol_u)-4)	TxProtocol.P.CheckSum += TxProtocol.Bytes[i];
		Com1_PutChar(TxProtocol.Bytes[i]);
	}
}

void FactorySet(uint8_t CH, int8_t Mode)
{
	if(CH >= 4)	return;
	if(Mode == ON)	CFG.P.ClientID	= 250;

	CFG.P.CH[CH].ADvalue   [0]	=      0;
	CFG.P.CH[CH].ADvalue   [1]	=  32767;
	CFG.P.CH[CH].ADvalue   [2]	=  32767;
	CFG.P.CH[CH].ADvalue   [3]	=  32767;
	CFG.P.CH[CH].ADvalue   [4]	=  32767;
	CFG.P.CH[CH].ADvalue   [5]	=  32767;
	CFG.P.CH[CH].ADvalue   [6]	=  32767;
	CFG.P.CH[CH].ADvalue   [7]	=  32767;
	CFG.P.CH[CH].ADvalue   [8]	=  32767;

	CFG.P.CH[CH].ReferValue[0]	=    0.0;
	CFG.P.CH[CH].ReferValue[1]	=  360.0;
	CFG.P.CH[CH].ReferValue[2]	=  360.0;
	CFG.P.CH[CH].ReferValue[3]	=  360.0;
	CFG.P.CH[CH].ReferValue[4]	=  360.0;
	CFG.P.CH[CH].ReferValue[5]	=  360.0;
	CFG.P.CH[CH].ReferValue[6]	=  360.0;
	CFG.P.CH[CH].ReferValue[7]	=  360.0;
	CFG.P.CH[CH].ReferValue[8]	=  360.0;

	CFG.P.CH[CH].Offset			=    0.0;

	ConfigWrite();
}

int main(void)
{
	uint8_t		i, CH;
	double		WsTotal, WsAver;

	RCC_Configuration ();
	GPIO_Configuration();

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_0);

	TMR2_Interrupt_Config();

	LED1_HI;
	CommonVal.TxLedDel = 1000;		LED2_LO;

	EXTI0_Configuration();
	EXTI2_Configuration();

	ConfigRead();
	if(CFG.P.ChkFLASH != 250)	{
		for(CH=0; CH<4; CH++)	FactorySet(CH, ON);
	}

	Com1_Init(115200, UART_DataBit_08, UART_PariBit_NO, UART_StopBit_01);

	GPIO_Peripheral_MCP3426_WDD();
	SetConfig_MCP3426_WDD(0);

	Com1.RxSp  = Com1.RxEp  = 0;
	Com1.TxSp  = Com1.TxEp  = 0;

	CommonVal.StartFlag		= 0;
	CommonVal.OldSec		= CommonVal.Sec = 0;
	CommonVal.MasterRxCNT	= 0;
	CommonVal.MasterRxSTA	= 0;
	CommonVal.mSec			= 0;
	CommonVal.SampleChannel	= 0;

	for(CH=0; CH<SensorMAX; CH++)	{
		Measure[CH].MeasureData		= 0.0;
		Measure[CH].RealData		= 0.0;
		Measure[CH].SensorStatus	=   0;

		Measure[CH].PulseCount		=   0;
		Measure[CH].PulseCountOld	=   0;
		Measure[CH].PulseCountNow	=   0;

		Measure[CH].FrequencyP03	=   0;
		Measure[CH].FrequencyP10	=   0;
		Measure[CH].SamplePos		=   0;
	}

	WindGust[0].WdDir_Max			= 0.0;
	WindGust[0].Speed_MAX			= 0.0;
	WindGust[1].WdDir_Max			= 0.0;
	WindGust[1].Speed_MAX			= 0.0;

	while(true)		{
		CheckEvent_Com1();	Com1_TxBufferCheck();

		if(CommonVal.OldSec != CommonVal.Sec)	{
			CommonVal.OldSec = CommonVal.Sec;
			Sample_Frequency(WS1);
			Sample_Frequency(WS2);
		}

		if(WdFastTick >= 30)	{
			WdFastTick = 0;
			Read_MCP3426_WDD();
			Measure[WD1].MeasureData = WD_Calculate(WD1, Measure[WD1].NowAD_Val);
			Measure[WD2].MeasureData = WD_Calculate(WD2, Measure[WD2].NowAD_Val);
			if(CommonVal.MasterRxCNT >= 12)	{
				Measure[WD1].RealData = Measure[WD1].MeasureData;
				Measure[WD2].RealData = Measure[WD2].MeasureData;
			}
		}

		if(CommonVal.SampleTime >= 1)	{
			for(CH=0; CH<4; CH++)	{
				Measure[CH].SensorStatus = 0;
				switch(CH)	{
					case  0 :
					case  2 :	Measure[CH].MeasureData = WD_Calculate(CH, Measure[CH].NowAD_Val);
								break;
					case  1 :
					case  3 :	Measure[CH].MeasureData = Fre_Calculate(CH, Measure[CH].FreValue );
								if(CH == 1)		WindGust[0].Speed_BL[WindGust[0].Speed_pos++] = Measure[CH].MeasureData;
								if(CH == 3)		WindGust[1].Speed_BL[WindGust[1].Speed_pos++] = Measure[CH].MeasureData;
								break;
					default :	break;
				}
			}
			for(CH=0; CH<4; CH++)	{
				if(CommonVal.MasterRxCNT < 12)	Measure[CH].MeasureData	= 0.0;
				Measure[CH].RealData = Measure[CH].MeasureData;

				if(Measure[CH].MeasureData > Measure[CH].StaMaxValue)	Measure[CH].SensorStatus |= 1;
				if(Measure[CH].MeasureData < Measure[CH].StaMinValue)	Measure[CH].SensorStatus |= 1;
			}

			if(CommonVal.RxMin != CommonVal.RxOldMin)	{
				if((CommonVal.RxSec == 2) || (CommonVal.RxSec == 3))	{
					CommonVal.RxOldMin = CommonVal.RxMin;
					WindGust[0].Speed_MAX = 0.0;
					WindGust[1].Speed_MAX = 0.0;
				}
			}

			if(WindGust[0].Speed_pos >= 12)		{
				WsTotal = 0;
				for(i=0; i<12; i++)		WsTotal += WindGust[0].Speed_BL[i];
				WsAver = WsTotal / 12.0;

				if(WindGust[0].Speed_MAX	<= WsAver)	{
					WindGust[0].Speed_MAX	 = WsAver;
					WindGust[0].WdDir_Max	 = (double)(Measure[0].MeasureData);
				}
				WindGust[0].Speed_pos = 0;
			}

			if(WindGust[1].Speed_pos >= 12)		{
				WsTotal = 0;
				for(i=0; i<12; i++)		WsTotal += WindGust[1].Speed_BL[i];
				WsAver = WsTotal / 12.0;

				if(WindGust[1].Speed_MAX	<= WsAver)	{
					WindGust[1].Speed_MAX	 = WsAver;
					WindGust[1].WdDir_Max	 = (double)(Measure[2].MeasureData);
				}
				WindGust[1].Speed_pos = 0;
			}
			if(WindGust[0].Speed_MAX <= 0.0)	WindGust[0].WdDir_Max = 0.0;
			if(WindGust[1].Speed_MAX <= 0.0)	WindGust[1].WdDir_Max = 0.0;

			Measure[4].RealData = WindGust[0].WdDir_Max;
			Measure[5].RealData = WindGust[0].Speed_MAX;
			Measure[6].RealData = WindGust[1].WdDir_Max;
			Measure[7].RealData = WindGust[1].Speed_MAX;

			CommonVal.SampleTime = 0;
		}
		if(SET_PIN == _ON)	{	CommonVal.TxLedDel = 200;	LED2_LO;	}
	}
}
