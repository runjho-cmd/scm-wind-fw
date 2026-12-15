//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : MCP3426_WDD.C
//[*]	Date : 2016-02-28 (Updated: RM Young 05103 / 05106 Potentiometer Deadband Boundary Filter)
//[*]	Program version : 1.1	Copyright U&I inc,co.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	풍향센서 Model		: Potentiometer (RM Young 05103 / 05106 355 deg electrical, 5 deg open-angle deadband)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#include "main.h"
	#include "ETC_Define.h"
	#include "MCP3426_WDD.h"
	#include "External_INT.h"

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	RM Young 05103 / 05106 오픈각(5도 데드밴드) 및 경계 저항 불안정 구간 필터 상태 변수
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	static uint8_t	wd_in_deadband[2]     = {0, 0};		// 0: WD1, 1: WD2 데드밴드 진입 상태 플래그
	static uint8_t	wd_buf_initialized[2] = {0, 0};		// 이동평균 버퍼 초기화 여부
	static int16_t	wd_last_valid_ad[2]   = {0, 0};		// 직전 유효 AD 값 (0도/355도 교차 판별용)

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	RM Young 포텐쇼미터 방식 풍향센서(05103 / 05106 계열) 여부 판별
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static uint8_t Is_RMYoung_Pot_WD(uint8_t ch)
{
	switch(Measure[ch].SensorModel)	{
		case WD_RM_Young_05103	:
		case WD_RM_Young_05103L	:
		case WD_RM_Young_05103V	:
		case WD_RM_Young_05106	:	return 1;
		default					:	return 0;
	}
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	채널별 유효 AD 범위 및 오픈각(데드밴드) 경계 임계값 계산
//[*]	- 05103/05106은 전기각 355도 + 오픈각 5도(북쪽) 구조
//[*]	- 오픈각 진입 시 저항 개방으로 AD값이 풀스케일(32767)로 상승하며, 경계(약 353.5~355도)에서 접촉저항이 급변함
//[*]	- 진입(6.5도 마진) / 해제(8.0도 마진) 히스테리시스를 적용해 경계 채터링 및 무의미한 저항값 제거
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void Get_WD_Deadband_Thresholds(uint8_t ch, int32_t *ad_min, int32_t *ad_max, int32_t *db_enter, int32_t *db_exit, int32_t *low_deadzone)
{
	int32_t span;

	*ad_min = (int32_t)CFG.P.CH[ch].ADvalue[0];
	if(*ad_min < 0)		*ad_min = 0;

	if((CFG.P.CH[ch].ADvalue[8] > 1000) && (CFG.P.CH[ch].ADvalue[8] < 32700))
		*ad_max = (int32_t)CFG.P.CH[ch].ADvalue[8];
	else
		*ad_max = 32767;

	span = *ad_max - *ad_min;
	if(span < 1000)		span = 32767;

	// 오픈각(5도) + 경계 접촉저항 불안정 구간(1.5도) = 상단 6.5도 이내 진입 시 데드밴드 처리 (약 353.5도 이상)
	*db_enter     = *ad_max - (int32_t)((float)span * 6.5f / 360.0f);
	// 데드밴드 해제 임계값: 상단 8.0도 이하로 복귀해야 정상 추적 재개 (1.5도 히스테리시스, 약 352.0도 이하)
	*db_exit      = *ad_max - (int32_t)((float)span * 8.0f / 360.0f);
	// 0도 쪽 경계(1.0도 이내) 미세 저항 흔들림 억제
	*low_deadzone = *ad_min + (int32_t)((float)span * 1.0f / 360.0f);
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	GPIO Initialize
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void GPIO_Peripheral_MCP3426_WDD(void)
{
	GPIO_InitTypeDef	 GPIO_InitStructure;

	// GPIO Input Mode.
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;

	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_4;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	// GPIO Output Mode.
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;

	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_3;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void MCP3426_Data_Line_RD(void)
{
	GPIO_InitTypeDef	 GPIO_InitStructure;

	// GPIO Input Mode.
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;				// GPIO PIN Pull UP
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_4;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	Delay_us(I2C_DEL);
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void MCP3426_Data_Line_WR(void)
{
	GPIO_InitTypeDef	 GPIO_InitStructure;
	// GPIO Output Mode.
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_4;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	Delay_us(I2C_DEL);
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void Start_I2C_MCP3426_WDD(void)
{
	MCP3426_Data_Line_WR();
	DAT_WD_LO;	Delay_us(I2C_DEL);
	CLK_WD_LO;	Delay_us(I2C_DEL);
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void Stop_I2C_MCP3426_WDD(void)
{
	MCP3426_Data_Line_WR();
	CLK_WD_HI;	Delay_us(I2C_DEL);
	DAT_WD_HI;	Delay_us(I2C_DEL);
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void Put_Byte_MCP3426_WDD(uint8_t val)
{
	uint8_t		i;

	MCP3426_Data_Line_WR();
	for(i=0x80; i>0; i>>=1)		{
		if(val & i)		DAT_WD_HI;
		else			DAT_WD_LO;
						Delay_us(I2C_DEL);
		CLK_WD_HI;		Delay_us(I2C_DEL);
		CLK_WD_LO;		Delay_us(I2C_DEL);
	}
	// GPIO Input Mode.
	MCP3426_Data_Line_RD();
	CLK_WD_HI;		Delay_us(I2C_DEL);
	CLK_WD_LO;		Delay_us(I2C_DEL);
	MCP3426_Data_Line_WR();
	DAT_WD_LO;		Delay_us(I2C_DEL);				// 다음 Stop을 위해서 Low로...
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
uint8_t	Get_Byte_MCP3426_WDD(uint8_t Ack)
{
	uint8_t		i, SampleVal;

	MCP3426_Data_Line_RD();
	SampleVal = 0;
	for(i=0x80; i>0; i >>=1 )	{
		CLK_WD_HI;			Delay_us(I2C_DEL);
		if(DAT_WD_READ)		SampleVal |= i;			// Input signal the Inverting.
		CLK_WD_LO;			Delay_us(I2C_DEL);
	}
	if(Ack)			DAT_WD_HI;						// Data를 High로  Ack.
	else			DAT_WD_LO;						// Data를 Low 로 nAck.
					Delay_us(I2C_DEL);
	CLK_WD_HI;		Delay_us(I2C_DEL);
	CLK_WD_LO;		Delay_us(I2C_DEL);
	MCP3426_Data_Line_WR();
	DAT_WD_LO;		Delay_us(I2C_DEL);				// 다음 Stop을 위해서 Low로...

	return	SampleVal;
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	Device Application
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void SetConfig_MCP3426_WDD(uint8_t Ch)
{
	uint8_t	CFG_Val;

	MCP3426.Bits.Ready	    = 1;
	MCP3426.Bits.Channel    = Ch;					// 0 ~ 1
	MCP3426.Bits.Conversion = 1;
	MCP3426.Bits.SampleRate	= 2;					// 2 = 16 Bit
	MCP3426.Bits.Gain		= 0;					// Default 0=x1,	1=x2,	2=x4,	3=x8

	CFG_Val = MCP3426.Bytes[0];

	Start_I2C_MCP3426_WDD();
	Put_Byte_MCP3426_WDD(MCP3426_DEVICE_WR);		// Device Number
	Put_Byte_MCP3426_WDD(CFG_Val);					// Write Config Data
	Stop_I2C_MCP3426_WDD();
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void Read_MCP3426_WDD(void)
{
	uint8_t		i, Ack, GetData, ch, idx;
	int16_t		GetVal;
	int32_t		TotVal;
	int32_t		ad_min, ad_max, db_enter, db_exit, low_deadzone, span;

	Start_I2C_MCP3426_WDD();
	Put_Byte_MCP3426_WDD(MCP3426_DEVICE_RD);		// Device Number

	Ack = 0;
	GetData = Get_Byte_MCP3426_WDD(Ack);
	GetVal  = GetData << 8;

	Ack = 1;
	GetData = Get_Byte_MCP3426_WDD(Ack);
	GetVal |= GetData;

	if(GetVal < 0)	GetVal = 0;

	Stop_I2C_MCP3426_WDD();

	if(CommonVal.SampleChannel == 0)	{
		ch  = WD1;
		idx = 0;
		CommonVal.SampleChannel = 1;
	} else	{
		ch  = WD2;
		idx = 1;
		CommonVal.SampleChannel = 0;
	}

	// 일반 운용 모드(SET_PIN != _ON)에서 RM Young 05103 / 05106 오픈각 경계 필터링 적용
	if((SET_PIN != _ON) && Is_RMYoung_Pot_WD(ch))	{
		Get_WD_Deadband_Thresholds(ch, &ad_min, &ad_max, &db_enter, &db_exit, &low_deadzone);
		span = ad_max - ad_min;
		if(span < 1000)		span = 32767;

		// 1) 오픈각(5도 데드밴드) 또는 경계 불안정 저항 구간 진입 판정 (히스테리시스 적용)
		if((GetVal >= db_enter) || (wd_in_deadband[idx] && (GetVal > db_exit) && (GetVal > (ad_min + span / 2))))	{
			wd_in_deadband[idx] = 1;
			// 오픈각의 무의미한 고저항/풀스케일(32767) 샘플은 이동평균 버퍼(SampleAD)에 넣지 않고 차단
			Measure[ch].NowAD_Val = (int32_t)ad_min;
			SetConfig_MCP3426_WDD(CommonVal.SampleChannel);
			return;
		}

		// 2) 유효 저항 구간 복귀
		wd_in_deadband[idx] = 0;

		// 3) 북쪽(355도 <-> 0도) 경계를 가로질러 회전할 때 180도(남풍) 왜곡 평균이 생기지 않도록 버퍼 즉시 리셋
		if((!wd_buf_initialized[idx]) || (ABS((int32_t)GetVal - (int32_t)wd_last_valid_ad[idx]) > (span / 2)))	{
			for(i=0; i<SampleBUFF; i++)		Measure[ch].SampleAD[i] = GetVal;
			Measure[ch].SamplePos   = 0;
			wd_buf_initialized[idx] = 1;
		} else	{
			Measure[ch].SampleAD[Measure[ch].SamplePos++] = GetVal;
			if(Measure[ch].SamplePos >= SampleBUFF)	Measure[ch].SamplePos = 0;
		}

		wd_last_valid_ad[idx] = GetVal;

		TotVal = 0;
		for(i=0; i<SampleBUFF; i++)		TotVal += (int32_t)(Measure[ch].SampleAD[i]);
		Measure[ch].NowAD_Val = TotVal / SampleBUFF;
	} else	{
		// 그 외 초음파 풍향센서 또는 하드웨어 교정 모드(SET_PIN == _ON)는 기존 방식 그대로 동작
		Measure[ch].SampleAD[Measure[ch].SamplePos++] = GetVal;
		if(Measure[ch].SamplePos >= SampleBUFF)	Measure[ch].SamplePos = 0;
		TotVal = 0;
		for(i=0; i<SampleBUFF; i++)		TotVal += (int32_t)(Measure[ch].SampleAD[i]);
		Measure[ch].NowAD_Val = TotVal / SampleBUFF;
	}

	SetConfig_MCP3426_WDD(CommonVal.SampleChannel);
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	Wind Direction
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
float WD_Calculate(uint8_t CH, int16_t val)
{
	uint8_t		i, idx;
	float		mVal, cVal, ReturnVal = 0.0f;
	int32_t		ad_min, ad_max, db_enter, db_exit, low_deadzone;

	Measure[CH].SensorStatus = 0;														// 센서 상태 양호.
	idx = (CH == WD2) ? 1 : 0;

	// RM Young 05103 / 05106 오픈각(데드밴드) 및 경계 구간 처리
	if(Is_RMYoung_Pot_WD(CH))	{
		Get_WD_Deadband_Thresholds(CH, &ad_min, &ad_max, &db_enter, &db_exit, &low_deadzone);

		if(wd_in_deadband[idx] || (val >= db_enter) || (val <= low_deadzone))	{
			// 데드밴드 및 경계 무의미 저항 구간은 센서 에러를 띄우지 않고 정북(0.0도 + Offset)으로 고정
			ReturnVal = 0.0f + CFG.P.CH[CH].Offset;
			while(ReturnVal >= 360.0f)	ReturnVal -= 360.0f;
			while(ReturnVal <    0.0f)	ReturnVal += 360.0f;
			if(ReturnVal >= 359.9f)		ReturnVal = 0.0f;
			return ReturnVal;
		}
	} else	{
		if(val > 32760)		{	ReturnVal = 360.0f;	Measure[CH].SensorStatus |= 1;	}		// 센서 상태 불량.
	}

	if(Measure[CH].SensorStatus == 0)	{
		for(i=1; i<9; i++)	{
			if(val <= CFG.P.CH[CH].ADvalue[i])	{
				mVal = (float)(CFG.P.CH[CH].ReferValue[i] - CFG.P.CH[CH].ReferValue[i-1]);
				cVal = mVal / (float)(CFG.P.CH[CH].ADvalue[i] - CFG.P.CH[CH].ADvalue[i-1]);
				mVal = cVal * ((float)(CFG.P.CH[CH].ADvalue[i]) - (float)(val));
				ReturnVal  = CFG.P.CH[CH].ReferValue[i] - mVal;
				ReturnVal += CFG.P.CH[CH].Offset;										// Offset 값 보정
				while(ReturnVal >= 360.0f)	ReturnVal -= 360.0f;
				while(ReturnVal <    0.0f)	ReturnVal += 360.0f;						// 음수 오프셋 보정 버그 수정 (기존 360.0 - ReturnVal)
				i = 100;
			}
		}
	}

	if(ReturnVal <=   0.0f)	ReturnVal = 0.0f;
	if(ReturnVal >= 359.9f)	ReturnVal = 0.0f;	// 풍향자료가 359.9 보다 크거나 같으면 0.0으로 한다.

	return	ReturnVal;
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
