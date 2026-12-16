//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : MCP3426_WDD.C
//[*]	Date : 2016-02-28 (Updated v10 / Ver 7.063: 357-Deg Max Cal Ref -> >=356.0 Deg Wraps to 0.0)
//[*]	Program version : 1.9	Copyright U&I inc,co.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	동작 기준 (캘리브레이션 최대근사값 357도 기준):
//[*]	  - 교정 상한(ADmax)은 357.0도로 매핑되며, 356.0도 이상(356.x ~ 357+) 도달 시 359.9 -> 0.0도로 처리.
//[*]	  - 356.0도 미만 구간에서는 335도까지 0으로 잠그는 과도한 상단 래치 없이 실제 각도를 그대로 추종.
//[*]	  - 0V 풀다운 오픈각(<= 0.3도 진입, > 0.5도 해제)에서 0.0도 유지, 역방향(CCW)으로 350도 이상 트랙에
//[*]	    진입 시 2샘플(0.12초) 만에 즉시 해제하여 350도까지 0으로 끌리는 현상 제거.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#include "main.h"
	#include "ETC_Define.h"
	#include "MCP3426_WDD.h"
	#include "External_INT.h"

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	필터 상수 및 상태 구조체
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#define WD_SMOOTH_LEN		3
	#define WD_LOWER_ENTER_DEG	0.3f		// 하단 0V 오픈각 진입 임계각
	#define WD_LOWER_EXIT_DEG	0.5f		// 하단 0V 오픈각 해제 임계각
	#define WD_TOP_WRAP_DEG		356.0f		// 356.x ~ 357도 구간 -> 359.9(0.0도) 처리
	#define WD_CCW_ENTRY_DEG	350.0f		// 역방향(CCW) 상단 트랙 진입 판별 하한각

typedef struct {
	uint8_t		init;
	uint8_t		in_open;
	uint8_t		buf_pos;
	uint8_t		ccw_cnt;
	uint8_t		cw_cnt;
	float		last_raw_deg;
	float		stable_deg;
	float		angle_buf[WD_SMOOTH_LEN];
	int32_t		clean_ad;
} WD_Filter_t;

	static WD_Filter_t	wd_flt[2] = { {0}, {0} };

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	원형(벡터 sin/cos) 평균 유틸리티 (0/360도 경계 왜곡 방지)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static float WD_CircMean(const float *buf, uint8_t len)
{
	uint8_t	i;
	double	sx = 0.0, sy = 0.0, rad, deg;

	for(i = 0; i < len; i++) {
		rad = (double)buf[i] * (M_PI / 180.0);
		sx += cos(rad);
		sy += sin(rad);
	}
	if((ABS(sx) < 1e-6) && (ABS(sy) < 1e-6)) {
		return buf[len - 1];
	}
	deg = atan2(sy, sx) * (180.0 / M_PI);
	if(deg < 0.0)		deg += 360.0;
	if(deg >= WD_TOP_WRAP_DEG)	deg = 0.0;
	return (float)deg;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	교정 테이블 기반 Raw AD -> Raw 각도 변환 (최대 교정 기준 357.0도 스케일 보정)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static float WD_RawADToDeg(uint8_t ch, int32_t val)
{
	uint8_t	i;
	float	denom, mval, deg, ref_hi;

	if(val <= (int32_t)CFG.P.CH[ch].ADvalue[0]) {
		return 0.0f;
	}
	for(i = 1; i < 9; i++) {
		if(val <= (int32_t)CFG.P.CH[ch].ADvalue[i]) {
			denom = (float)((int32_t)CFG.P.CH[ch].ADvalue[i] - (int32_t)CFG.P.CH[ch].ADvalue[i - 1]);
			if(denom <= 0.0f) {
				deg = CFG.P.CH[ch].ReferValue[i];
			} else {
				ref_hi = CFG.P.CH[ch].ReferValue[i];
				// 교정 테이블이 360.0으로 설정된 경우 357.0 최대근사 기준으로 스케일
				if((ref_hi >= 359.5f) && (ref_hi <= 360.5f) && (CFG.P.CH[ch].ReferValue[i - 1] < 357.0f)) {
					ref_hi = 357.0f;
				}
				mval = ref_hi - CFG.P.CH[ch].ReferValue[i - 1];
				deg  = ref_hi - (mval / denom) * (float)((int32_t)CFG.P.CH[ch].ADvalue[i] - val);
			}
			if(deg <   0.0f)	deg =   0.0f;
			if(deg > 357.5f)	deg = 357.5f;
			return deg;
		}
	}
	return 357.0f;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	상태 전환 헬퍼
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void WD_SetZero(WD_Filter_t *f, int32_t ad_zero)
{
	uint8_t i;
	f->in_open      = 1;
	f->init         = 1;
	f->buf_pos      = 0;
	f->ccw_cnt      = 0;
	f->cw_cnt       = 0;
	f->last_raw_deg = 0.0f;
	f->stable_deg   = 0.0f;
	for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = 0.0f;
	f->clean_ad     = ad_zero;
}

static void WD_SetAngle(WD_Filter_t *f, float deg, int32_t raw_ad)
{
	uint8_t i;
	if(deg >= WD_TOP_WRAP_DEG)	deg = 0.0f;
	if(deg <  0.0f)				deg = 0.0f;

	f->in_open      = 0;
	f->init         = 1;
	f->buf_pos      = 0;
	f->ccw_cnt      = 0;
	f->cw_cnt       = 0;
	f->last_raw_deg = deg;
	f->stable_deg   = deg;
	for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = deg;
	f->clean_ad     = raw_ad;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	오픈각 / 356도 이상(359.9->0.0) 처리 필터 (Ver 7.063)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void WD_FilterStep(uint8_t ch, uint8_t idx, int32_t raw_ad)
{
	WD_Filter_t	*f = &wd_flt[idx];
	int32_t		ad_zero = (int32_t)CFG.P.CH[ch].ADvalue[0];
	float		raw_deg, diff;
	uint8_t		i;

	if(ad_zero < 0)		ad_zero = 0;

	if(raw_ad >= 32750) {
		WD_SetZero(f, ad_zero);
		return;
	}

	raw_deg = WD_RawADToDeg(ch, raw_ad);

	// 1) 356.0도 이상(356.x ~ 357도): 359.9 -> 0.0도로 처리
	if(raw_deg >= WD_TOP_WRAP_DEG) {
		WD_SetZero(f, ad_zero);
		return;
	}

	// 2) 0V 풀다운 오픈각(<= 0.3도 진입, > 0.5도 해제)
	if((raw_deg <= WD_LOWER_ENTER_DEG) || (f->in_open && (raw_deg <= WD_LOWER_EXIT_DEG))) {
		WD_SetZero(f, ad_zero);
		return;
	}

	if(!f->init) {
		WD_SetAngle(f, raw_deg, raw_ad);
		return;
	}

	// 3) 현재 0.0도(오픈각/상단랩) 상태일 때:
	//    - 역방향(CCW)으로 350.0도 이상 트랙에 진입하면 2샘플(0.12초) 만에 즉시 실제 각도로 복귀
	//    - 정방향(CW)으로 0.5~20도 트랙에 진입하면 2샘플(0.12초) 만에 즉시 실제 각도로 복귀
	if(f->in_open) {
		if(raw_deg >= WD_CCW_ENTRY_DEG) {
			diff = raw_deg - f->last_raw_deg;
			if(diff < 0.0f)	diff = -diff;
			if((f->ccw_cnt > 0) && (diff <= 6.0f)) {
				f->ccw_cnt++;
			} else {
				f->ccw_cnt = 1;
			}
			f->last_raw_deg = raw_deg;
			f->cw_cnt       = 0;

			if(f->ccw_cnt >= 2) {
				WD_SetAngle(f, raw_deg, raw_ad);
			} else {
				f->clean_ad = ad_zero;
			}
			return;
		} else {
			f->ccw_cnt = 0;
		}

		if((raw_deg > WD_LOWER_EXIT_DEG) && (raw_deg <= 20.0f)) {
			diff = raw_deg - f->last_raw_deg;
			if(diff < 0.0f)	diff = -diff;
			if((f->cw_cnt > 0) && (diff <= 5.0f)) {
				f->cw_cnt++;
			} else {
				f->cw_cnt = 1;
			}
			f->last_raw_deg = raw_deg;

			if(f->cw_cnt >= 2) {
				WD_SetAngle(f, raw_deg, raw_ad);
			} else {
				f->clean_ad = ad_zero;
			}
			return;
		} else {
			f->cw_cnt       = 0;
			f->last_raw_deg = raw_deg;
			f->clean_ad     = ad_zero;
			return;
		}
	}

	// 4) 정상 추적 구간 (0.5 ~ 355.9도): 실제 각도 변화 그대로 추종 (357->335 0점 잠금 없음)
	f->last_raw_deg = raw_deg;
	f->angle_buf[f->buf_pos++] = raw_deg;
	if(f->buf_pos >= WD_SMOOTH_LEN)	f->buf_pos = 0;
	f->stable_deg = WD_CircMean(f->angle_buf, WD_SMOOTH_LEN);
	f->clean_ad   = raw_ad;
	(void)i;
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
	if(Ack)			DAT_WD_HI;						// Data를 High로  nAck.
	else			DAT_WD_LO;						// Data를 Low 로  Ack.
					Delay_us(I2C_DEL);
	CLK_WD_HI;		Delay_us(I2C_DEL);
	CLK_WD_LO;		Delay_us(I2C_DEL);
	MCP3426_Data_Line_WR();
	DAT_WD_LO;		Delay_us(I2C_DEL);				// 다음 Stop을 위해서 Low로...

	return	SampleVal;
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	Device Application (14-bit 60 SPS 고속 모드: 16.7ms 변환, 0.05도 분해능, <<2 스케일링으로 기존 16-bit 교정값 100% 호환)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
void SetConfig_MCP3426_WDD(uint8_t Ch)
{
	uint8_t	CFG_Val;

	MCP3426.Bits.Ready	    = 1;
	MCP3426.Bits.Channel    = Ch;					// 0 ~ 1
	MCP3426.Bits.Conversion = 1;					// Continuous Conversion
	MCP3426.Bits.SampleRate	= 1;					// 1 = 14 Bit (60 SPS, 16.7ms / 22.2ms max)
	MCP3426.Bits.Gain		= 0;					// Default 0=x1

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
	int16_t		Raw14, GetVal;
	int32_t		TotVal;

	Start_I2C_MCP3426_WDD();
	Put_Byte_MCP3426_WDD(MCP3426_DEVICE_RD);		// Device Number

	Ack = 0;
	GetData = Get_Byte_MCP3426_WDD(Ack);
	Raw14   = (int16_t)((uint16_t)GetData << 8);

	Ack = 1;
	GetData = Get_Byte_MCP3426_WDD(Ack);
	Raw14  |= (int16_t)GetData;

	Stop_I2C_MCP3426_WDD();

	if(Raw14 < 0)		Raw14 = 0;
	if(Raw14 > 8191)	Raw14 = 8191;
	GetVal = (int16_t)(Raw14 << 2);					// 14-bit(0..8191) -> 16-bit 스케일(0..32764) 1:1 변환

	if(CommonVal.SampleChannel == 0)	{
		ch  = WD1;
		idx = 0;
		CommonVal.SampleChannel = 1;
	} else	{
		ch  = WD2;
		idx = 1;
		CommonVal.SampleChannel = 0;
	}

	if(SET_PIN != _ON)	{
		// 일반 운용 모드: 357도 최대근사 기준 356.0도 이상 -> 0.0 처리 필터 적용
		WD_FilterStep(ch, idx, (int32_t)GetVal);
		Measure[ch].NowAD_Val = wd_flt[idx].clean_ad;
	} else	{
		// 하드웨어 교정 모드(SET_PIN == _ON): 원시 이동평균 방식 유지
		wd_flt[idx].init = 0;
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
	uint8_t		idx;
	float		ReturnVal = 0.0f;

	Measure[CH].SensorStatus = 0;														// 센서 상태 양호.
	idx = (CH == WD2) ? 1 : 0;

	if((SET_PIN != _ON) && wd_flt[idx].init)	{
		ReturnVal = wd_flt[idx].stable_deg;
	} else	{
		if(val > 32760)	{
			ReturnVal = 360.0f;
			Measure[CH].SensorStatus |= 1;
		} else	{
			ReturnVal = WD_RawADToDeg(CH, (int32_t)val);
		}
	}

	if(Measure[CH].SensorStatus == 0)	{
		if((CFG.P.CH[CH].Offset >= -360.0f) && (CFG.P.CH[CH].Offset <= 360.0f))
			ReturnVal += CFG.P.CH[CH].Offset;
		if(ReturnVal >= 360.0f)	ReturnVal -= 360.0f;
		if(ReturnVal <    0.0f)	ReturnVal += 360.0f;
	}

	if(ReturnVal <=   0.0f)	ReturnVal = 0.0f;
	if(ReturnVal >= 359.9f)	ReturnVal = 0.0f;	// 풍향자료가 359.9 보다 크거나 같으면 0.0으로 한다.

	return	ReturnVal;
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
