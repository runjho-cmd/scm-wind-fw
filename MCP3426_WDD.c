//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : MCP3426_WDD.C
//[*]	Date : 2016-02-28 (Updated v3 / Ver 7.056: RM Young 05103/05106 Open-Angle & Floating Wiper Random-Value Filter)
//[*]	Program version : 1.2	Copyright U&I inc,co.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	풍향센서 Model : Potentiometer (RM Young 05103 / 05106 355 deg electrical, 5 deg open-angle deadband)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#include "main.h"
	#include "ETC_Define.h"
	#include "MCP3426_WDD.h"
	#include "External_INT.h"

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	RM Young 05103 / 05106 오픈각(5도 데드밴드) 플로팅 난수 / 경계 저항 불안정 필터 상태 구조체
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#define WD_SMOOTH_LEN	4

typedef struct {
	uint8_t		init;					// 필터 초기화 여부
	uint8_t		in_deadband;			// 오픈각(데드밴드) 진입 상태
	uint8_t		has_prev_raw;			// 직전 raw 샘플 존재 여부
	uint8_t		cand_cnt;				// 급변/이탈 후보 연속 일치 횟수
	 int8_t		cand_dir;				// 후보 회전 방향 (+1: CW, -1: CCW, 0: 정지)
	uint8_t		unstable_cnt;			// 연속 난수 급변(플로팅) 카운터
	uint8_t		buf_pos;				// 원형 평균 버퍼 인덱스
	float		stable_deg;				// 최종 확정 풍향 (Offset 적용 전, 0.0 ~ 359.9)
	float		last_valid_raw;			// 직전 확정 raw 풍향
	float		prev_raw;				// 직전 raw 풍향 (샘플 간 지터 측정용)
	float		cand_deg;				// 후보 풍향
	float		angle_buf[WD_SMOOTH_LEN];
	int32_t		clean_ad;				// 로거 보고용 정제 AD 값
} WD_Filter_t;

	static WD_Filter_t	wd_flt[2] = { {0}, {0} };

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	원형 각도 차이 및 원형(벡터) 평균 유틸리티 — 355도 <-> 0도 경계에서 180도(남풍) 왜곡 원천 차단
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static float WD_SignedCircDiff(float new_deg, float old_deg)
{
	float d = new_deg - old_deg;
	while(d >  180.0f)	d -= 360.0f;
	while(d <= -180.0f)	d += 360.0f;
	return d;
}

static float WD_CircDiff(float a, float b)
{
	float d = WD_SignedCircDiff(a, b);
	return (d < 0.0f) ? -d : d;
}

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
	if(deg >= 359.9)	deg  = 0.0;
	return (float)deg;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	실제 교정된 AD 상/하한 추출 (2포인트 / 5포인트 / 9포인트 / 공장초기화 모두 정확히 대응)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void WD_GetCalBounds(uint8_t ch, int32_t *ad_min, int32_t *ad_max)
{
	uint8_t	i;
	int32_t	lo, hi;

	lo = (int32_t)CFG.P.CH[ch].ADvalue[0];
	if(lo < 0)	lo = 0;

	hi = (int32_t)CFG.P.CH[ch].ADvalue[1];
	for(i = 1; i < 9; i++) {
		if((int32_t)CFG.P.CH[ch].ADvalue[i] > lo) {
			hi = (int32_t)CFG.P.CH[ch].ADvalue[i];
			if(CFG.P.CH[ch].ReferValue[i] >= 350.0f) {
				break;
			}
		}
	}
	if((hi - lo) < 1000)	hi = 32767;

	*ad_min = lo;
	*ad_max = hi;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	교정 테이블 기반 Raw AD -> Raw 각도 변환 (Offset 미적용, 0.0 ~ 360.0)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static float WD_RawADToDeg(uint8_t ch, int32_t val)
{
	uint8_t	i;
	float	denom, mval, deg;

	if(val <= (int32_t)CFG.P.CH[ch].ADvalue[0]) {
		return 0.0f;
	}
	for(i = 1; i < 9; i++) {
		if(val <= (int32_t)CFG.P.CH[ch].ADvalue[i]) {
			denom = (float)((int32_t)CFG.P.CH[ch].ADvalue[i] - (int32_t)CFG.P.CH[ch].ADvalue[i - 1]);
			if(denom <= 0.0f) {
				deg = CFG.P.CH[ch].ReferValue[i];
			} else {
				mval = CFG.P.CH[ch].ReferValue[i] - CFG.P.CH[ch].ReferValue[i - 1];
				deg  = CFG.P.CH[ch].ReferValue[i] - (mval / denom) * (float)((int32_t)CFG.P.CH[ch].ADvalue[i] - val);
			}
			if(deg <   0.0f)	deg =   0.0f;
			if(deg > 360.0f)	deg = 360.0f;
			return deg;
		}
	}
	return 360.0f;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	오픈각 이탈 및 급변 후보 안정성 검증 (정지 유지 또는 동일 방향 연속 회전만 허용, 난수 점프 완전 차단)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static uint8_t WD_UpdateCandidate(WD_Filter_t *f, float raw_deg, uint8_t from_deadband)
{
	float	sd, ad;
	uint8_t	in_exit_zone, req;
	int8_t	step_dir;

	if(f->cand_cnt == 0) {
		f->cand_deg = raw_deg;
		f->cand_cnt = 1;
		f->cand_dir = 0;
		return 0;
	}

	sd = WD_SignedCircDiff(raw_deg, f->cand_deg);
	ad = (sd < 0.0f) ? -sd : sd;

	if(ad <= 10.0f) {
		f->cand_cnt++;
		f->cand_deg = raw_deg;
	} else if(ad <= 22.0f) {
		step_dir = (sd > 0.0f) ? 1 : -1;
		if((f->cand_dir == 0) || (f->cand_dir == step_dir)) {
			f->cand_dir = step_dir;
			f->cand_cnt++;
			f->cand_deg = raw_deg;
		} else {
			f->cand_deg = raw_deg;
			f->cand_cnt = 1;
			f->cand_dir = 0;
		}
	} else {
		f->cand_deg = raw_deg;
		f->cand_cnt = 1;
		f->cand_dir = 0;
	}

	in_exit_zone = ((raw_deg <= 40.0f) || (raw_deg >= 320.0f)) ? 1 : 0;
	if(from_deadband) {
		req = in_exit_zone ? 3 : 4;
	} else {
		req = (in_exit_zone || (f->cand_dir == 0)) ? 3 : 4;
	}

	return (f->cand_cnt >= req) ? 1 : 0;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	오픈각(5도 데드밴드) + 플로팅 난수 차단 필터 1스텝 처리
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void WD_FilterStep(uint8_t ch, uint8_t idx, int32_t raw_ad)
{
	WD_Filter_t	*f = &wd_flt[idx];
	int32_t		ad_min, ad_max, span;
	int32_t		db_hi_enter, db_hi_exit, db_lo_enter, db_lo_exit;
	uint8_t		i, is_hi_db, is_lo_db, near_north;
	float		raw_deg, raw_delta, jump, max_step;

	WD_GetCalBounds(ch, &ad_min, &ad_max);
	span = ad_max - ad_min;
	if(span < 1000)		span = 32767;

	// 상단 오픈각 경계(353.5도 진입 / 352.0도 해제), 하단 0도 경계(2.0도 진입 / 3.0도 해제)
	db_hi_enter = ad_max - (int32_t)((float)span * 6.5f / 360.0f);
	db_hi_exit  = ad_max - (int32_t)((float)span * 8.0f / 360.0f);
	db_lo_enter = ad_min + (int32_t)((float)span * 2.0f / 360.0f);
	db_lo_exit  = ad_min + (int32_t)((float)span * 3.0f / 360.0f);

	is_hi_db = ((raw_ad >= db_hi_enter) || (raw_ad >= 32700) || (f->in_deadband && (raw_ad > db_hi_exit))) ? 1 : 0;
	is_lo_db = ((raw_ad <= db_lo_enter) || (f->in_deadband && (raw_ad < db_lo_exit))) ? 1 : 0;

	// 1) 상/하단 오픈각 및 경계 영역 -> 즉시 0.0도 고정
	if(is_hi_db || is_lo_db) {
		f->in_deadband    = 1;
		f->init           = 1;
		f->stable_deg     = 0.0f;
		f->last_valid_raw = 0.0f;
		f->prev_raw       = 0.0f;
		f->has_prev_raw   = 1;
		f->cand_cnt       = 0;
		f->cand_dir       = 0;
		f->unstable_cnt   = 0;
		f->buf_pos        = 0;
		for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = 0.0f;
		f->clean_ad = ad_min;
		return;
	}

	raw_deg = WD_RawADToDeg(ch, raw_ad);

	// 초기 부팅 첫 유효 샘플
	if(!f->init) {
		f->init           = 1;
		f->in_deadband    = 0;
		f->stable_deg     = raw_deg;
		f->last_valid_raw = raw_deg;
		f->prev_raw       = raw_deg;
		f->has_prev_raw   = 1;
		f->cand_cnt       = 0;
		f->cand_dir       = 0;
		f->unstable_cnt   = 0;
		f->buf_pos        = 0;
		for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = raw_deg;
		f->clean_ad = raw_ad;
		return;
	}

	// 샘플 간 지터(난수 급변) 감지
	raw_delta = f->has_prev_raw ? WD_CircDiff(raw_deg, f->prev_raw) : 0.0f;
	f->prev_raw     = raw_deg;
	f->has_prev_raw = 1;

	if(raw_delta > 28.0f) {
		if(f->unstable_cnt < 10)	f->unstable_cnt++;
	} else {
		f->unstable_cnt = 0;
	}

	near_north = (f->in_deadband || (f->last_valid_raw <= 15.0f) || (f->last_valid_raw >= 340.0f)) ? 1 : 0;

	// 2) 북쪽 경계에서 플로팅 난수 연속 발생(2회 이상) 또는 전역 연속 난수(3회 이상) -> 데드밴드(0.0도) 강제 잠금
	if((near_north && (f->unstable_cnt >= 2)) || (f->unstable_cnt >= 3)) {
		f->in_deadband    = 1;
		f->stable_deg     = 0.0f;
		f->last_valid_raw = 0.0f;
		f->cand_deg       = raw_deg;
		f->cand_cnt       = 1;
		f->cand_dir       = 0;
		f->buf_pos        = 0;
		for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = 0.0f;
		f->clean_ad = ad_min;
		return;
	}

	// 3) 현재 오픈각(데드밴드) 잠금 상태 -> 3~4회 연속 안정 샘플 확인 전까지 0.0도 유지
	if(f->in_deadband) {
		if(WD_UpdateCandidate(f, raw_deg, 1)) {
			f->in_deadband    = 0;
			f->unstable_cnt   = 0;
			f->stable_deg     = f->cand_deg;
			f->last_valid_raw = f->cand_deg;
			f->buf_pos        = 0;
			for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = f->cand_deg;
			f->cand_cnt       = 0;
			f->cand_dir       = 0;
			f->clean_ad       = raw_ad;
		} else {
			f->clean_ad = ad_min;
		}
		return;
	}

	// 4) 정상 추적 구간
	jump     = WD_CircDiff(raw_deg, f->last_valid_raw);
	max_step = near_north ? 18.0f : 40.0f;

	if((jump <= max_step) && (f->unstable_cnt < 2)) {
		f->cand_cnt       = 0;
		f->cand_dir       = 0;
		f->last_valid_raw = raw_deg;
		f->angle_buf[f->buf_pos++] = raw_deg;
		if(f->buf_pos >= WD_SMOOTH_LEN)	f->buf_pos = 0;
		f->stable_deg = WD_CircMean(f->angle_buf, WD_SMOOTH_LEN);
		f->clean_ad   = raw_ad;
	} else {
		// 갑작스러운 대폭 점프(플로팅 스파이크 또는 고속 회전): 기존 값 유지하며 연속 안정성 확인
		if(WD_UpdateCandidate(f, raw_deg, near_north)) {
			f->unstable_cnt   = 0;
			f->stable_deg     = f->cand_deg;
			f->last_valid_raw = f->cand_deg;
			f->buf_pos        = 0;
			for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = f->cand_deg;
			f->cand_cnt       = 0;
			f->cand_dir       = 0;
			f->clean_ad       = raw_ad;
		}
	}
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

	if(SET_PIN != _ON)	{
		// 일반 운용 모드: 오픈각(데드밴드) + 플로팅 난수 차단 필터 항시 적용 (모델코드 누락/차이 영향 없음)
		WD_FilterStep(ch, idx, (int32_t)GetVal);
		Measure[ch].NowAD_Val = wd_flt[idx].clean_ad;
	} else	{
		// 하드웨어 교정 모드(SET_PIN == _ON): 기존 원시 이동평균 방식 그대로 유지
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
