//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : MCP3426_WDD.C
//[*]	Date : 2016-02-28 (Updated v11 / Ver 7.064: 3-State Clean Open(0.0) -> TopPad(359.9) -> Track(<=355.6))
//[*]	Program version : 2.0	Copyright U&I inc,co.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	실측 구조 기반 3-상태(OPEN / TOP_PAD / TRACK) 단순 필터 (Ver 7.064):
//[*]	  - [STATE_OPEN    ->   0.0도] 0V 풀다운 오픈각(<= 0.3도) 및 역방향 357도 접촉저항 상승 구간(353.x~355.x) 차단
//[*]	                               -> 상단 단자패드(>= 356.0도) 도달 전까지 353.x~355.x 조기 출력 방지
//[*]	  - [STATE_TOP_PAD -> 359.9도] 356.0도 이상(356.x ~ 357도, 단자패드 정점) 구간은 359.9도로 출력
//[*]	                               -> 355.6도 이하로 부드럽게 진입(3샘플 0.18초) 시 즉시 STATE_TRACK 복귀 (335도 잠금 없음)
//[*]	  - [STATE_TRACK   -> 실측각 ] 0.5 ~ 355.6도 구간은 3샘플 원형 평균으로 실시간 추종
//[*]	                               -> 25도 초과 비정상 급변 스파이크만 1차 억제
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
	#define WD_TOP_ENTER_DEG	356.0f		// 상단 단자패드(356.x~357도) 진입 -> 359.9도 출력
	#define WD_TOP_EXIT_DEG		355.7f		// 상단 단자패드 해제 하한 (0.3도 히스테리시스)
	#define WD_CCW_TRACK_MIN	345.0f		// 상단 패드에서 역방향 트랙 이탈 허용 하한

	#define WD_STATE_OPEN		0			// 0.0도 (오픈각)
	#define WD_STATE_TOP_PAD	1			// 359.9도 (356.x ~ 357도 상단 단자패드)
	#define WD_STATE_TRACK		2			// 0.5 ~ 355.9도 (정상 저항 트랙)

typedef struct {
	uint8_t		init;
	uint8_t		state;
	uint8_t		buf_pos;
	uint8_t		exit_cnt;
	uint8_t		fast_ccw_cnt;
	uint8_t		steady_cnt;
	uint8_t		jump_cnt;
	float		last_raw_deg;
	float		fast_ccw_first;
	float		steady_min;
	float		steady_max;
	float		jump_ref;
	float		stable_deg;
	float		angle_buf[WD_SMOOTH_LEN];
	int32_t		clean_ad;
} WD_Filter_t;

	static WD_Filter_t	wd_flt[2] = { {0}, {0} };

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	원형 각도 차이 및 원형(벡터 sin/cos) 평균 유틸리티
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static float WD_CircDiff(float a, float b)
{
	float d = a - b;
	while(d >  180.0f)	d -= 360.0f;
	while(d <= -180.0f)	d += 360.0f;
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
	if(deg >= 359.95)	deg  = 359.9;
	return (float)deg;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	교정 테이블 기반 Raw AD -> Raw 각도 변환 (최대 교정 기준 357.0도 스케일 호환)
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
static void WD_ResetSubCounters(WD_Filter_t *f)
{
	f->exit_cnt     = 0;
	f->fast_ccw_cnt = 0;
	f->steady_cnt   = 0;
	f->jump_cnt     = 0;
}

static void WD_EnterOpen(WD_Filter_t *f, int32_t ad_zero)
{
	uint8_t i;
	f->init         = 1;
	f->state        = WD_STATE_OPEN;
	f->buf_pos      = 0;
	f->last_raw_deg = 0.0f;
	f->stable_deg   = 0.0f;
	WD_ResetSubCounters(f);
	for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = 0.0f;
	f->clean_ad     = ad_zero;
}

static void WD_EnterTopPad(WD_Filter_t *f, int32_t raw_ad)
{
	uint8_t i;
	f->init         = 1;
	f->state        = WD_STATE_TOP_PAD;
	f->buf_pos      = 0;
	f->last_raw_deg = 356.5f;
	f->stable_deg   = 359.9f;
	WD_ResetSubCounters(f);
	for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = 359.9f;
	f->clean_ad     = raw_ad;
}

static void WD_EnterTrack(WD_Filter_t *f, float deg, int32_t raw_ad)
{
	uint8_t i;
	if(deg < 0.0f)					deg = 0.0f;
	if(deg >= WD_TOP_ENTER_DEG)		deg = 359.9f;

	f->init         = 1;
	f->state        = WD_STATE_TRACK;
	f->buf_pos      = 0;
	f->last_raw_deg = deg;
	f->stable_deg   = deg;
	WD_ResetSubCounters(f);
	for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = deg;
	f->clean_ad     = raw_ad;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	3-상태 오픈각 / 상단 단자패드(359.9도) / 정상 트랙 필터 (Ver 7.064)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void WD_FilterStep(uint8_t ch, uint8_t idx, int32_t raw_ad)
{
	WD_Filter_t	*f = &wd_flt[idx];
	int32_t		ad_zero = (int32_t)CFG.P.CH[ch].ADvalue[0];
	float		raw_deg, delta, abs_d, jump, nmin, nmax;

	if(ad_zero < 0)		ad_zero = 0;

	if(raw_ad >= 32750) {
		WD_EnterOpen(f, ad_zero);
		return;
	}

	raw_deg = WD_RawADToDeg(ch, raw_ad);

	// 공통 규칙 1: 하단 0V 오픈각 도달 (<= 0.3도) -> 즉시 STATE_OPEN (0.0도)
	if((raw_deg <= WD_LOWER_ENTER_DEG) || ((f->state == WD_STATE_OPEN) && (raw_deg <= WD_LOWER_EXIT_DEG))) {
		WD_EnterOpen(f, ad_zero);
		return;
	}

	// 공통 규칙 2: 상단 단자패드 정점 도달 (>= 356.0도, 또는 TOP_PAD에서 >= 355.7도) -> 즉시 STATE_TOP_PAD (359.9도)
	if((raw_deg >= WD_TOP_ENTER_DEG) || ((f->state == WD_STATE_TOP_PAD) && (raw_deg >= WD_TOP_EXIT_DEG))) {
		WD_EnterTopPad(f, raw_ad);
		return;
	}

	// 부팅 첫 유효 샘플
	if(!f->init) {
		WD_EnterTrack(f, raw_deg, raw_ad);
		return;
	}

	// -------------------------------------------------------------------------
	// [상태 1] STATE_OPEN (0.0도):
	//   - 역방향 357도 접촉저항 상승 구간(353.x ~ 355.x)은 단자패드(>=356.0도)에
	//     아직 도달하지 않았으므로 조기 해제하지 않고 0.0도 유지!
	// -------------------------------------------------------------------------
	if(f->state == WD_STATE_OPEN) {
		// (A) 정방향(CW) 0.5 ~ 20.0도 이탈 (2샘플 0.12초 비하강 확인)
		if((raw_deg > WD_LOWER_EXIT_DEG) && (raw_deg <= 20.0f)) {
			delta = raw_deg - f->last_raw_deg;
			if((f->exit_cnt > 0) && (delta >= -0.3f) && (delta <= 5.0f)) {
				f->exit_cnt++;
			} else {
				f->exit_cnt = 1;
			}
			f->last_raw_deg = raw_deg;
			f->fast_ccw_cnt = 0;
			f->steady_cnt   = 0;

			if(f->exit_cnt >= 2) {
				WD_EnterTrack(f, raw_deg, raw_ad);
			} else {
				f->clean_ad = ad_zero;
			}
			return;
		} else {
			f->exit_cnt = 0;
		}

		// (B) 고속 역방향(CCW)으로 356도 패드를 완전히 건너뛴 경우 예외 처리:
		//     280~355.6도에서 4연속 단조 감소(-) & 누적 4.0도 이상 하강 시에만 해제
		//     (357도 접촉저항은 상승 또는 흔들림이므로 절대 걸리지 않음)
		if((raw_deg >= 280.0f) && (raw_deg < WD_TOP_EXIT_DEG)) {
			delta = raw_deg - f->last_raw_deg;
			if((f->fast_ccw_cnt > 0) && (delta <= -0.5f) && (delta >= -20.0f)) {
				f->fast_ccw_cnt++;
			} else {
				f->fast_ccw_cnt   = 1;
				f->fast_ccw_first = raw_deg;
			}
			if((f->fast_ccw_cnt >= 4) && ((f->fast_ccw_first - raw_deg) >= 4.0f)) {
				WD_EnterTrack(f, raw_deg, raw_ad);
				return;
			}
		} else {
			f->fast_ccw_cnt = 0;
		}

		// (C) 고속 회전 후 중간 대역(20~345도) 완전 정지 복구 안전장치 (1.5초간 폭 <= 0.5도)
		if((raw_deg > 20.0f) && (raw_deg <= 345.0f)) {
			if(f->steady_cnt == 0) {
				f->steady_cnt = 1;
				f->steady_min = raw_deg;
				f->steady_max = raw_deg;
			} else {
				nmin = (raw_deg < f->steady_min) ? raw_deg : f->steady_min;
				nmax = (raw_deg > f->steady_max) ? raw_deg : f->steady_max;
				if((nmax - nmin) <= 0.5f) {
					if(f->steady_cnt < 250)		f->steady_cnt++;
					f->steady_min = nmin;
					f->steady_max = nmax;
				} else {
					f->steady_cnt = 1;
					f->steady_min = raw_deg;
					f->steady_max = raw_deg;
				}
			}
			if(f->steady_cnt >= 25) {
				WD_EnterTrack(f, raw_deg, raw_ad);
				return;
			}
		} else {
			f->steady_cnt = 0;
		}

		f->last_raw_deg = raw_deg;
		f->clean_ad     = ad_zero;
		return;
	}

	// -------------------------------------------------------------------------
	// [상태 2] STATE_TOP_PAD (359.9도):
	//   - 356.5~355.5도 상단 패드를 지나 355.7도 미만 저항 트랙(345~355.6도)으로
	//     부드럽게 내려오면 3샘플(0.18초) 만에 즉시 실측 각도(355.x -> 355.0) 복귀!
	//   - 정방향으로 오픈각(0V)에 떨어질 때의 급하강(|delta| > 2.5도)은 차단하여
	//     359.9도 -> 0.0도로 깔끔하게 전환!
	// -------------------------------------------------------------------------
	if(f->state == WD_STATE_TOP_PAD) {
		if((raw_deg >= WD_CCW_TRACK_MIN) && (raw_deg < WD_TOP_EXIT_DEG)) {
			delta = raw_deg - f->last_raw_deg;
			abs_d = (delta < 0.0f) ? -delta : delta;
			if((f->exit_cnt > 0) && (abs_d <= 2.5f)) {
				f->exit_cnt++;
			} else if(abs_d <= 3.5f) {
				f->exit_cnt = 1;
			} else {
				f->exit_cnt = 0;
			}
			f->last_raw_deg = raw_deg;

			if(f->exit_cnt >= 3) {
				WD_EnterTrack(f, raw_deg, raw_ad);
			}
			return;
		}

		// 정방향으로 345도 미만 급하강(오픈각 방전) -> 바로 0.0도 전환 준비 (스파이크 출력 차단)
		if(raw_deg < 300.0f) {
			WD_EnterOpen(f, ad_zero);
			return;
		}

		f->exit_cnt     = 0;
		f->last_raw_deg = raw_deg;
		return;
	}

	// -------------------------------------------------------------------------
	// [상태 3] STATE_TRACK (0.5 ~ 355.9도):
	//   - 정상 저항 트랙 실시간 추종 (335도 0점 잠금 없음)
	//   - 25도 초과 비정상 급변(오픈각 방전 스파이크 등)만 3샘플 검증으로 차단
	// -------------------------------------------------------------------------
	jump = WD_CircDiff(raw_deg, f->last_raw_deg);
	if(jump <= 25.0f) {
		f->jump_cnt     = 0;
		f->last_raw_deg = raw_deg;
		f->angle_buf[f->buf_pos++] = raw_deg;
		if(f->buf_pos >= WD_SMOOTH_LEN)	f->buf_pos = 0;
		f->stable_deg   = WD_CircMean(f->angle_buf, WD_SMOOTH_LEN);
		f->clean_ad     = raw_ad;
		return;
	}

	// 25도 초과 급변 시 3샘플 연속 일관성(<= 5도) 확인 후에만 반영
	if((f->jump_cnt > 0) && (WD_CircDiff(raw_deg, f->jump_ref) <= 5.0f)) {
		f->jump_cnt++;
		f->jump_ref = raw_deg;
		if(f->jump_cnt >= 3) {
			WD_EnterTrack(f, raw_deg, raw_ad);
		}
	} else {
		f->jump_cnt = 1;
		f->jump_ref = raw_deg;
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
		// 일반 운용 모드: 3-상태 오픈각 / 상단 단자패드(359.9도) / 정상 트랙 필터 적용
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

	if(ReturnVal <=   0.0f)	ReturnVal =   0.0f;
	if(ReturnVal >= 359.95f)	ReturnVal = 359.9f;	// 359.9도 정상 출력 보존

	return	ReturnVal;
}
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
