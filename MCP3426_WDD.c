//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : MCP3426_WDD.C
//[*]	Date : 2016-02-28 (Updated v9 / Ver 7.062: Responsive CCW Exit from 0 Deg & Clean 357->354 Roll-Off Guard)
//[*]	Program version : 1.8	Copyright U&I inc,co.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	실측 현상 기반 최종 보완 (Ver 7.062):
//[*]	  - Ver 7.061에서 0도에서 역방향(CCW)으로 돌릴 때 350도까지 0.0도로 잡히던 원인 해결:
//[*]	    1) GATE 1A의 `abs_d <= 2.0` 조건을 `abs_d <= 4.5`로 완화하고, 353.0도 이상에서 정체/감소 시작 시
//[*]	       2연속(0.12초)이면 즉시 복귀하도록 확장(355도 미만 상단 끝단 편차 대응).
//[*]	    2) GATE 1B의 `delta >= -15.0` 및 `delta <= -0.4` 조건을 `delta <= -0.25` 및 `delta >= -25.0`으로 완화하고,
//[*]	       3연속(0.18초) 및 누적 3.0도 이상 하강 시 즉시 복귀하도록 단축(276~353도 역방향 회전 즉시 추종).
//[*]	    3) GATE 3의 중간 대역 정지 복구 기준을 50샘플(3.0초) -> 20샘플(1.2초, 폭 <= 0.8도)로 단축하여
//[*]	       역방향 회전 후 멈췄을 때 350도 등에서도 빠르게 정상 각도로 복구.
//[*]	  - 정방향(CW) 357->354도 접촉저항 강하 역행 차단(`open_from_top = 1`, 피크 대비 0.8도 하강 시 즉시 0.0도) 및
//[*]	    하단 0.3/0.5도 초협소 0도 구간은 그대로 유지.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#include "main.h"
	#include "ETC_Define.h"
	#include "MCP3426_WDD.h"
	#include "External_INT.h"

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	고속 오픈각 / 양방향 355~357도 경계 필터 상수 및 상태 구조체
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#define WD_SMOOTH_LEN		3
	#define WD_LOWER_ENTER_DEG	0.3f		// 하단 0V 오픈각 진입 임계각
	#define WD_LOWER_EXIT_DEG	0.5f		// 하단 0V 오픈각 해제 임계각
	#define WD_UPPER_GATE_DEG	353.0f		// 역방향(CCW) 상단 트랙 진입 하한각
	#define WD_CW_ARM_DEG		354.5f		// 정방향(CW) 피크-딥 즉시 스냅 무장각
	#define WD_CW_DIP_SNAP_DEG	0.8f		// 정방향 피크 대비 0.8도 이상 하강 시 즉시 0.0도 잠금

typedef struct {
	uint8_t		init;					// 필터 초기화 여부
	uint8_t		in_open;				// 오픈각(0.0도) 잠금 상태
	uint8_t		open_from_top;			// 1: 상단 정방향(CW) 피크-딥에서 진입 -> 0V 도달 전까지 하강 게이트 차단
	uint8_t		buf_pos;				// 원형 평균 버퍼 인덱스

	// STATE_OPEN 이탈 게이트 상태
	uint8_t		g1a_cnt;				// GATE 1A: 역방향(CCW) 353도 이상 안착 카운트
	uint8_t		g1a_top_cnt;			// GATE 1A: 상단 정점 도달(정체/감소 시작) 카운트
	float		g1a_last;

	uint8_t		g1b_cnt;				// GATE 1B: 역방향(CCW) 단조 감소 통과 카운트 (open_from_top==0 전용)
	float		g1b_first;
	float		g1b_last;

	uint8_t		g2_cnt;					// GATE 2: 정방향(CW) 0.5~20도 비하강 이탈 카운트
	float		g2_first;
	float		g2_last;

	uint8_t		g3_cnt;					// GATE 3: 중간 대역 정지(1.2초간 폭 <= 0.8도) 복구 안전장치
	float		g3_min;
	float		g3_max;

	// STATE_TRACK 정방향(CW) 상단 피크-딥 스냅 상태
	uint8_t		cw_armed;				// 정방향 상단 접근 무장 여부
	float		cw_rise_acc;			// 340도 이상 정방향 누적 상승각
	float		cw_peak;				// 정방향 도달 최고 각도

	// STATE_TRACK 이상 점프 / 급하강 감지 상태
	uint8_t		drop_cnt;
	uint8_t		jump_cnt;
	float		jump_ref;
	float		jump_min;
	float		jump_max;

	float		stable_deg;				// 최종 확정 풍향 (Offset 미적용, 0.0 ~ 359.9)
	float		last_valid_raw;			// 직전 확정 raw 풍향
	float		angle_buf[WD_SMOOTH_LEN];
	int32_t		clean_ad;				// 로거 보고용 정제 AD 값
} WD_Filter_t;

	static WD_Filter_t	wd_flt[2] = { {0}, {0} };

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	원형 각도 차이 및 원형(벡터) 평균 유틸리티
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static float WD_SignedCircDiff(float new_deg, float old_deg)
{
	float d = new_deg - old_deg;
	while(d >  180.0f)	d -= 360.0f;
	while(d <= -180.0f)	d += 360.0f;
	return d;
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
//[*]	오픈각 진입 / 정상 추적 전환 헬퍼
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void WD_ResetGates(WD_Filter_t *f)
{
	f->g1a_cnt     = 0;
	f->g1a_top_cnt = 0;
	f->g1b_cnt     = 0;
	f->g2_cnt      = 0;
	f->g3_cnt      = 0;
	f->cw_armed    = 0;
	f->cw_rise_acc = 0.0f;
	f->cw_peak     = 0.0f;
	f->drop_cnt    = 0;
	f->jump_cnt    = 0;
}

static void WD_EnterOpen(WD_Filter_t *f, int32_t ad_zero, uint8_t from_top)
{
	uint8_t i;
	f->in_open        = 1;
	f->init           = 1;
	f->open_from_top  = from_top;
	f->stable_deg     = 0.0f;
	f->last_valid_raw = 0.0f;
	f->buf_pos        = 0;
	WD_ResetGates(f);
	for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = 0.0f;
	f->clean_ad       = ad_zero;
}

static void WD_CommitTrack(WD_Filter_t *f, float deg, int32_t raw_ad)
{
	uint8_t i;
	f->in_open        = 0;
	f->init           = 1;
	f->open_from_top  = 0;
	f->stable_deg     = (deg >= 359.9f) ? 0.0f : deg;
	f->last_valid_raw = deg;
	f->buf_pos        = 0;
	WD_ResetGates(f);
	for(i = 0; i < WD_SMOOTH_LEN; i++)	f->angle_buf[i] = deg;
	f->clean_ad       = raw_ad;
}

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	응답성 개선된 양방향 오픈각 경계 필터 (Ver 7.062)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
static void WD_FilterStep(uint8_t ch, uint8_t idx, int32_t raw_ad)
{
	WD_Filter_t	*f = &wd_flt[idx];
	int32_t		ad_zero = (int32_t)CFG.P.CH[ch].ADvalue[0];
	float		raw_deg, delta, abs_d, sdiff, jump, max_step, rel, nmin, nmax, max_span;
	uint8_t		near_north, in_mid, req, req_g2;

	if(ad_zero < 0)		ad_zero = 0;

	// ADC 풀스케일 포화 보호
	if(raw_ad >= 32750) {
		WD_EnterOpen(f, ad_zero, 0);
		return;
	}

	raw_deg = WD_RawADToDeg(ch, raw_ad);

	// 1) 하단 0V 오픈각 진입 판정 (0.3도 진입 / 0.5도 해제) -> `open_from_top = 0` 해제
	if((raw_deg <= WD_LOWER_ENTER_DEG) || (f->in_open && (raw_deg <= WD_LOWER_EXIT_DEG))) {
		WD_EnterOpen(f, ad_zero, 0);
		return;
	}

	// 부팅 직후 첫 유효 샘플
	if(!f->init) {
		WD_CommitTrack(f, raw_deg, raw_ad);
		return;
	}

	// 2) 현재 오픈각(0.0도) 잠금 상태
	if(f->in_open) {
		// [GATE 2] 정방향(CW) 0.5 ~ 20.0도 트랙 이탈
		if((raw_deg > WD_LOWER_EXIT_DEG) && (raw_deg <= 20.0f)) {
			if(f->g2_cnt == 0) {
				f->g2_cnt   = 1;
				f->g2_first = raw_deg;
				f->g2_last  = raw_deg;
			} else {
				delta = raw_deg - f->g2_last;
				if((delta >= -0.3f) && (delta <= 4.0f)) {
					if(f->g2_cnt < 250)		f->g2_cnt++;
					f->g2_last = raw_deg;
				} else {
					f->g2_cnt   = 1;
					f->g2_first = raw_deg;
					f->g2_last  = raw_deg;
				}
			}
			req_g2 = (!f->open_from_top) ? 2 : 3;
			if((f->g2_cnt >= req_g2) && (f->g2_last >= (f->g2_first - 0.3f))) {
				WD_CommitTrack(f, raw_deg, raw_ad);
				return;
			}
		} else {
			f->g2_cnt = 0;
		}

		// [GATE 1A] 역방향(CCW) 353.0도 이상 상단 트랙 안착 (`open_from_top == 0` 전용)
		if((!f->open_from_top) && (raw_deg >= WD_UPPER_GATE_DEG)) {
			if(f->g1a_cnt == 0) {
				f->g1a_cnt     = 1;
				f->g1a_top_cnt = 0;
				f->g1a_last    = raw_deg;
			} else {
				delta = raw_deg - f->g1a_last;
				abs_d = (delta < 0.0f) ? -delta : delta;
				if(abs_d <= 4.5f) {
					if(f->g1a_cnt < 250)	f->g1a_cnt++;
					if(delta <= 0.4f) {
						if(f->g1a_top_cnt < 250)	f->g1a_top_cnt++;
					} else {
						f->g1a_top_cnt = 0;
					}
					f->g1a_last = raw_deg;
				} else {
					f->g1a_cnt     = 1;
					f->g1a_top_cnt = 0;
					f->g1a_last    = raw_deg;
				}
			}
			if((f->g1a_top_cnt >= 2) || (f->g1a_cnt >= 3)) {
				WD_CommitTrack(f, raw_deg, raw_ad);
				return;
			}
		} else {
			f->g1a_cnt     = 0;
			f->g1a_top_cnt = 0;
		}

		// [GATE 1B] 역방향(CCW) 하강 회전 감지: 275~353도 구간에서 단조 감소(-) 3연속 & 누적 3.0도 하강 시 즉시 복귀
		//           (`open_from_top == 1` 정방향 저속 롤오프 중에는 차단하여 357->354->276 역행 방지)
		if((!f->open_from_top) && (raw_deg >= 275.0f) && (raw_deg < WD_UPPER_GATE_DEG)) {
			if(f->g1b_cnt == 0) {
				f->g1b_cnt   = 1;
				f->g1b_first = raw_deg;
				f->g1b_last  = raw_deg;
			} else {
				delta = raw_deg - f->g1b_last;
				if((delta <= -0.25f) && (delta >= -25.0f)) {
					if(f->g1b_cnt < 250)	f->g1b_cnt++;
					f->g1b_last = raw_deg;
				} else {
					f->g1b_cnt   = 1;
					f->g1b_first = raw_deg;
					f->g1b_last  = raw_deg;
				}
			}
			if((f->g1b_cnt >= 3) && ((f->g1b_first - f->g1b_last) >= 3.0f)) {
				WD_CommitTrack(f, raw_deg, raw_ad);
				return;
			}
		} else {
			f->g1b_cnt = 0;
		}

		// [GATE 3] 중간 대역(20.0 ~ 350.0도) 정지 복구 안전장치 (1.2초=20샘플간 폭 <= 0.8도 안정 시 복구)
		if((raw_deg > 20.0f) && (raw_deg <= 350.0f)) {
			if(f->g3_cnt == 0) {
				f->g3_cnt = 1;
				f->g3_min = raw_deg;
				f->g3_max = raw_deg;
			} else {
				nmin = (raw_deg < f->g3_min) ? raw_deg : f->g3_min;
				nmax = (raw_deg > f->g3_max) ? raw_deg : f->g3_max;
				if((nmax - nmin) <= 0.8f) {
					if(f->g3_cnt < 250)		f->g3_cnt++;
					f->g3_min = nmin;
					f->g3_max = nmax;
				} else {
					f->g3_cnt = 1;
					f->g3_min = raw_deg;
					f->g3_max = raw_deg;
				}
			}
			if(f->g3_cnt >= 20) {
				WD_CommitTrack(f, raw_deg, raw_ad);
				return;
			}
		} else {
			f->g3_cnt = 0;
		}

		f->clean_ad = ad_zero;
		return;
	}

	// 3) 정상 추적 구간 (STATE_TRACK)
	if(f->cw_armed && (f->cw_peak >= WD_CW_ARM_DEG)) {
		if(raw_deg > f->cw_peak) {
			f->cw_peak = raw_deg;
		} else if(raw_deg <= (f->cw_peak - WD_CW_DIP_SNAP_DEG)) {
			WD_EnterOpen(f, ad_zero, 1);
			return;
		}
	}

	sdiff    = WD_SignedCircDiff(raw_deg, f->last_valid_raw);
	jump     = (sdiff < 0.0f) ? -sdiff : sdiff;
	max_step = (f->last_valid_raw >= 345.0f) ? 10.0f : 15.0f;

	if(jump <= max_step) {
		f->drop_cnt = 0;
		f->jump_cnt = 0;

		if(raw_deg >= 340.0f) {
			if(sdiff > 0.1f) {
				f->cw_rise_acc += sdiff;
				if(f->cw_rise_acc > 30.0f)	f->cw_rise_acc = 30.0f;
			} else if(sdiff < -0.5f) {
				f->cw_rise_acc += sdiff;
				if(f->cw_rise_acc < 0.0f)	f->cw_rise_acc = 0.0f;
			}
			if((raw_deg >= WD_CW_ARM_DEG) && (f->cw_rise_acc >= 2.5f)) {
				if(!f->cw_armed) {
					f->cw_armed = 1;
					f->cw_peak  = raw_deg;
				} else if(raw_deg > f->cw_peak) {
					f->cw_peak  = raw_deg;
				}
			}
		} else {
			f->cw_armed    = 0;
			f->cw_rise_acc = 0.0f;
			f->cw_peak     = 0.0f;
		}

		f->last_valid_raw = raw_deg;
		f->angle_buf[f->buf_pos++] = raw_deg;
		if(f->buf_pos >= WD_SMOOTH_LEN)		f->buf_pos = 0;
		f->stable_deg     = WD_CircMean(f->angle_buf, WD_SMOOTH_LEN);
		if(f->cw_armed && (f->stable_deg < (f->cw_peak - 0.4f))) {
			f->stable_deg = f->cw_peak;
		}
		f->clean_ad       = raw_ad;
		return;
	}

	if((f->last_valid_raw >= 340.0f) && (raw_deg < (f->last_valid_raw - 10.0f))) {
		f->drop_cnt++;
		if(f->drop_cnt >= 2) {
			WD_EnterOpen(f, ad_zero, 1);
		}
		return;
	} else {
		f->drop_cnt = 0;
	}

	near_north = ((f->last_valid_raw >= 340.0f) || (f->last_valid_raw <= 20.0f)) ? 1 : 0;
	in_mid     = ((raw_deg > 20.0f) && (raw_deg < WD_UPPER_GATE_DEG)) ? 1 : 0;
	req        = (near_north && in_mid) ? 40 : 8;
	max_span   = (near_north && in_mid) ? 0.6f : 3.0f;

	if(f->jump_cnt == 0) {
		f->jump_cnt = 1;
		f->jump_ref = raw_deg;
		f->jump_min = 0.0f;
		f->jump_max = 0.0f;
	} else {
		rel  = WD_SignedCircDiff(raw_deg, f->jump_ref);
		nmin = (rel < f->jump_min) ? rel : f->jump_min;
		nmax = (rel > f->jump_max) ? rel : f->jump_max;
		if((nmax - nmin) <= max_span) {
			if(f->jump_cnt < 250)	f->jump_cnt++;
			f->jump_min = nmin;
			f->jump_max = nmax;
		} else {
			f->jump_cnt = 1;
			f->jump_ref = raw_deg;
			f->jump_min = 0.0f;
			f->jump_max = 0.0f;
		}
	}

	if(f->jump_cnt >= req) {
		WD_CommitTrack(f, raw_deg, raw_ad);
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
		// 일반 운용 모드: 16.7Hz 고속 응답성 개선 필터 적용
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
