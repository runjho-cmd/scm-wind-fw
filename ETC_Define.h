#ifndef __ETC_H__
#define __ETC_H__

#include <stdint.h>

//[*]---------------------------------------------------------------------------[*]
//[*] Program & Module Versions
//[*]---------------------------------------------------------------------------[*]
#define SETUP_PROGRAM_VERSION       5.364f
#define TMR_VERSION                 0.298f
#define WIN_VERSION                 7.063f
#define DWI_VERSION                 3.230f
#define ANL_VERSION                 0.302f
#define TMP_VERSION                 0.302f
#define RAD_VERSION                 6.173f
#define DIO_VERSION                 2.229f
#define SIO_VERSION                 6.392f
#define TC8_VERSION                 2.321f
#define AE8_VERSION                 6.192f

//[*]---------------------------------------------------------------------------[*]
//[*] SCM Module Types
//[*]---------------------------------------------------------------------------[*]
#define SCM_ANL                     0
#define SCM_DIO                     1
#define SCM_DWI                     2
#define SCM_SIO                     3
#define SCM_TMP                     4
#define SCM_WIN                     5
#define SCM_RAD                     6
#define SCM_SP2                     7
#define SCM_TMR                     8
#define SCM_VTC                     9
#define SCM_EXT_AE8                 10
#define SCM_EXT_TC8                 11
#define SCM_EXT_DCU500W             12

//[*]---------------------------------------------------------------------------[*]
//[*] Common Defines & Macros
//[*]---------------------------------------------------------------------------[*]
#define __ramfunc
#define DEFINE_FLAG

#define DONtCARE                    0
#define ON                          1
#define OFF                         0
#define _ON                         0
#define _OFF                        1
#define HIGH                        1
#define LOW                         0
#define _HIGH                       0
#define _LOW                        1

#ifndef __cplusplus
#define true                        1
#define false                       0
#endif

#define Word_X_msb_lsb(S)           { uint16_t D = (S >> 8) & 0x00FF; S <<= 8; S |= D; }
#define CompSensorType(S,A,B)       (((S >= A) && (S <= B)) ? true : false)
#define ABS(x)                      (((x) >= 0) ? (x) : (-(x)))
#define max(a,b)                    (((a) > (b)) ? (a) : (b))
#define min(a,b)                    (((a) < (b)) ? (a) : (b))
#define EXCLUDE(S,C,B)              ((S > C) || (B < C))
#define INCLUDE(S,C,B)              ((S <= C) && (B >= C))

#ifndef M_PI
#define M_PI                        3.14159265358979323846
#endif

//[*]---------------------------------------------------------------------------[*]
//[*] Client / Host Protocol Commands & ACKs
//[*]---------------------------------------------------------------------------[*]
#define CLIENT_CMD_CALL_DATA        'C'
#define CLIENT_CMD_MANU_DATA        'M'
#define CLIENT_CMD_MODULE_ID_SET    'I'
#define CLIENT_CMD_DT_SET           'D'
#define CLIENT_CMD_RAING_SET        'R'
#define CLIENT_CMD_OFFSE_SET        'O'
#define CLIENT_CMD_SET_VALUE        'V'
#define CLIENT_CMD_BYPASS_S         'S'
#define CLIENT_CMD_BYPASS_E         'E'
#define CLIENT_CMD_CLEAR_CFG        'F'
#define CLIENT_CMD_SIO_PORT         'P'
#define CLIENT_CMD_FIASH_WR         'W'
#define CLIENT_CMD_BYPASS           'B'

#define CLIENT_ACK_CALL_DATA        'c'
#define CLIENT_ACK_MANU_DATA        'm'
#define CLIENT_ACK_MODULE_ID_SET    'i'
#define CLIENT_ACK_DT_SET           'd'
#define CLIENT_ACK_RAING_SET        'r'
#define CLIENT_ACK_OFFSE_SET        'o'
#define CLIENT_ACK_SET_VALUE        'v'
#define CLIENT_ACK_BYPASS_S         's'
#define CLIENT_ACK_BYPASS_E         'e'
#define CLIENT_ACK_CLEAR_CFG        'f'
#define CLIENT_ACK_SIO_PORT         'p'
#define CLIENT_ACK_FIASH_WR         'w'

#define CLIENT_CMD_DAQ_RESET        'X'
#define TMR_PORT_1_SET              'Y'
#define TMR_PORT_2_SET              'Z'
#define HOST_CMD_OFFSET             'H'
#define HOST_ACK_OFFSET             'h'

//[*]---------------------------------------------------------------------------[*]
//[*] Data Formats & Operating Modes
//[*]---------------------------------------------------------------------------[*]
#define Normal_FORMAT               0
#define KMA2_FORMAT                 1
#define KMA3_FORMAT                 2
#define EXT_LOGGER_FORMAT           3

#define Frequency_Mode              0
#define Pulse_Mode                  1
#define Level_Detect_High           2
#define Level_Detect_Low            3
#define SP2                         4
#define SP1                         5
#define Output_Mode                 6

//[*]---------------------------------------------------------------------------[*]
//[*] Sensor Codes
//[*]---------------------------------------------------------------------------[*]
#define Wind_Derection              0
#define Wind_Speed                  1
#define Temperature                 2
#define Humidity                    3
#define Barometer                   4
#define Solar_Radiation             5
#define Sunshine                    6
#define Radiometers                 7
#define Sun_Photometers             8
#define Rain_Gauge                  9
#define Rain_Detector               10
#define Soil_Sensor                 11
#define Leaf_Wetness_Sensor         12
#define Visibility                  13
#define Present_Weather             14
#define Ceilometer                  15
#define Radiation_Shield            16
#define Snowfall_Sensor             17
#define Water_level                 18
#define Solar_Controller            19
#define Wind_Gust                   20
#define Etc                         21
#define Door_Detector               22
#define GNSS_Derection              23
#define GNSS_Speed                  24
#define GNSS_Position               25
#define DewPoint                    26

//[*]---------------------------------------------------------------------------[*]
//[*] Wind Direction Sensor Models
//[*]---------------------------------------------------------------------------[*]
#define WD_RM_Young_05103           0
#define WD_RM_Young_05103L          1
#define WD_RM_Young_05103V          2
#define WD_RM_Young_05106           3
#define WD_RM_Young_81000           4
#define WD_RM_Young_86000           5
#define WD_Gill_WindObserver_II     6
#define WD_Gill_WindObserver_65     7
#define WD_Gill_WindObserver_70     8
#define WD_Gill_WindObserver_75     9
#define WD_Gill_WindObserver_90     10
#define WD_WL_WD100H                11
#define WD_WL_WD100H_S              12
#define WD_LAMBRECHT_16470          13
#define WD_WWV_100                  14
#define WD_Usonic_3_omni            15
#define WD_WAV151                   16
#define WD_RM_Young_91000           17
#define WD_Vaisala_WMT700           18

//[*]---------------------------------------------------------------------------[*]
//[*] Wind Speed Sensor Models
//[*]---------------------------------------------------------------------------[*]
#define WS_RM_Young_05103           0
#define WS_RM_Young_05103L          1
#define WS_RM_Young_05103V          2
#define WS_RM_Young_05106           3
#define WS_RM_Young_81000           4
#define WS_RM_Young_86000           5
#define WS_Gill_WindObserver_II     6
#define WS_Gill_WindObserver_65     7
#define WS_Gill_WindObserver_70     8
#define WS_Gill_WindObserver_75     9
#define WS_Gill_WindObserver_90     10
#define WS_WL_WS100H                11
#define WS_WL_WS100H_S              12
#define WS_LAMBRECHT_16470          13
#define WS_WWA_100                  14
#define WS_Usonic_3_omni            15
#define WS_WAV151                   16
#define WS_RM_Young_91000           17
#define WS_Vaisala_WMT700           18

//[*]---------------------------------------------------------------------------[*]
//[*] Etc / Gust / RPM Models
//[*]---------------------------------------------------------------------------[*]
#define Don_t_Care                  0
#define Wind_Direction_Gust         1
#define Wind_Speed_Gust             2
#define RPM_Detect                  3
#define Digital_Output              4

//[*]---------------------------------------------------------------------------[*]
//[*] Communication Protocol Structures (1-Byte Packed — Exact Original Layout)
//[*] ClientCmdProtocol_t : 53 Bytes (0x35)
//[*] ClientAckProtocol_t : 46 Bytes (0x2E)
//[*]---------------------------------------------------------------------------[*]
#pragma pack(push, 1)

typedef struct {
    uint16_t    Header;
    uint8_t     Command;
    uint8_t     Hour;
    uint8_t     Minute;
    uint8_t     Sec;
    uint8_t     ClientID;
    uint8_t     ClientCH;
    uint8_t     ModuleType;
    uint8_t     SensorCode;
    uint8_t     SensorModel;
    uint16_t    ProtocolPOS;
    uint8_t     SIO_Device;
    uint8_t     ReferPos;
    uint16_t    MaxVolt;
    int32_t     NowAD;
    int32_t     SetAD;
    float       ReferValue;
    float       Offset;
    uint32_t    BaudRate;
    float       SetValue;
    float       StatusMAX;
    float       StatusMIN;
    uint16_t    CheckSum;
    uint16_t    Tail;
} ClientCmdProtocol_t;

typedef union {
    ClientCmdProtocol_t P;
    uint8_t             Bytes[sizeof(ClientCmdProtocol_t)];
} ClientCmdProtocol_u;

typedef struct {
    uint16_t    Header;
    uint8_t     Command;
    uint8_t     ClientID;
    uint8_t     ClientCH;
    uint8_t     ModuleType;
    float       ModuleVersion;
    uint8_t     SensorStatus;
    uint8_t     SensorCode;
    uint8_t     SensorModel;
    int32_t     ProtocolPOS;
    int32_t     NowAD;
    int32_t     SetAD;
    uint8_t     ReferPos;
    float       ReferValue;
    float       Offset;
    float       ResultData[2];
    uint16_t    CheckSum;
    uint16_t    Tail;
} ClientAckProtocol_t;

typedef union {
    ClientAckProtocol_t P;
    uint8_t             Bytes[sizeof(ClientAckProtocol_t)];
} ClientAckProtocol_u;

#pragma pack(pop)

// Compile-time size verification against original Keil project.axf / main.crf
typedef char _assert_cmd_size[(sizeof(ClientCmdProtocol_u) == 53) ? 1 : -1];
typedef char _assert_ack_size[(sizeof(ClientAckProtocol_u) == 46) ? 1 : -1];

//[*]---------------------------------------------------------------------------[*]
//[*] Common Runtime Variables Structure (Exact Original Types)
//[*]---------------------------------------------------------------------------[*]
typedef struct {
    volatile uint16_t   StartFlag;
    volatile uint16_t   mSecCounter;
    volatile uint16_t   mSec500;
    volatile uint8_t    mSec;
    volatile uint8_t    OldmSec;
    volatile uint8_t    Sec;
    volatile uint8_t    OldSec;
    volatile uint8_t    RxSec;
    volatile uint8_t    RxMin;
    volatile uint8_t    RxOldMin;
    volatile uint8_t    MasterRxSTA;
    volatile uint8_t    MasterRxCNT;
    volatile int16_t    Led1_Del;
    volatile int16_t    Led2_Del;
    volatile int16_t    TxLedDel;
    volatile int16_t    CFG_SetDel;
    volatile uint16_t   SampleTime;
    volatile uint8_t    SampleChannel;
    volatile uint8_t    ProtocolFormat;
} CommonVal_t;

extern ClientAckProtocol_u  TxProtocol;
extern ClientCmdProtocol_u  RxProtocol;
extern CommonVal_t          CommonVal;

#endif // __ETC_H__
