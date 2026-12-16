//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : uart.h
//[*]	Date : 2015-09-14
//[*]	Program version : 1.0	Copyright U&I inc,co.
//[*]	Program by Mok Jinmin(DaeGal)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
#ifndef	__UARTs_H_INCLUDED__
#define	__UARTs_H_INCLUDED__

	#define		BUFFER_EMPTY			(-1)
	#define		USED_COM1_PORT
	#define		USED_COM2_PORT
	#define		USED_COM3_PORT

	#define		UART_DataBit_08		0
	#define		UART_DataBit_07		1

	#define		UART_PariBit_NO		0
	#define		UART_PariBit_EV		1
	#define		UART_PariBit_OD		2

	#define		UART_StopBit_01		0
	#define		UART_StopBit_02		1

#ifdef	USED_COM1_PORT
	#define		COM1_RX_BUF_SIZE		500		//	1000 Bytes
	#define		COM1_TX_BUF_SIZE		500		//	1000 Bytes
	typedef struct  {
		unsigned short	int    RXBuffer[COM1_RX_BUF_SIZE];
		unsigned short	int    TXBuffer[COM1_TX_BUF_SIZE];
		volatile unsigned short	int    RxSp, RxEp;
		volatile unsigned short	int    TxSp, TxEp;
		unsigned short	int    TxFlag      :   8;
		unsigned short	int    CheckAdd    :   8;
	}   COM1_Q_t;
	extern	COM1_Q_t		COM1Q;
	extern  void			Com1_Init			(long Speed, uint16_t Data, uint16_t Parity, uint16_t Stop);
	extern  void			Com1_ClearChceksum	(void);
	extern  void    		Com1_TxBufferCheck	(void);
	extern  short int		Com1_GetChar		(void);
	extern  void		 	Com1_PutChar		(unsigned short int Sdata);
	extern  void 			Com1_PutSTR			(const char *str, int size);
#endif

#ifdef	USED_COM2_PORT
	#define		COM2_RX_BUF_SIZE		300		//	600 Bytes
	#define		COM2_TX_BUF_SIZE		300		//	600 Bytes
	typedef struct  {
		unsigned short	int    RXBuffer[COM2_RX_BUF_SIZE];
		unsigned short	int    TXBuffer[COM2_TX_BUF_SIZE];
		volatile unsigned short	int    RxSp, RxEp;
		volatile unsigned short	int    TxSp, TxEp;
		unsigned short	int    TxFlag      :   8;
		unsigned short	int    CheckAdd    :   8;
	}   COM2_Q_t;
	extern  COM2_Q_t		COM2Q;
	extern	void			Com2_Init			(long Speed, uint16_t Data, uint16_t Parity, uint16_t Stop);
	extern	void    		Com2_ClearChceksum	(void);
	extern  void    		Com2_TxBufferCheck	(void);
	extern  short int		Com2_GetChar		(void);
	extern  void 			Com2_PutChar		(unsigned short int Sdata);
	extern  void 			Com2_PutSTR			(const char *str, int size);
#endif

#ifdef	USED_COM3_PORT
	#define		COM3_RX_BUF_SIZE		300		//	600 Bytes
	#define		COM3_TX_BUF_SIZE		300		//	600 Bytes
	typedef struct  {
		unsigned short	int    RXBuffer[COM3_RX_BUF_SIZE];
		unsigned short	int    TXBuffer[COM3_TX_BUF_SIZE];
		volatile unsigned short	int    RxSp, RxEp;
		volatile unsigned short	int    TxSp, TxEp;
		unsigned short	int    TxFlag      :   8;
		unsigned short	int    CheckAdd    :   8;
	}   COM3_Q_t;
	extern	COM3_Q_t		COM3Q;
	extern  void			Com3_Init			(long Speed, uint16_t Data, uint16_t Parity, uint16_t Stop);
	extern  void			Com3_ClearChceksum	(void);
	extern  void    		Com3_TxBufferCheck	(void);
	extern  short int		Com3_GetChar		(void);
	extern  void			Com3_PutChar		(unsigned short int Sdata);
	extern  void 			Com3_PutSTR			(const char *str, int size);
#endif

typedef enum	{
	COM1 = 0,
	COM2 = 1,
	COM3 = 2
} COM_TypeDef;

	extern  void			STM_EVAL_COMInit(COM_TypeDef COM, USART_InitTypeDef* USART_InitStruct);

	#define COMn                             3

	#define EVAL_COM1                        USART1
	#define EVAL_COM1_CLK                    RCC_APB2Periph_USART1
	#define EVAL_COM1_TX_PIN                 GPIO_Pin_9
	#define EVAL_COM1_TX_GPIO_PORT           GPIOA
	#define EVAL_COM1_TX_SOURCE              GPIO_PinSource9
	#define EVAL_COM1_RX_PIN                 GPIO_Pin_10
	#define EVAL_COM1_RX_GPIO_PORT           GPIOA
	#define EVAL_COM1_RX_SOURCE              GPIO_PinSource10
	#define EVAL_COM1_IRQn                   USART1_IRQn

	#define EVAL_COM2                        USART2
	#define EVAL_COM2_CLK                    RCC_APB1Periph_USART2
	#define EVAL_COM2_TX_PIN                 GPIO_Pin_2
	#define EVAL_COM2_TX_GPIO_PORT           GPIOA
	#define EVAL_COM2_TX_SOURCE              GPIO_PinSource2
	#define EVAL_COM2_RX_PIN                 GPIO_Pin_3
	#define EVAL_COM2_RX_GPIO_PORT           GPIOA
	#define EVAL_COM2_RX_SOURCE              GPIO_PinSource3
	#define EVAL_COM2_IRQn                   USART2_IRQn

	#define EVAL_COM3                        USART3
	#define EVAL_COM3_CLK                    RCC_APB1Periph_USART3
	#define EVAL_COM3_TX_PIN                 GPIO_Pin_10
	#define EVAL_COM3_TX_GPIO_PORT           GPIOB
	#define EVAL_COM3_TX_SOURCE              GPIO_PinSource10
	#define EVAL_COM3_RX_PIN                 GPIO_Pin_11
	#define EVAL_COM3_RX_GPIO_PORT           GPIOB
	#define EVAL_COM3_RX_SOURCE              GPIO_PinSource11
	#define EVAL_COM3_IRQn                   USART3_IRQn

#endif	// __UARTs_H_INCLUDED__
