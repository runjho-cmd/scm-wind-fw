//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : uart.c
//[*]	Date : 2015-09-14
//[*]	Program version : 1.0	Copyright U&I inc,co.
//[*]	Program by Mok Jinmin(DaeGal)
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
#include "stm32f10x.h"
#include "main.h"
#include "uart.h"
#include <stdio.h>
#include <stdlib.h>

USART_TypeDef* COM_USART		 [COMn] = {	EVAL_COM1, EVAL_COM2, EVAL_COM3	};
GPIO_TypeDef*  COM_TX_PORT		 [COMn] = {	EVAL_COM1_TX_GPIO_PORT, EVAL_COM2_TX_GPIO_PORT, EVAL_COM3_TX_GPIO_PORT	};
GPIO_TypeDef*  COM_RX_PORT		 [COMn] = {	EVAL_COM1_RX_GPIO_PORT, EVAL_COM2_RX_GPIO_PORT, EVAL_COM3_RX_GPIO_PORT	};
const uint32_t COM_USART_CLK	 [COMn] = {	EVAL_COM1_CLK, EVAL_COM2_CLK, EVAL_COM3_CLK	};
const uint16_t COM_TX_PIN		 [COMn] = {	EVAL_COM1_TX_PIN, EVAL_COM2_TX_PIN, EVAL_COM3_TX_PIN	};
const uint16_t COM_RX_PIN		 [COMn] = {	EVAL_COM1_RX_PIN, EVAL_COM2_RX_PIN, EVAL_COM3_RX_PIN	};
const uint16_t COM_TX_PIN_SOURCE [COMn] = {	EVAL_COM1_TX_SOURCE, EVAL_COM2_TX_SOURCE, EVAL_COM3_TX_SOURCE	};
const uint16_t COM_RX_PIN_SOURCE [COMn] = {	EVAL_COM1_RX_SOURCE, EVAL_COM2_RX_SOURCE, EVAL_COM3_RX_SOURCE	};
const uint16_t COM_RX_IRQs		 [COMn] = {	EVAL_COM1_IRQn, EVAL_COM2_IRQn, EVAL_COM3_IRQn	};

void STM_EVAL_COMInit(COM_TypeDef COM, USART_InitTypeDef* USART_InitStruct)
{
	GPIO_InitTypeDef	GPIO_InitStructure;
	NVIC_InitTypeDef	NVIC_InitStructure;

	NVIC_InitStructure.NVIC_IRQChannel					 = COM_RX_IRQs[COM];
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority		 = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd				 = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	if(COM == COM1)	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	if(COM == COM2)	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	if(COM == COM3)	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

	GPIO_InitStructure.GPIO_Pin   = COM_TX_PIN[COM];
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
	GPIO_Init(COM_TX_PORT[COM], &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin   = COM_RX_PIN[COM];
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
	GPIO_Init(COM_RX_PORT[COM], &GPIO_InitStructure);

	USART_Init    (COM_USART[COM], USART_InitStruct);
	USART_ITConfig(COM_USART[COM], USART_IT_RXNE, ENABLE);
	USART_Cmd     (COM_USART[COM], ENABLE);
}

#ifdef	USED_COM1_PORT
COM1_Q_t	COM1Q;

void Com1_Init(long Speed, uint16_t Data, uint16_t Parity, uint16_t Stop)
{
	USART_InitTypeDef	USART_InitStructure;

	COM1Q.RxSp = COM1Q.RxEp = COM1Q.CheckAdd	= 0;
	COM1Q.TxSp = COM1Q.TxEp = COM1Q.TxFlag		= 0;

	if(Data == UART_DataBit_08	)			Data = USART_WordLength_8b;
	else									Data = USART_WordLength_9b;

	if		  (Parity == UART_PariBit_NO)	Parity = USART_Parity_No;
	else	if(Parity == UART_PariBit_EV)	Parity = USART_Parity_Even;
	else									Parity = USART_Parity_Odd;

	if(Stop == UART_StopBit_01)				Stop = USART_StopBits_1;
	else									Stop = USART_StopBits_2;

	USART_InitStructure.USART_BaudRate				= Speed;
	USART_InitStructure.USART_WordLength			= Data;
	USART_InitStructure.USART_StopBits				= Stop;
	USART_InitStructure.USART_Parity				= Parity;
	USART_InitStructure.USART_HardwareFlowControl	= USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode					= USART_Mode_Rx | USART_Mode_Tx;

	STM_EVAL_COMInit(COM1, &USART_InitStructure);
}

void USART1_IRQHandler(void)
{
	unsigned short int	RxChar, Index;

	if(USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)	{
		RxChar = USART_ReceiveData(USART1) & 0xFF;

		Index = COM1Q.RxEp >> 1;
		if(COM1Q.RxEp & 0x0001)	COM1Q.RXBuffer[Index] = ((COM1Q.RXBuffer[Index] & 0xFF00) |  (RxChar       & 0x00FF));
		else					COM1Q.RXBuffer[Index] = ((COM1Q.RXBuffer[Index] & 0x00FF) | ((RxChar << 8) & 0xFF00));

		if(++COM1Q.RxEp >= (COM1_RX_BUF_SIZE << 1))		COM1Q.RxEp = 0;

		USART_ClearITPendingBit(USART1, USART_IT_RXNE);
	}
}

void Com1_TxBufferCheck(void)
{
	unsigned short int	TxChar, Index;

	if(USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET)	return;

	if(COM1Q.TxEp != COM1Q.TxSp)	{
		Index 	= COM1Q.TxSp >> 1;
		TxChar 	= COM1Q.TXBuffer[Index];

		if(COM1Q.TxSp & 0x0001)	TxChar =  (TxChar       & 0x00FF);
		else					TxChar = ((TxChar >> 8) & 0x00FF);

		if(++COM1Q.TxSp >= (COM1_TX_BUF_SIZE << 1))		COM1Q.TxSp = 0;

		USART_SendData(USART1, TxChar);
	}
}

void Com1_PutChar(unsigned short int TxChar)
{
	unsigned short int	Index;

	Index = COM1Q.TxEp >> 1;
	if(COM1Q.TxEp & 0x0001)	COM1Q.TXBuffer[Index] = ((COM1Q.TXBuffer[Index] & 0xFF00) |  (TxChar       & 0x00FF));
	else					COM1Q.TXBuffer[Index] = ((COM1Q.TXBuffer[Index] & 0x00FF) | ((TxChar << 8) & 0xFF00));

	if(++COM1Q.TxEp >= (COM1_TX_BUF_SIZE << 1))		COM1Q.TxEp = 0;
}

short int Com1_GetChar(void)
{
	unsigned short int	RxChar, Index;

	if(COM1Q.RxEp == COM1Q.RxSp)		return	-1;

	Index 	= COM1Q.RxSp >> 1;
	RxChar 	= COM1Q.RXBuffer[Index];

	if(COM1Q.RxSp & 0x0001)	RxChar =  (RxChar       & 0x00FF);
	else					RxChar = ((RxChar >> 8) & 0x00FF);

	if(++COM1Q.RxSp >= (COM1_RX_BUF_SIZE << 1))		COM1Q.RxSp = 0;

	return	RxChar;
}

void Com1_ClearChceksum(void)
{
	COM1Q.CheckAdd = 0x00;
}

void Com1_PutSTR(const char *str, int size)
{
	short int i;
	for(i=0; i<size; i++)	Com1_PutChar(str[i]);
}
#endif	// USED_COM1_PORT

#ifdef	USED_COM2_PORT
COM2_Q_t	COM2Q;

void Com2_Init(long Speed, uint16_t Data, uint16_t Parity, uint16_t Stop)
{
	USART_InitTypeDef	USART_InitStructure;

	COM2Q.RxSp = COM2Q.RxEp = COM2Q.CheckAdd	= 0;
	COM2Q.TxSp = COM2Q.TxEp = COM2Q.TxFlag		= 0;

	if(Data == UART_DataBit_08	)			Data = USART_WordLength_8b;
	else									Data = USART_WordLength_9b;

	if		  (Parity == UART_PariBit_NO)	Parity = USART_Parity_No;
	else	if(Parity == UART_PariBit_EV)	Parity = USART_Parity_Even;
	else									Parity = USART_Parity_Odd;

	if(Stop == UART_StopBit_01)				Stop = USART_StopBits_1;
	else									Stop = USART_StopBits_2;

	USART_InitStructure.USART_BaudRate				= Speed;
	USART_InitStructure.USART_WordLength			= Data;
	USART_InitStructure.USART_StopBits				= Stop;
	USART_InitStructure.USART_Parity				= Parity;
	USART_InitStructure.USART_HardwareFlowControl	= USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode					= USART_Mode_Rx | USART_Mode_Tx;

	STM_EVAL_COMInit(COM2, &USART_InitStructure);
}

void USART2_IRQHandler(void)
{
	unsigned short int	RxChar, Index;

	if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)	{
		RxChar = USART_ReceiveData(USART2) & 0xFF;

		Index = COM2Q.RxEp >> 1;
		if(COM2Q.RxEp & 0x0001)	COM2Q.RXBuffer[Index] = ((COM2Q.RXBuffer[Index] & 0xFF00) |  (RxChar       & 0x00FF));
		else					COM2Q.RXBuffer[Index] = ((COM2Q.RXBuffer[Index] & 0x00FF) | ((RxChar << 8) & 0xFF00));

		if(++COM2Q.RxEp >= (COM2_RX_BUF_SIZE << 1))		COM2Q.RxEp = 0;

		USART_ClearITPendingBit(USART2, USART_IT_RXNE);
	}
}

void Com2_TxBufferCheck(void)
{
	unsigned short int	TxChar, Index;

	if(USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET)		return;

	if(COM2Q.TxEp != COM2Q.TxSp)	{
		Index 	= COM2Q.TxSp >> 1;
		TxChar 	= COM2Q.TXBuffer[Index];

		if(COM2Q.TxSp & 0x0001)	TxChar =  (TxChar       & 0x00FF);
		else					TxChar = ((TxChar >> 8) & 0x00FF);

		if(++COM2Q.TxSp >= (COM2_TX_BUF_SIZE << 1))		COM2Q.TxSp = 0;

		USART_SendData(USART2, TxChar);
	}
}

void Com2_PutChar(unsigned short int TxChar)
{
	unsigned short int	Index;

	Index = COM2Q.TxEp >> 1;
	if(COM2Q.TxEp & 0x0001)	COM2Q.TXBuffer[Index] = ((COM2Q.TXBuffer[Index] & 0xFF00) |  (TxChar       & 0x00FF));
	else					COM2Q.TXBuffer[Index] = ((COM2Q.TXBuffer[Index] & 0x00FF) | ((TxChar << 8) & 0xFF00));

	if(++COM2Q.TxEp >= (COM2_TX_BUF_SIZE << 1))		COM2Q.TxEp = 0;
}

short int Com2_GetChar(void)
{
	unsigned short int	RxChar, Index;

	if(COM2Q.RxEp == COM2Q.RxSp)		return	-1;

	Index 	= COM2Q.RxSp >> 1;
	RxChar 	= COM2Q.RXBuffer[Index];

	if(COM2Q.RxSp & 0x0001)	RxChar =  (RxChar       & 0x00FF);
	else					RxChar = ((RxChar >> 8) & 0x00FF);

	if(++COM2Q.RxSp >= (COM2_RX_BUF_SIZE << 1))		COM2Q.RxSp = 0;

	return	RxChar;
}

void Com2_ClearChceksum(void)
{
	COM2Q.CheckAdd = 0x00;
}

void Com2_PutSTR(const char *str, int size)
{
	short int i;
	for(i=0; i<size; i++)	Com2_PutChar(str[i]);
}
#endif	// USED_COM2_PORT

#ifdef	USED_COM3_PORT
COM3_Q_t	COM3Q;

void Com3_Init(long Speed, uint16_t Data, uint16_t Parity, uint16_t Stop)
{
	USART_InitTypeDef	USART_InitStructure;

	COM3Q.RxSp = COM3Q.RxEp = COM3Q.CheckAdd	= 0;
	COM3Q.TxSp = COM3Q.TxEp = COM3Q.TxFlag		= 0;

	if(Data == UART_DataBit_08	)			Data = USART_WordLength_8b;
	else									Data = USART_WordLength_9b;

	if		  (Parity == UART_PariBit_NO)	Parity = USART_Parity_No;
	else	if(Parity == UART_PariBit_EV)	Parity = USART_Parity_Even;
	else									Parity = USART_Parity_Odd;

	if(Stop == UART_StopBit_01)				Stop = USART_StopBits_1;
	else									Stop = USART_StopBits_2;

	USART_InitStructure.USART_BaudRate				= Speed;
	USART_InitStructure.USART_WordLength			= Data;
	USART_InitStructure.USART_StopBits				= Stop;
	USART_InitStructure.USART_Parity				= Parity;
	USART_InitStructure.USART_HardwareFlowControl	= USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode					= USART_Mode_Rx | USART_Mode_Tx;

	STM_EVAL_COMInit(COM3, &USART_InitStructure);
}

void USART3_IRQHandler(void)
{
	unsigned short int	RxChar, Index;

	if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)	{
		RxChar = USART_ReceiveData(USART3) & 0xFF;

		Index = COM3Q.RxEp >> 1;
		if(COM3Q.RxEp & 0x0001)	COM3Q.RXBuffer[Index] = ((COM3Q.RXBuffer[Index] & 0xFF00) |  (RxChar       & 0x00FF));
		else					COM3Q.RXBuffer[Index] = ((COM3Q.RXBuffer[Index] & 0x00FF) | ((RxChar << 8) & 0xFF00));

		if(++COM3Q.RxEp >= (COM3_RX_BUF_SIZE << 1))		COM3Q.RxEp = 0;

		USART_ClearITPendingBit(USART3, USART_IT_RXNE);
	}
}

void Com3_TxBufferCheck(void)
{
	unsigned short int	TxChar, Index;

	if(USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET)	return;

	if(COM3Q.TxEp != COM3Q.TxSp)	{
		Index 	= COM3Q.TxSp >> 1;
		TxChar 	= COM3Q.TXBuffer[Index];

		if(COM3Q.TxSp & 0x0001)	TxChar =  (TxChar       & 0x00FF);
		else					TxChar = ((TxChar >> 8) & 0x00FF);

		if(++COM3Q.TxSp >= (COM3_TX_BUF_SIZE << 1))		COM3Q.TxSp = 0;

		USART_SendData(USART3, TxChar);
	}
}

void Com3_PutChar(unsigned short int TxChar)
{
	unsigned short int	Index;

	Index = COM3Q.TxEp >> 1;
	if(COM3Q.TxEp & 0x0001)	COM3Q.TXBuffer[Index] = ((COM3Q.TXBuffer[Index] & 0xFF00) |  (TxChar       & 0x00FF));
	else					COM3Q.TXBuffer[Index] = ((COM3Q.TXBuffer[Index] & 0x00FF) | ((TxChar << 8) & 0xFF00));

	if(++COM3Q.TxEp >= (COM3_TX_BUF_SIZE << 1))		COM3Q.TxEp = 0;
}

short int Com3_GetChar(void)
{
	unsigned short int	RxChar, Index;

	if(COM3Q.RxEp == COM3Q.RxSp)		return	-1;

	Index 	= COM3Q.RxSp >> 1;
	RxChar 	= COM3Q.RXBuffer[Index];

	if(COM3Q.RxSp & 0x0001)	RxChar =  (RxChar       & 0x00FF);
	else					RxChar = ((RxChar >> 8) & 0x00FF);

	if(++COM3Q.RxSp >= (COM3_RX_BUF_SIZE << 1))		COM3Q.RxSp = 0;

	return	RxChar;
}

void Com3_ClearChceksum(void)
{
	COM3Q.CheckAdd = 0x00;
}

void Com3_PutSTR(const char *str, int size)
{
	short int i;
	for(i=0; i<size; i++)	Com3_PutChar(str[i]);
}
#endif	// USED_COM3_PORT
