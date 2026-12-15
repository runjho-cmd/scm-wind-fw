#include "stm32f10x_usart.h"
#include "stm32f10x_rcc.h"

#define CR1_UE_Set                ((uint16_t)0x2000)
#define CR1_UE_Reset              ((uint16_t)0xDFFF)
#define CR1_CLEAR_Mask            ((uint16_t)0xE9F3)
#define CR2_STOP_CLEAR_Mask       ((uint16_t)0xCFFF)
#define CR3_CLEAR_Mask            ((uint16_t)0xFCFF)
#define IT_Mask                   ((uint16_t)0x001F)

void USART_Init(USART_TypeDef* USARTx, USART_InitTypeDef* USART_InitStruct)
{
  uint32_t tmpreg = 0x00, apbclock = 0x00;
  uint32_t integerdivider = 0x00;
  uint32_t fractionaldivider = 0x00;
  uint32_t usartxbase = 0;
  RCC_ClocksTypeDef RCC_ClocksStatus;

  usartxbase = (uint32_t)USARTx;

  tmpreg = USARTx->CR2;
  tmpreg &= CR2_STOP_CLEAR_Mask;
  tmpreg |= (uint32_t)USART_InitStruct->USART_StopBits;
  USARTx->CR2 = (uint16_t)tmpreg;

  tmpreg = USARTx->CR1;
  tmpreg &= CR1_CLEAR_Mask;
  tmpreg |= (uint32_t)USART_InitStruct->USART_WordLength | USART_InitStruct->USART_Parity |
            USART_InitStruct->USART_Mode;
  USARTx->CR1 = (uint16_t)tmpreg;

  tmpreg = USARTx->CR3;
  tmpreg &= CR3_CLEAR_Mask;
  tmpreg |= USART_InitStruct->USART_HardwareFlowControl;
  USARTx->CR3 = (uint16_t)tmpreg;

  RCC_GetClocksFreq(&RCC_ClocksStatus);
  if (usartxbase == USART1_BASE) {
    apbclock = RCC_ClocksStatus.PCLK2_Frequency;
  } else {
    apbclock = RCC_ClocksStatus.PCLK1_Frequency;
  }

  integerdivider = ((25 * apbclock) / (4 * (USART_InitStruct->USART_BaudRate)));
  tmpreg = (integerdivider / 100) << 4;
  fractionaldivider = integerdivider - (100 * (tmpreg >> 4));
  tmpreg |= ((((fractionaldivider * 16) + 50) / 100)) & ((uint8_t)0x0F);
  USARTx->BRR = (uint16_t)tmpreg;
}

void USART_Cmd(USART_TypeDef* USARTx, FunctionalState NewState)
{
  if (NewState != DISABLE) {
    USARTx->CR1 |= CR1_UE_Set;
  } else {
    USARTx->CR1 &= CR1_UE_Reset;
  }
}

void USART_ITConfig(USART_TypeDef* USARTx, uint16_t USART_IT, FunctionalState NewState)
{
  uint32_t usartreg = 0x00, itpos = 0x00, itmask = 0x00;
  uint32_t usartxbase = 0x00;

  usartxbase = (uint32_t)USARTx;
  usartreg = (((uint8_t)USART_IT) >> 0x05);
  itpos = USART_IT & IT_Mask;
  itmask = (((uint32_t)0x01) << itpos);

  if (usartreg == 0x01) {
    usartxbase += 0x0C;
  } else if (usartreg == 0x02) {
    usartxbase += 0x10;
  } else {
    usartxbase += 0x14;
  }

  if (NewState != DISABLE) {
    *(__IO uint32_t*)usartxbase |= itmask;
  } else {
    *(__IO uint32_t*)usartxbase &= ~itmask;
  }
}

void USART_SendData(USART_TypeDef* USARTx, uint16_t Data)
{
  USARTx->DR = (Data & (uint16_t)0x01FF);
}

uint16_t USART_ReceiveData(USART_TypeDef* USARTx)
{
  return (uint16_t)(USARTx->DR & (uint16_t)0x01FF);
}

FlagStatus USART_GetFlagStatus(USART_TypeDef* USARTx, uint16_t USART_FLAG)
{
  if ((USARTx->SR & USART_FLAG) != (uint16_t)RESET) {
    return SET;
  }
  return RESET;
}

ITStatus USART_GetITStatus(USART_TypeDef* USARTx, uint16_t USART_IT)
{
  uint32_t bitpos = 0x00, itmask = 0x00, usartreg = 0x00;

  usartreg = (((uint8_t)USART_IT) >> 0x05);
  itmask = USART_IT & IT_Mask;
  itmask = (uint32_t)0x01 << itmask;

  if (usartreg == 0x01) {
    itmask &= USARTx->CR1;
  } else if (usartreg == 0x02) {
    itmask &= USARTx->CR2;
  } else {
    itmask &= USARTx->CR3;
  }

  bitpos = USART_IT >> 0x08;
  bitpos = (uint32_t)0x01 << bitpos;
  bitpos &= USARTx->SR;

  if ((itmask != (uint16_t)RESET) && (bitpos != (uint16_t)RESET)) {
    return SET;
  }
  return RESET;
}

void USART_ClearITPendingBit(USART_TypeDef* USARTx, uint16_t USART_IT)
{
  uint16_t bitpos = 0x00, itmask = 0x00;
  bitpos = USART_IT >> 0x08;
  itmask = ((uint16_t)0x01 << (uint16_t)bitpos);
  USARTx->SR = (uint16_t)~itmask;
}
