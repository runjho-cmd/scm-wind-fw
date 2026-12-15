#include "stm32f10x_tim.h"

void TIM_TimeBaseInit(TIM_TypeDef* TIMx, TIM_TimeBaseInitTypeDef* TIM_TimeBaseInitStruct)
{
  uint16_t tmpcr1 = 0;
  tmpcr1 = TIMx->CR1;

  if((TIMx == TIM1) || (TIMx == TIM2) || (TIMx == TIM3) || (TIMx == TIM4))
  {
    tmpcr1 &= (uint16_t)(~((uint16_t)(TIM_CR1_DIR | TIM_CR1_CMS)));
    tmpcr1 |= (uint32_t)TIM_TimeBaseInitStruct->TIM_CounterMode;
  }

  tmpcr1 &= (uint16_t)(~((uint16_t)TIM_CR1_CKD));
  tmpcr1 |= (uint32_t)TIM_TimeBaseInitStruct->TIM_ClockDivision;
  TIMx->CR1 = tmpcr1;

  TIMx->ARR = TIM_TimeBaseInitStruct->TIM_Period;
  TIMx->PSC = TIM_TimeBaseInitStruct->TIM_Prescaler;

  if (TIMx == TIM1)
  {
    TIMx->RCR = TIM_TimeBaseInitStruct->TIM_RepetitionCounter;
  }

  TIMx->EGR = TIM_PSCReloadMode_Immediate;
}

void TIM_Cmd(TIM_TypeDef* TIMx, FunctionalState NewState)
{
  if (NewState != DISABLE) {
    TIMx->CR1 |= TIM_CR1_CEN;
  } else {
    TIMx->CR1 &= (uint16_t)(~((uint16_t)TIM_CR1_CEN));
  }
}

void TIM_ITConfig(TIM_TypeDef* TIMx, uint16_t TIM_IT, FunctionalState NewState)
{
  if (NewState != DISABLE) {
    TIMx->DIER |= TIM_IT;
  } else {
    TIMx->DIER &= (uint16_t)~TIM_IT;
  }
}

ITStatus TIM_GetITStatus(TIM_TypeDef* TIMx, uint16_t TIM_IT)
{
  uint16_t itstatus = 0x0, itenable = 0x0;
  itstatus = TIMx->SR & TIM_IT;
  itenable = TIMx->DIER & TIM_IT;
  if ((itstatus != (uint16_t)RESET) && (itenable != (uint16_t)RESET)) {
    return SET;
  }
  return RESET;
}

void TIM_ClearITPendingBit(TIM_TypeDef* TIMx, uint16_t TIM_IT)
{
  TIMx->SR = (uint16_t)~TIM_IT;
}
