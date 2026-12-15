#ifndef __STM32F10x_FLASH_H
#define __STM32F10x_FLASH_H

#ifdef __cplusplus
 extern "C" {
#endif

#include "stm32f10x.h"

typedef enum
{
  FLASH_BUSY = 1,
  FLASH_ERROR_PG,
  FLASH_ERROR_WRP,
  FLASH_COMPLETE,
  FLASH_TIMEOUT
} FLASH_Status;

#define FLASH_FLAG_BSY                 ((uint32_t)0x00000001)
#define FLASH_FLAG_EOP                 ((uint32_t)0x00000020)
#define FLASH_FLAG_PGERR               ((uint32_t)0x00000004)
#define FLASH_FLAG_WRPRTERR            ((uint32_t)0x00000010)
#define FLASH_FLAG_OPTERR              ((uint32_t)0x00000001)

void FLASH_Unlock(void);
void FLASH_Lock(void);
FLASH_Status FLASH_ErasePage(uint32_t Page_Address);
FLASH_Status FLASH_ProgramWord(uint32_t Address, uint32_t Data);
FLASH_Status FLASH_GetBank1Status(void);
FLASH_Status FLASH_WaitForLastOperation(uint32_t Timeout);

#ifdef __cplusplus
}
#endif

#endif /* __STM32F10x_FLASH_H */
