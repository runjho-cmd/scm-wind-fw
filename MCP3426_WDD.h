//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	File : MCP3426_WDD.H
//[*]	Date : 2016-02-28 (Updated 2026: RM Young 05103/05106 Deadband Boundary Filter)
//[*]	Program version : 1.1	Copyright U&I inc,co.
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
#ifndef	__WDD_I2C_H_INCLUDED__
#define	__WDD_I2C_H_INCLUDED__

	#ifdef __cplusplus
	extern "C" {
	#endif

	#define	MCP3426_DEVICE_WR		0xD0
	#define	MCP3426_DEVICE_RD		0xD1

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*]	GPIOs Define
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#define CLK_WD_LO		GPIOA->BRR  = GPIO_Pin_3
	#define CLK_WD_HI		GPIOA->BSRR = GPIO_Pin_3

	#define DAT_WD_LO		GPIOA->BRR  = GPIO_Pin_4
	#define DAT_WD_HI		GPIOA->BSRR = GPIO_Pin_4

	#define	DAT_WD_READ		(GPIOA->IDR & GPIO_Pin_4)

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
//[*] MCP3426 Configuration Register
//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	#define	I2C_DEL		200

typedef	struct	{
	uint8_t	Gain		: 2;
	uint8_t	SampleRate	: 2;
	uint8_t	Conversion	: 1;
	uint8_t	Channel		: 2;
	uint8_t	Ready		: 1;
}	MCP3426_t;

typedef	union	{
	MCP3426_t		Bits;
	uint8_t	Bytes[sizeof(MCP3426_t)];
}	MCP3426_u;

	extern	MCP3426_u	MCP3426;

//[*]-------------------------------------------------------------------------------------------------------------------------------------------------------[*]
	extern	void		GPIO_Peripheral_MCP3426_WDD	(void);
	extern	void		Start_I2C_MCP3426_WDD		(void);
	extern	void		Stop_I2C_MCP3426_WDD		(void);
	extern	void		Put_Byte_MCP3426_WDD		(uint8_t val);
	extern	uint8_t		Get_Byte_MCP3426_WDD		(uint8_t Ack);
	extern	void		SetConfig_MCP3426_WDD		(uint8_t Ch);
	extern	void		Read_MCP3426_WDD			(void);
	extern	float		WD_Calculate				(uint8_t CH, int16_t val);

	#ifdef __cplusplus
	}
	#endif

#endif	// __WDD_I2C_H_INCLUDED__
