#ifndef	__EXT_INT_H_INCLUDED__
#define	__EXT_INT_H_INCLUDED__

	extern	void	EXTI0_Configuration		(void);
	extern	void	EXTI2_Configuration		(void);

	extern	void	Sample_Frequency		(uint8_t pos);
	extern	float	Fre_Calculate			(uint8_t CH, double FreVal);

#endif	// __EXT_INT_H_INCLUDED__
