/* add user code begin Header */
/**
  **************************************************************************
  * @file     at32f45x_int.c
  * @brief    main interrupt service routines.
  **************************************************************************
  *
  * Copyright (c) 2025, Artery Technology, All rights reserved.
  * SPDX-License-Identifier: BSD-3-Clause
  *
  **************************************************************************
  */
/* add user code end Header */

/* includes ------------------------------------------------------------------*/
#include "at32f45x_int.h"
#include "wk_system.h"
#include "freertos_app.h"

/* private includes ----------------------------------------------------------*/
/* add user code begin private includes */

/* add user code end private includes */

/* private typedef -----------------------------------------------------------*/
/* add user code begin private typedef */

/* add user code end private typedef */

/* private define ------------------------------------------------------------*/
/* add user code begin private define */

/* add user code end private define */

/* private macro -------------------------------------------------------------*/
/* add user code begin private macro */

/* add user code end private macro */

/* private variables ---------------------------------------------------------*/
/* add user code begin private variables */

/* add user code end private variables */

/* private function prototypes --------------------------------------------*/
/* add user code begin function prototypes */

/* add user code end function prototypes */

/* private user code ---------------------------------------------------------*/
/* add user code begin 0 */

/* add user code end 0 */

/* external variables ---------------------------------------------------------*/
/* add user code begin external variables */

/* add user code end external variables */

/**
  * @brief  this function handles nmi exception.
  * @param  none
  * @retval none
  */
void NMI_Handler(void)
{
  /* add user code begin NonMaskableInt_IRQ 0 */

  /* add user code end NonMaskableInt_IRQ 0 */

  /* add user code begin NonMaskableInt_IRQ 1 */

  /* add user code end NonMaskableInt_IRQ 1 */
}

/**
  * @brief  this function handles hard fault exception.
  * @param  none
  * @retval none
  */
void HardFault_Handler(void)
{
  /* add user code begin HardFault_IRQ 0 */

  /* add user code end HardFault_IRQ 0 */
  /* go to infinite loop when hard fault exception occurs */
  while (1)
  {
    /* add user code begin W1_HardFault_IRQ 0 */

    /* add user code end W1_HardFault_IRQ 0 */
  }
}


/**
  * @brief  this function handles memory manage exception.
  * @param  none
  * @retval none
  */
void MemManage_Handler(void)
{
  /* add user code begin MemoryManagement_IRQ 0 */

  /* add user code end MemoryManagement_IRQ 0 */
  /* go to infinite loop when memory manage exception occurs */
  while (1)
  {
    /* add user code begin W1_MemoryManagement_IRQ 0 */

    /* add user code end W1_MemoryManagement_IRQ 0 */
  }
}

/**
  * @brief  this function handles bus fault exception.
  * @param  none
  * @retval none
  */
void BusFault_Handler(void)
{
  /* add user code begin BusFault_IRQ 0 */

  /* add user code end BusFault_IRQ 0 */
  /* go to infinite loop when bus fault exception occurs */
  while (1)
  {
    /* add user code begin W1_BusFault_IRQ 0 */

    /* add user code end W1_BusFault_IRQ 0 */
  }
}

/**
  * @brief  this function handles usage fault exception.
  * @param  none
  * @retval none
  */
void UsageFault_Handler(void)
{
  /* add user code begin UsageFault_IRQ 0 */

  /* add user code end UsageFault_IRQ 0 */
  /* go to infinite loop when usage fault exception occurs */
  while (1)
  {
    /* add user code begin W1_UsageFault_IRQ 0 */

    /* add user code end W1_UsageFault_IRQ 0 */
  }
}

/**
  * @brief  this function handles debug monitor exception.
  * @param  none
  * @retval none
  */
void DebugMon_Handler(void)
{
  /* add user code begin DebugMonitor_IRQ 0 */

  /* add user code end DebugMonitor_IRQ 0 */
  /* add user code begin DebugMonitor_IRQ 1 */

  /* add user code end DebugMonitor_IRQ 1 */
}

extern void xPortSysTickHandler(void);

/**
  * @brief  this function handles systick handler.
  * @param  none
  * @retval none
  */
void SysTick_Handler(void)
{
  /* add user code begin SysTick_IRQ 0 */

  /* add user code end SysTick_IRQ 0 */

#if (INCLUDE_xTaskGetSchedulerState == 1 )
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
  {
#endif /* INCLUDE_xTaskGetSchedulerState */
  xPortSysTickHandler();
#if (INCLUDE_xTaskGetSchedulerState == 1 )
  }
#endif /* INCLUDE_xTaskGetSchedulerState */

  /* add user code begin SysTick_IRQ 1 */

  /* add user code end SysTick_IRQ 1 */
}

/**
  * @brief  this function handles EXINT Line 2 handler.
  * @param  none
  * @retval none
  */
void EXINT2_IRQHandler(void)
{
  /* add user code begin EXINT2_IRQ 0 */

  /* add user code end EXINT2_IRQ 0 */

  if(exint_interrupt_flag_get(EXINT_LINE_2) != RESET)
  {
    /* add user code begin EXINT_LINE_2 */
	  SubFrameIndex=0;
    /* clear flag */
    exint_flag_clear(EXINT_LINE_2);
    /* add user code end EXINT_LINE_2 */ 
  }

  /* add user code begin EXINT2_IRQ 1 */

  /* add user code end EXINT2_IRQ 1 */
}

/**
  * @brief  this function handles EXINT Line 4 handler.
  * @param  none
  * @retval none
  */
void EXINT4_IRQHandler(void)
{
  /* add user code begin EXINT4_IRQ 0 */

  /* add user code end EXINT4_IRQ 0 */

  if(exint_interrupt_flag_get(EXINT_LINE_4) != RESET)
  {
    /* add user code begin EXINT_LINE_4 */
    /* clear flag */
    exint_flag_clear(EXINT_LINE_4);
    adc_dma_restart();
    /* add user code end EXINT_LINE_4 */ 
  }

  /* add user code begin EXINT4_IRQ 1 */

  /* add user code end EXINT4_IRQ 1 */
}

/**
  * @brief  this function handles DMA1 Channel 1 handler.
  * @param  none
  * @retval none
  */
void DMA1_Channel1_IRQHandler(void)
{
  /* add user code begin DMA1_Channel1_IRQ 0 */

  /* add user code end DMA1_Channel1_IRQ 0 */

  if(dma_interrupt_flag_get(DMA1_HDT1_FLAG) != RESET)
  {   
    /* add user code begin DMA1_HDT1_FLAG */
    /* handle half data transfer and clear flag */
    dma_flag_clear(DMA1_HDT1_FLAG);

    if(ADC_DATA0_Ready)
    {
    	if(CommEvent)
		{
			BaseType_t xHigherPriorityTaskWoken, xResult;
			xHigherPriorityTaskWoken = pdFALSE;
			xResult = xEventGroupSetBitsFromISR(CommEvent, EV_ADC_DATA0_RDY, &xHigherPriorityTaskWoken );

			/* Was the message posted successfully? */
			if( xResult != pdFAIL )
			{
				portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
			}
		}
    	ADC_DATA0_Ready=0;
    }else
    {
    	ADC_DATA0_Ready=1;
    }
//    if(ADC_Capture_Ready1==0)
//	{
//		//memcpy(&ADC_Capture[ADC_Capture_Index1*2048],&adc1_buffer[0],2048);
////		split_copy_ldm_func(&adc1_buffer[0],&ADC_Capture[ADC_Capture_Index1*1280],&ADC_Capture[ADC_Capture_Index1*1280+20480]);
//    	split_copy_ldm_func(&adc1_buffer[0],&ADC_RAW[0][0],&ADC_RAW[1][0]);
////    	ADC_Capture_Index1++;
////    	if(ADC_Capture_Index1==16)
////		{
////    		ADC_Capture_Ready1=1;
////			ADC_Capture_Index1=0;
////		}
//	}
    /* add user code end DMA1_HDT1_FLAG */
  }

  if(dma_interrupt_flag_get(DMA1_FDT1_FLAG) != RESET)
  {   
    /* add user code begin DMA1_FDT1_FLAG */
    /* handle full data transfer and clear flag */
    dma_flag_clear(DMA1_FDT1_FLAG);
    if(ADC_DATA1_Ready)
    {
    	if(CommEvent)
		{
			BaseType_t xHigherPriorityTaskWoken, xResult;
			xHigherPriorityTaskWoken = pdFALSE;
			xResult = xEventGroupSetBitsFromISR(CommEvent, EV_ADC_DATA1_RDY, &xHigherPriorityTaskWoken );

			/* Was the message posted successfully? */
			if( xResult != pdFAIL )
			{
				portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
			}
		}
    	ADC_DATA1_Ready=0;
    }else
    {
    	ADC_DATA1_Ready=1;
    }
//    if(ADC_Capture_Ready1==0)
//    {
////    	memcpy(&ADC_Capture[ADC_Capture_Index1*2048],&adc1_buffer[2048/2],2048);
////    	split_copy_ldm_func(&adc1_buffer[1280],&ADC_Capture[ADC_Capture_Index1*1280],&ADC_Capture[ADC_Capture_Index1*1280+20480]);
//    	split_copy_ldm_func(&adc1_buffer[1280],&ADC_RAW[0][0],&ADC_RAW[1][0]);
//    	ADC_Capture_Index1++;
//    	if(ADC_Capture_Index1==16)
//		{
//    		ADC_Capture_Ready1=1;
//    		ADC_Capture_Index1=0;
//		}
//    }
    /* add user code end DMA1_FDT1_FLAG */
  }

  if(dma_interrupt_flag_get(DMA1_DTERR1_FLAG) != RESET)
  {   
    /* add user code begin DMA1_DTERR1_FLAG */
    /* handle error transfer and clear flag */
    dma_flag_clear(DMA1_DTERR1_FLAG);
    /* add user code end DMA1_DTERR1_FLAG */ 
  }

  /* add user code begin DMA1_Channel1_IRQ 1 */

  /* add user code end DMA1_Channel1_IRQ 1 */
}

/**
  * @brief  this function handles DMA1 Channel 2 handler.
  * @param  none
  * @retval none
  */
void DMA1_Channel2_IRQHandler(void)
{
  /* add user code begin DMA1_Channel2_IRQ 0 */

  /* add user code end DMA1_Channel2_IRQ 0 */


  if(dma_interrupt_flag_get(DMA1_HDT2_FLAG) != RESET)
  {   
    /* add user code begin DMA1_HDT2_FLAG */
    /* handle half data transfer and clear flag */
    dma_flag_clear(DMA1_HDT2_FLAG);
    if(ADC_DATA0_Ready)
    {
    	if(CommEvent)
		{
			BaseType_t xHigherPriorityTaskWoken, xResult;
			xHigherPriorityTaskWoken = pdFALSE;
			xResult = xEventGroupSetBitsFromISR(CommEvent, EV_ADC_DATA0_RDY, &xHigherPriorityTaskWoken );

			/* Was the message posted successfully? */
			if( xResult != pdFAIL )
			{
				portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
			}
		}
    	ADC_DATA0_Ready=0;
    }else
    {
    	ADC_DATA0_Ready=1;
    }
//    if(ADC_Capture_Ready2==0)
//	{
////		memcpy(&ADC_Capture[ADC_Capture_Index2*2048+40960],&adc2_buffer[0],2048);
////		split_copy_ldm_func(&adc2_buffer[0],&ADC_Capture[ADC_Capture_Index2*1280+40960],&ADC_Capture[ADC_Capture_Index2*1280+20480+40960]);
//    	split_copy_ldm_func(&adc2_buffer[0],&ADC_RAW[2][0],&ADC_RAW[3][0]);
//		ADC_Capture_Index2++;
//		if(ADC_Capture_Index2==16)
//		{
//			ADC_Capture_Ready2=1;
//			ADC_Capture_Index2=0;
//		}
//	}
    /* add user code end DMA1_HDT2_FLAG */
  }

  if(dma_interrupt_flag_get(DMA1_FDT2_FLAG) != RESET)
  {   
    /* add user code begin DMA1_FDT2_FLAG */
    /* handle full data transfer and clear flag */
    dma_flag_clear(DMA1_FDT2_FLAG);
    if(ADC_DATA1_Ready)
    {
    	if(CommEvent)
		{
			BaseType_t xHigherPriorityTaskWoken, xResult;
			xHigherPriorityTaskWoken = pdFALSE;
			xResult = xEventGroupSetBitsFromISR(CommEvent, EV_ADC_DATA1_RDY, &xHigherPriorityTaskWoken );

			/* Was the message posted successfully? */
			if( xResult != pdFAIL )
			{
				portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
			}
		}
    	ADC_DATA1_Ready=0;
    }else
    {
    	ADC_DATA1_Ready=1;
    }
//    if(ADC_Capture_Ready2==0)
//	{
////		memcpy(&ADC_Capture[ADC_Capture_Index2*2048+40960],&adc2_buffer[2048/2],2048);
////		split_copy_ldm_func(&adc2_buffer[1280],&ADC_Capture[ADC_Capture_Index2*1280+40960],&ADC_Capture[ADC_Capture_Index2*1280+20480+40960]);
//		split_copy_ldm_func(&adc2_buffer[1280],&ADC_RAW[2][0],&ADC_RAW[3][0]);
//		ADC_Capture_Index2++;
//		if(ADC_Capture_Index2==16)
//		{
//			ADC_Capture_Ready2=1;
//			ADC_Capture_Index2=0;
//		}
//	}
    /* add user code end DMA1_FDT2_FLAG */
  }
  if(dma_interrupt_flag_get(DMA1_DTERR2_FLAG) != RESET)
  {   
    /* add user code begin DMA1_DTERR2_FLAG */
    /* handle error transfer and clear flag */
    dma_flag_clear(DMA1_DTERR2_FLAG);
    /* add user code end DMA1_DTERR2_FLAG */ 
  }

  /* add user code begin DMA1_Channel2_IRQ 1 */

  /* add user code end DMA1_Channel2_IRQ 1 */
}

/**
  * @brief  this function handles ADC1 2 handler.
  * @param  none
  * @retval none
  */
void ADC1_2_IRQHandler(void)
{
  /* add user code begin ADC1_2_IRQ 0 */

  /* add user code end ADC1_2_IRQ 0 */

  if(adc_interrupt_flag_get(ADC1, ADC_OCCO_FLAG) != RESET)
  {
    /* add user code begin ADC1_ADC_OCCO_FLAG */
    /* clear flag */
    adc_flag_clear(ADC1, ADC_OCCO_FLAG);
    ADC_Overflow_Count1++;
    /* add user code end ADC1_ADC_OCCO_FLAG */ 
  }

  if(adc_interrupt_flag_get(ADC2, ADC_OCCO_FLAG) != RESET)
  {
    /* add user code begin ADC2_ADC_OCCO_FLAG */
    /* clear flag */
    adc_flag_clear(ADC2, ADC_OCCO_FLAG);
    ADC_Overflow_Count2++;
    /* add user code end ADC2_ADC_OCCO_FLAG */ 
  }

  /* add user code begin ADC1_2_IRQ 1 */

  /* add user code end ADC1_2_IRQ 1 */
}

/**
  * @brief  this function handles SPI1 handler.
  * @param  none
  * @retval none
  */
void SPI1_IRQHandler(void)
{
  /* add user code begin SPI1_IRQ 0 */

  /* add user code end SPI1_IRQ 0 */

  /* add user code begin SPI1_IRQ 1 */

  /* add user code end SPI1_IRQ 1 */
}

/**
  * @brief  this function handles USART1 handler.
  * @param  none
  * @retval none
  */
void USART1_IRQHandler(void)
{
  /* add user code begin USART1_IRQ 0 */

  /* add user code end USART1_IRQ 0 */

  /* add user code begin USART1_IRQ 1 */

  /* add user code end USART1_IRQ 1 */
}

/**
  * @brief  this function handles TMR6 & DAC handler.
  * @param  none
  * @retval none
  */
void TMR6_DAC_GLOBAL_IRQHandler(void)
{
  /* add user code begin TMR6_DAC_GLOBAL_IRQ 0 */

  /* add user code end TMR6_DAC_GLOBAL_IRQ 0 */

  wk_timebase_handler();

  /* add user code begin TMR6_DAC_GLOBAL_IRQ 1 */

  /* add user code end TMR6_DAC_GLOBAL_IRQ 1 */
}

/**
  * @brief  this function handles DMA2 Channel 1 handler.
  * @param  none
  * @retval none
  */
void DMA2_Channel1_IRQHandler(void)
{
  /* add user code begin DMA2_Channel1_IRQ 0 */

  /* add user code end DMA2_Channel1_IRQ 0 */

  if(dma_interrupt_flag_get(DMA2_FDT1_FLAG) != RESET)
  {   
    /* add user code begin DMA2_FDT1_FLAG */
    /* handle full data transfer and clear flag */
    dma_flag_clear(DMA2_FDT1_FLAG);
    if(CommEvent)
    {
    	BaseType_t xHigherPriorityTaskWoken, xResult;

    		/* xHigherPriorityTaskWoken must be initialised to pdFALSE. */
    	xHigherPriorityTaskWoken = pdFALSE;

    	xResult = xEventGroupSetBitsFromISR(CommEvent, EV_SPI_TX_DONE, &xHigherPriorityTaskWoken );

    	/* Was the message posted successfully? */
    	if( xResult != pdFAIL )
    	{
    		/* If xHigherPriorityTaskWoken is now set to pdTRUE then a context
    		   switch should be requested. The macro used is port specific and will
    		   be either portYIELD_FROM_ISR() or portEND_SWITCHING_ISR() - refer to
    		   the documentation page for the port being used. */
    		portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
    	}
    }
    /* add user code end DMA2_FDT1_FLAG */ 
  }

  if(dma_interrupt_flag_get(DMA2_DTERR1_FLAG) != RESET)
  {   
    /* add user code begin DMA2_DTERR1_FLAG */
    /* handle error transfer and clear flag */
    dma_flag_clear(DMA2_DTERR1_FLAG);
    /* add user code end DMA2_DTERR1_FLAG */ 
  }

  /* add user code begin DMA2_Channel1_IRQ 1 */

  /* add user code end DMA2_Channel1_IRQ 1 */
}

/**
  * @brief  this function handles DMA2 Channel 2 handler.
  * @param  none
  * @retval none
  */
void DMA2_Channel2_IRQHandler(void)
{
  /* add user code begin DMA2_Channel2_IRQ 0 */

  /* add user code end DMA2_Channel2_IRQ 0 */

  if(dma_interrupt_flag_get(DMA2_FDT2_FLAG) != RESET)
  {   
    /* add user code begin DMA2_FDT2_FLAG */
    /* handle full data transfer and clear flag */
    dma_flag_clear(DMA2_FDT2_FLAG);
    if(CommEvent)
    {
		BaseType_t xHigherPriorityTaskWoken, xResult;

			/* xHigherPriorityTaskWoken must be initialised to pdFALSE. */
		xHigherPriorityTaskWoken = pdFALSE;

		xResult = xEventGroupSetBitsFromISR(CommEvent, EV_SPI_RX_DONE, &xHigherPriorityTaskWoken );

		/* Was the message posted successfully? */
		if( xResult != pdFAIL )
		{
			/* If xHigherPriorityTaskWoken is now set to pdTRUE then a context
			   switch should be requested. The macro used is port specific and will
			   be either portYIELD_FROM_ISR() or portEND_SWITCHING_ISR() - refer to
			   the documentation page for the port being used. */
			portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
		}
    }
    /* add user code end DMA2_FDT2_FLAG */ 
  }

  if(dma_interrupt_flag_get(DMA2_DTERR2_FLAG) != RESET)
  {   
    /* add user code begin DMA2_DTERR2_FLAG */
    /* handle error transfer and clear flag */
    dma_flag_clear(DMA2_DTERR2_FLAG);
    /* add user code end DMA2_DTERR2_FLAG */ 
  }

  /* add user code begin DMA2_Channel2_IRQ 1 */

  /* add user code end DMA2_Channel2_IRQ 1 */
}

/**
  * @brief  this function handles DMA2 Channel 3 handler.
  * @param  none
  * @retval none
  */
void DMA2_Channel3_IRQHandler(void)
{
  /* add user code begin DMA2_Channel3_IRQ 0 */

  /* add user code end DMA2_Channel3_IRQ 0 */

  if(dma_interrupt_flag_get(DMA2_FDT3_FLAG) != RESET)
  {   
    /* add user code begin DMA2_FDT3_FLAG */
    /* handle full data transfer and clear flag */
    dma_flag_clear(DMA2_FDT3_FLAG);
    /* add user code end DMA2_FDT3_FLAG */ 
  }

  if(dma_interrupt_flag_get(DMA2_HDT3_FLAG) != RESET)
  {   
    /* add user code begin DMA2_HDT3_FLAG */
    /* handle half data transfer and clear flag */
    dma_flag_clear(DMA2_HDT3_FLAG);
    /* add user code end DMA2_HDT3_FLAG */ 
  }

  if(dma_interrupt_flag_get(DMA2_DTERR3_FLAG) != RESET)
  {   
    /* add user code begin DMA2_DTERR3_FLAG */
    /* handle error transfer and clear flag */
    dma_flag_clear(DMA2_DTERR3_FLAG);
    /* add user code end DMA2_DTERR3_FLAG */ 
  }

  /* add user code begin DMA2_Channel3_IRQ 1 */

  /* add user code end DMA2_Channel3_IRQ 1 */
}

/**
  * @brief  this function handles DMA2 Channel 4 handler.
  * @param  none
  * @retval none
  */
void DMA2_Channel4_IRQHandler(void)
{
  /* add user code begin DMA2_Channel4_IRQ 0 */

  /* add user code end DMA2_Channel4_IRQ 0 */

  if(dma_interrupt_flag_get(DMA2_FDT4_FLAG) != RESET)
  {   
    /* add user code begin DMA2_FDT4_FLAG */
    /* handle full data transfer and clear flag */
    dma_flag_clear(DMA2_FDT4_FLAG);
    /* add user code end DMA2_FDT4_FLAG */ 
  }

  if(dma_interrupt_flag_get(DMA2_HDT4_FLAG) != RESET)
  {   
    /* add user code begin DMA2_HDT4_FLAG */
    /* handle half data transfer and clear flag */
    dma_flag_clear(DMA2_HDT4_FLAG);
    /* add user code end DMA2_HDT4_FLAG */ 
  }

  if(dma_interrupt_flag_get(DMA2_DTERR4_FLAG) != RESET)
  {   
    /* add user code begin DMA2_DTERR4_FLAG */
    /* handle error transfer and clear flag */
    dma_flag_clear(DMA2_DTERR4_FLAG);
    /* add user code end DMA2_DTERR4_FLAG */ 
  }

  /* add user code begin DMA2_Channel4_IRQ 1 */

  /* add user code end DMA2_Channel4_IRQ 1 */
}

/* add user code begin 1 */

/* add user code end 1 */
