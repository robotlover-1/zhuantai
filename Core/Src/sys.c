#include "sys.h"

void Stm32_Clock_Init(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* 若系统时钟当前来自 PLL(如经 Bootloader 跳转启动时, Bootloader 已用 HSI 开好 PLL),
     * HAL_RCC_OscConfig 对"PLL 正被用作系统时钟且配置不同"会直接返回 HAL_ERROR
     * (见 stm32f4xx_hal_rcc.c PLL Configuration 分支), 下面就会死等 while(1)。
     * 这里先切回 HSI 并关闭 PLL, 把时钟树恢复成接近复位默认状态, 冷启动/IAP 跳转都能走通。 */
    if ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL)
    {
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_HSI;  /* SYSCLK 切到 HSI */
        while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI) { }
        RCC->CR &= ~RCC_CR_PLLON;                                  /* 关闭 PLL */
        while (RCC->CR & RCC_CR_PLLRDY) { }
    }

    /* 用内部 HSI 做 PLL 源: HSI=16MHz, PLLM=16 → VCO输入1MHz → PLLN=336
     * → VCO 336MHz → /2 = 168MHz。与 bootloader / 平式固件保持一致,
     * 不依赖外部 HSE 晶振(该晶振存在冷启动起振/频率偏差问题), 冷启动可靠。
     * APB1 = 168/4 = 42MHz, UART 波特率不变。 */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM = 16;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        while (1)
        {
        }
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                  RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
    {
        while (1)
        {
        }
    }
}

#ifdef  USE_FULL_ASSERT

void assert_failed(uint8_t* file, uint32_t line)
{
    while (1)
    {
    }
}

#endif

void WFI_SET(void)
{
    __ASM volatile("wfi");
}

void INTX_DISABLE(void)
{
    __ASM volatile("cpsid i");
}

void INTX_ENABLE(void)
{
    __ASM volatile("cpsie i");
}

__asm void MSR_MSP(u32 addr)
{
    MSR MSP, r0
    BX r14
}
