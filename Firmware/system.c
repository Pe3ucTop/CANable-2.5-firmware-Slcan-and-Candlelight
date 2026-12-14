/*
    The MIT License
    Copyright (c) 2025 ElmueSoft / Nakanishi Kiyomaro / Normadotcom
    https://netcult.ch/elmue/CANable Firmware Update
*/

#include "settings.h"
#include "system.h"
#include "can.h"
#include "led.h"
#include "control.h"

// Linker symbol points to end of firmware (.text section)
extern uint32_t _etext;

uint32_t          canfd_clock;

// Timestamp timers (see system_init_timestamp()):
//   TIM2 = 32 bit master,  TIM3 = low 16 bit of the chain, TIM4 = high 16 bit of the chain
static volatile bool     chain_ok       = false; // TIM3 -> TIM4 chain verified by the self test in system_init_timestamp()
static volatile bool     trigger_start  = true;  // TIM3 is started by the TRGO of TIM2 (otherwise by software)
static volatile uint32_t sof_seq        = 0;     // sequence counter (odd while the SOF values are being written)
static volatile uint32_t sof_time       = 0;     // TIM2 latched at the last USB SOF
static volatile uint16_t sof_frame      = 0;     // USB frame number (11 bit) of the last SOF

// private functions
bool system_init_timestamp();
bool system_pin_to_gpio(ePinID e_Pin, GPIO_TypeDef** pgpio_port, uint16_t* pgpio_pin);
bool system_is_pin_reserved(GPIO_TypeDef* gpio_port, uint16_t gpio_pin);

// See "STM32G4/G0 Series - Clock Generation.png" in subfolder "Documentation"
bool system_init(void)
{
    if (HAL_Init() != HAL_OK)
      return false;
   
    // ------------------------------------------
    
    // Bugfix: This was missing in the legacy firmware.
    // If the PWR clock is not enabled, HAL_PWREx_ControlVoltageScaling() has no effect.
    __HAL_RCC_PWR_CLK_ENABLE();    

    // Enable the highest voltage of the internal core voltage regulator.
    // This is indispensable to run the highest clock frequency that the processor supports.
    // Otherwise the processor may crash when configuring the PLL below.
    // Scale 2       = 1.00 Volt for power saving mode at low clock frequency
    // Scale 1       = 1.20 Volt for normal operation
    // Scale 1 Boost = 1.28 Volt for clock >= 150 MHz (only STM32G4xx serie)
    HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLT_HIGHEST);

    // ------------------------------------------

    // This is not required for the G4xx serie, but indispensable for using SYSCFG in HAL_PCD_IRQHandler() in the G0xx serie!
	__HAL_RCC_SYSCFG_CLK_ENABLE();

    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    uint32_t latency;   
    
    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI48; // 48 MHz RC oscillator is always needed as USB clock
    RCC_OscInitStruct.HSI48State          = RCC_HSI48_ON;             // enable HSI (High Speed Internal) 48 MHz RC oscillator
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;

    // HSE_VALUE = QUARTZ_FREQU is assigned from QUARTZ_FREQU in the makefiles
#if HSE_VALUE == 0 // No quartz crystal present on the board
    RCC_OscInitStruct.OscillatorType     |= RCC_OSCILLATORTYPE_HSI; // 16 MHz RC oscillator used as input for PLL if no quartz present
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;             // enable HSI (High Speed Internal) 16 MHz RC oscillator
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;      // use internal RC oscillator to feed the PLL
#else // quartz crystal is present
    RCC_OscInitStruct.OscillatorType     |= RCC_OSCILLATORTYPE_HSE; // quartz oscillator used as input for PLL
    RCC_OscInitStruct.HSEState            = RCC_HSE_ON;             // enable HSE (High Speed External) quartz oscillator
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;      // use quartz oscillator to feed the PLL
#endif

#if defined(STM32G4xx) 

    // Configure VCO frequency = 320 MHz (max 344 MHz)
    // HSE_VALUE = QUARTZ_FREQU is assigned from QUARTZ_FREQU in the makefiles
    #if HSE_VALUE == 0 || HSE_VALUE == 16000000     // HSE_VALUE = 0 -> The board has no quartz -> use internal RC oscillator
        RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1; // divide 16 MHz RC oscillator or quartz clock / 1 --> 16 MHz
        RCC_OscInitStruct.PLL.PLLN = 20;            // multiply 16 MHz x 20 --> VCO frequency = 320 MHz
    #elif HSE_VALUE == 8000000  // 8 MHz quartz
        RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1; // divide 8 MHz quartz clock / 1 --> 8 MHz
        RCC_OscInitStruct.PLL.PLLN = 40;            // multiply 8 MHz x 40 --> VCO frequency = 320 MHz
    #elif HSE_VALUE == 25000000 // 25 MHz quartz (Jhoinrch board)
        RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV5; // divide 25 MHz quartz clock / 5 --> 5 MHz
        RCC_OscInitStruct.PLL.PLLN = 64;            // multiply 5 MHz x 64 --> VCO frequency = 320 MHz
    #else
        #error "Quartz frequency not implemented"
    #endif

    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2; // PLL output P = VCO / 2 = 160 MHz (for ADC)    (max 170 MHz)
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2; // PLL output Q = VCO / 2 = 160 MHz (for FDCAN)  (max 170 MHz)
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2; // PLL output R = VCO / 2 = 160 MHz (for SYSCLK) (max 170 MHz)
    
    // ------------------------------------------
    
    // See "STM32G4 Series - Clock Generation.png" in subfolder "Documentation"
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK; // set SYSCLK = PLL R   = 160 MHz
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;         // set HCLK   = SYSCLK  = 160 MHz (AHB  = Advanced High-performance Bus) (max 170 MHz)
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;           // set PCLK1  = HCLK /2 =  80 MHz (APB1 = Advanced Peripheral Bus 1)     (max 170 MHz)
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;           // set PCLK2  = HCLK /2 =  80 MHz (APB2 = Advanced Peripheral Bus 2)     (max 170 MHz)
    latency = FLASH_LATENCY_8;                                  // 8 Wait states if HCLK at 160 MHz   

#elif defined(STM32G0xx) 

    // Configure VCO frequency = 240 MHz (max 344 MHz)
    // ATTENTION: This processor must not run at the maximum allowed frequency of 64 MHz. 
    // A clock of 64 MHz would not allow to generate a CAN FD baurate of 5 Mbaud.
    
    // HSE_VALUE = QUARTZ_FREQU is assigned in the makefiles
    #if HSE_VALUE == 0 || HSE_VALUE == 16000000     // HSE_VALUE = 0 -> The board has no quartz -> use internal RC oscillator
        RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1; // divide 16 MHz RC oscillator or quartz clock / 1 --> 16 MHz
        RCC_OscInitStruct.PLL.PLLN = 15;            // multiply 16 MHz x 15 --> VCO frequency = 240 MHz
    #elif HSE_VALUE == 8000000  // 8 MHz quartz
        RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1; // divide 8 MHz quartz clock / 1 --> 8 MHz
        RCC_OscInitStruct.PLL.PLLN = 30;            // multiply 8 MHz x 30 --> VCO frequency = 240 MHz
    #else
        #error "Quartz frequency not implemented"
    #endif

    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4; // PLL output P = VCO / 4 = 60 MHz (for ADC)    (max 122 MHz)
    RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4; // PLL output Q = VCO / 4 = 60 MHz (for FDCAN)  (max 128 MHz)
    RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV4; // PLL output R = VCO / 4 = 60 MHz (for SYSCLK) (max  64 MHz)
    
    // ------------------------------------------

    // Set maximum allowed frequency 60 MHz for SYSCLK, HCLK, PCLK, AHB and APB
    // See "STM32G0 Series - Clock Generation.png" in subfolder "Documentation"
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK; // set SYSCLK = PLL R  = 60 MHz
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;         // set HCLK   = SYSCLK = 60 MHz (AHB = Advanced High-performance Bus) (max 64 MHz)
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;           // set PCLK   = HCLK   = 60 MHz (APB = Advanced Peripheral Bus)       (max 64 MHz)
    // PCLK2 and APB2 do not exist on this processor.
    latency = FLASH_LATENCY_2;                                  // 2 Wait states if HCLK at 60 MHz

#else
    #error "MCU_SERIE not implemented"
#endif

    if (HAL_RCC_OscConfig  (&RCC_OscInitStruct)          != HAL_OK ||
        HAL_RCC_ClockConfig(&RCC_ClkInitStruct, latency) != HAL_OK)
        return false;

    // --------------------------------------------

    // Initialize the USB and FDCAN clocks
    RCC_PeriphCLKInitTypeDef RCC_PeriphClkInit = {0};
    RCC_PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB | RCC_PERIPHCLK_FDCAN;
    // FDCAN uses PLL output Q (see settings above)
    RCC_PeriphClkInit.FdcanClockSelection  = RCC_FDCANCLKSOURCE_PLL;
    // The USB subsystem uses the internal 48 MHz oscillator which is synchronized to the USB SOF packets.
    RCC_PeriphClkInit.UsbClockSelection    = RCC_USBCLKSOURCE_HSI48;

    if (HAL_RCCEx_PeriphCLKConfig(&RCC_PeriphClkInit) != HAL_OK)
        return false;

    // --------------------------------------------

    // Clock Recovery System (CRS) calibrates the internal HSI48 oscillator so it stays accurate enough for USB.
    // The USB SOF (Start-Of-Frame) packets, which arrive every 1 ms, are used for synchronization.
    RCC_CRSInitTypeDef CRS_Init = {0};
    CRS_Init.Prescaler   = RCC_CRS_SYNC_DIV1;
    CRS_Init.Source      = RCC_CRS_SYNC_SOURCE_USB;
    CRS_Init.Polarity    = RCC_CRS_SYNC_POLARITY_RISING;
    CRS_Init.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000); // 48000 clock cycles in 1 ms
    CRS_Init.ErrorLimitValue       = 34;  // tolerance window for frequency error
    CRS_Init.HSI48CalibrationValue = 32;  // initial trim value for the HSI48 oscillator

    HAL_RCCEx_CRSConfig(&CRS_Init);

    // --------------------------------------------
    
    // Provide GPIO ports with clock, must be executed before calling HAL_GPIO_Init()
    // system_set_pin_status() may use any pin -> enable clock for all ports
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
#if defined(GPIOG)
    __HAL_RCC_GPIOG_CLK_ENABLE();
#endif    

    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

    canfd_clock = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN); // 160 or 60 MHz

    if (!system_init_timestamp())
        return false;

    // ignore errors
    system_set_option_bytes(OPT_BOR_Level4);
    return true;
}

// --------------------------------------------

// ---------------------------------------------------------------------------------------------------
// Timestamp timers: TIM2 || (TIM3 -> TIM4), all at 1 MHz (1 us), clocked by PCLK1 (see below)
//
//   TIM2 (32 bit)  free running, MASTER with TRGO = Enable. Used for system_get_timestamp() and the USB SOF latch.
//   TIM3 (16 bit)  low 16 bit. SLAVE of TIM2 in trigger mode (starts together with TIM2). TRGO = Update (= overflow).
//                  This is the external timestamp counter of FDCAN (FDCAN_TIMESTAMP_EXTERNAL in can.c).
//   TIM4 (16 bit)  high 16 bit. SLAVE of TIM3 in external clock mode 1: counts the overflows of TIM3.
//
//   TIM2->CNT == (TIM4->CNT << 16) | TIM3->CNT   (except for a few timer clocks right after each tick, see TIMER_CHAIN.md)
//
// There is no interrupt. TIM2, TIM3, TIM4 must have the same PSC and are always (re)started by timestamps_restart().
//
// STM32G431/G473: PCLK1 = 160 MHz / (APB1CLKDivider == 2) = 80 MHz
//     But there is a special rule that these timers run at 2 x PCLK1 if APB1CLKDivider == 2
//     Timer Clock = PCLK1 x 2 = 160 MHz = SystemCoreClock
// STM32G0B1: PCLK1 = 60 MHz / (APB1CLKDivider == 1) = 60 MHz
//     Timer Clock = PCLK1 x 1 = 60 MHz = SystemCoreClock
//
// Internal trigger inputs (TIMx_SMCR.TS): The same values are used for STM32G4 and STM32G0B1.
//   TIM3 takes TIM2 as trigger = ITR1.   TIM4 takes TIM3 as trigger = ITR2.
//   STM32G4 : ITRx numbering of RM0440 (ITR0=TIM1, ITR1=TIM2, ITR2=TIM3, ITR3=TIM4, ...)
//   STM32G0 : to be verified in RM0444 "TIMx internal trigger connection" (checked by the self test).
#define TS_TIM3_FROM_TIM2   (TIM_SMCR_TS_0)                    // ITR1
#define TS_TIM4_FROM_TIM3   (TIM_SMCR_TS_1)                    // ITR2
#define SMS_TRIGGER_MODE    (TIM_SMCR_SMS_1 | TIM_SMCR_SMS_2)  // 0b0110: the trigger starts the counter (CEN)
#define SMS_EXT_CLOCK_1     (TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1 | TIM_SMCR_SMS_2) // 0b0111: rising edges of the trigger clock the counter

// Stop all three timers, set all counters AND prescaler counters to the same state and restart them synchronously.
// preload is the 32 bit start value (0 for normal operation, 0xFFFF for the self test).
// The caller must disable interrupts if other contexts read the time.
static void timestamps_restart(uint32_t preload)
{
    uint32_t psc = (SystemCoreClock / 1000000) - 1; // 1 MHz tick

    TIM2->CR1 = 0; TIM3->CR1 = 0; TIM4->CR1 = 0; // stop (also clears CEN that was set by the trigger in TIM3)
    TIM2->SMCR = 0; TIM3->SMCR = 0; TIM4->SMCR = 0; // TIM4 must not see the update pulse that TIM3 generates below

    TIM2->CR2 = TIM_CR2_MMS_0; // TRGO = Enable (CEN)
    TIM3->CR2 = TIM_CR2_MMS_1; // TRGO = Update (overflow)
    TIM4->CR2 = 0;

    TIM2->PSC = psc; TIM3->PSC = psc; TIM4->PSC = 0; // TIM4 counts 1 per TIM3 overflow
    TIM2->ARR = 0xFFFFFFFF; TIM3->ARR = 0xFFFF; TIM4->ARR = 0xFFFF; // ARR preload is disabled (CR1 = 0)

    // Update event: loads PSC and clears the prescaler counter and CNT
    TIM2->EGR = TIM_EGR_UG; TIM3->EGR = TIM_EGR_UG; TIM4->EGR = TIM_EGR_UG;
    TIM2->CNT = preload; TIM3->CNT = preload & 0xFFFF; TIM4->CNT = preload >> 16;
    TIM2->SR = 0; TIM3->SR = 0; TIM4->SR = 0;

    // The chain timer is enabled first. It waits for the overflow of TIM3.
    TIM4->SMCR = TS_TIM4_FROM_TIM3;
    TIM4->SMCR = TS_TIM4_FROM_TIM3 | SMS_EXT_CLOCK_1;
    TIM4->SR   = 0;
    TIM4->CR1  = TIM_CR1_CEN;

    if (trigger_start)
    {
        TIM3->SMCR = TS_TIM3_FROM_TIM2;
        TIM3->SMCR = TS_TIM3_FROM_TIM2 | SMS_TRIGGER_MODE;
        TIM3->SR   = 0;
    }
    else TIM3->CR1 = TIM_CR1_CEN; // fallback if the trigger does not work (TIM3 starts a few clocks after TIM2)

    TIM2->CR1 = TIM_CR1_CEN; // start TIM2 --> TRGO (Enable) --> starts TIM3
}

// Configure and start TIM2, TIM3, TIM4 and verify that they run in sync.
bool system_init_timestamp()
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    // Self test: Start with 0x0000FFFF. After 1 us TIM3 must overflow and TIM4 must count 1.
    trigger_start = true;
    chain_ok      = false;
    timestamps_restart(0xFFFF);

    for (uint32_t i = 0; i < 200000 && TIM2->CNT < 0x10005; i++) { } // wait ~5 us (the loop is only a timeout)

    if (TIM3->CNT == 0xFFFF) // TIM3 did not start --> wrong ITR for TIM2 -> TIM3
        trigger_start = false;
    else
    {
        uint32_t t2 = TIM2->CNT;
        uint32_t t4 = TIM4->CNT;
        uint32_t t3 = TIM3->CNT;
        int32_t  diff = (int32_t)(t2 - ((t4 << 16) | t3));
        chain_ok = (t4 == 1 && diff >= -1 && diff <= 1);
    }

    timestamps_restart(0); // start at zero
    for (uint32_t i = 0; i < 200000 && TIM3->CNT == 0; i++) { } // wait until running (also checks the software start fallback)
    return true; // On error: chain_ok == false --> system_get_timestamp() and the 32 bit extension use TIM2 only.
}

// Result of the self test in system_init_timestamp() for the debug output (hardware test of the ITR connections)
const char* system_get_timestamp_mode()
{
    if (chain_ok)
        return "Timestamp: TIM3 + TIM4 chain, TIM2 synchronized";
    if (trigger_start)
        return "Timestamp: TIM2 only (chain TIM3 -> TIM4 failed)";
    return "Timestamp: TIM2 only (TIM3 not started by TIM2, chain failed)";
}

// Reset all timestamps to zero. TIM2, TIM3 and TIM4 are restarted synchronously.
void system_reset_timestamps()
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    timestamps_restart(0);

    if (!primask)
        __enable_irq();
}

// Read the chain as high (TIM4) and low (TIM3) 16 bit without interrupts.
// TIM4 counts the TIM3 overflow a few timer clocks AFTER TIM3 has become zero (propagation delay of the trigger).
// While TIM3->CNT == 0 (1 us) TIM4 may therefore not yet be updated -> wait until TIM3 > 0.
// If TIM4 changes while reading, TIM3 has overflowed in between -> read again.
static void system_read_time(uint32_t* hi, uint32_t* lo)
{
    if (!chain_ok) // fallback: TIM2 is a 32 bit counter that is always consistent
    {
        uint32_t t = TIM2->CNT;
        *hi = t >> 16;
        *lo = t & 0xFFFF;
        return;
    }

    uint32_t h, l;
    for (int i = 0; i < 1000; i++) // limit: the loop runs 20 times at most
    {
        h = TIM4->CNT;
        l = TIM3->CNT;
        if (l != 0 && TIM4->CNT == h)
            break;
    }
    *hi = h;
    *lo = l;
}

// Get the current timestamp with 1 us precision as a 32 bit value.
// TIM2 runs at the same 1 MHz as the chain TIM3/TIM4 (and the FDCAN hardware timestamps) --> same time base.
// Used for messages that have no hardware timestamp (errors, bus load, fake echo, GS_ReqGetTimestamp).
uint32_t system_get_timestamp()
{
    return TIM2->CNT;
}

// Converts the 16 bit hardware timestamp from FDCAN (RxTimestamp / TxTimestamp) into a 32 bit timestamp.
// The hardware timestamp was captured in the past (when the packet was received or sent) and is processed later in the main loop.
// A captured value that is GREATER than the current TIM3 value is from the previous 65.536 ms period.
// This works only if the packet is processed less than 65.536 ms after it has been captured.
uint32_t system_extend_timestamp(uint32_t captured_16bit)
{
    uint32_t hi, lo;
    system_read_time(&hi, &lo);

    captured_16bit &= 0xFFFF;
    if (captured_16bit > lo)
        hi --; // TIM3 has wrapped around since the packet was captured

    return (hi << 16) | captured_16bit;
}

// Called from the USB interrupt (interrupts.c) at each Start Of Frame (every 1 ms).
// tim2_cnt = TIM2->CNT read at the beginning of the interrupt, frame = 11 bit USB frame number.
void system_sof_latch(uint32_t tim2_cnt, uint16_t frame)
{
    sof_seq ++;           // odd: update in progress
    __DMB();
    sof_time  = tim2_cnt;
    sof_frame = frame;
    __DMB();
    sof_seq ++;           // even: values valid
}

// Get the TIM2 value and the frame number of the last USB SOF and the current TIM2 value.
// Returns false if no SOF has been received yet.
bool system_get_sof_time(uint32_t* sof_timestamp, uint16_t* frame, uint32_t* now)
{
    uint32_t seq;
    do
    {
        seq = sof_seq;
        __DMB();
        *sof_timestamp = sof_time;
        *frame         = sof_frame;
        __DMB();
    }
    while ((seq & 1) || seq != sof_seq);

    *now = TIM2->CNT;
    return seq != 0;
}

uint32_t system_get_can_clock()
{
    return canfd_clock;
}

// ===================================================================================================

// While TARGET_MCU (from the make file) defines for which MCU serie the code was COMPILED,
// this function returns on which MCU the code is actually RUNNING.
// The user may have uploaded the firmware to the wrong processor which returns SERIE_Invalid.
eMcuSerie system_get_mcu_serie()
{
    eMcuSerie e_Serie = SERIE_Invalid;
    
    // HAL_GetDEVID() reads a 12 bit identifier (DBG_IDCODE) that is unique for each processor family.
    switch (HAL_GetDEVID())
    {
#if defined(STM32G0xx)        
        // Reference Manual RM0444, page 1361
        case 0x456: // STM32G051 + G061
        case 0x460: // STM32G071 + G081
        case 0x466: // STM32G031 + G041
        case 0x467: // STM32G0B1 + G0C1
            e_Serie = SERIE_G0;
            break;

#elif defined(STM32G4xx)
        // Reference Manual RM0440, page 2095
        case 0x468: // STM32G431 + G441
        case 0x469: // STM32G471 + G473 + G474 + G483 + G484
        case 0x479: // STM32G491 + G4A1       
            e_Serie = SERIE_G4;
            break;
#else
    #error "MCU_SERIE not implemented"
#endif
    }
    return e_Serie;
}

// ----------------------------- Option Bytes ----------------------------------

// returns if the requested option is set in the Option Bytes
eOptionStatus system_is_option_enabled(eOptionBytes e_Option)
{
    // Get option bytes
    FLASH_OBProgramInitTypeDef cur_values = {0};
    HAL_FLASHEx_OBGetConfig(&cur_values);

    switch (e_Option)
    {
        case OPT_BOR_Level4:    return ((cur_values.USERConfig & FLASH_OPTR_BOR_LEV_Msk)  == OB_BOR_LEVEL_4)    ? Option_Active : Option_Inactive;
        case OPT_BOOT0_Enable:  return ((cur_values.USERConfig & FLASH_OPTR_nSWBOOT0_Msk) == OB_BOOT0_FROM_PIN) ? Option_Active : Option_Inactive;
        case OPT_BOOT0_Disable: return ((cur_values.USERConfig & FLASH_OPTR_nSWBOOT0_Msk) == OB_BOOT0_FROM_OB)  ? Option_Active : Option_Inactive;
    }

    return Option_Unavailable;
}

// STM32G4xx serie: Set BoR (Brown-Out Reset) level to 4 (2.8 Volt = highet value)
// This means that a reset is generated when power voltage falls below 2.8V.
// This eliminates an issue where poor quality USB hubs that provide low voltage before switching the 5 Volt supply on
// which was causing PoR issues where the microcontroller would enter boot mode incorrectly.
// ----------------
// This function can also define if the pin BOOT0 is ignored.
// In the STM32G4xx serie this pin is STUPIDLY the same as the CAN RX pin which really sucks.
// By only restarting the computer the CANable goes into Bootloader mode.
// Thefore this firmware gives the user the possibility to ignore pin BOOT0.
// ====================================================================================================
// IMPORTANT ## IMPORTANT ## IMPORTANT ## IMPORTANT ## IMPORTANT ## IMPORTANT ## IMPORTANT ## IMPORTANT
// Modifying the option bytes are very critical!
// If you modify this code and introduce a bug you may end up in a frozen firmware that cannot be updated anymore!
// ====================================================================================================
eFeedback system_set_option_bytes(eOptionBytes e_Option)
{
    // It does not make sense to allow the user to disable pin BOOT0 on a board where this is not required (STM32G0B1)
#if ALLOW_DISABLE_BOOT0 == 0
    if (e_Option == OPT_BOOT0_Disable)
        return FBK_UnsupportedFeature;
#endif

    if (can_is_any_open())
        return FBK_AdapterMustBeClosed;

    // IMPORTANT:
    // The user may have uploaded the wrong firmware to the processor.
    // The serie STM32G0xx has totally different bits in the OPTR register than the serie STM32G4xx.
    // It is VERY important not to execute the following code on the wrong processor!
    // Screwing up the Option Bytes may have fatal consquences that can make the adapter unusable.
    // system_get_mcu_serie() gets the REAL processor serie.
    if (system_get_mcu_serie() == SERIE_Invalid) 
        return FBK_UnsupportedFeature;

    switch (system_is_option_enabled(e_Option))
    {
        case Option_Active:      return FBK_Success; // nothing to do, option is already active
        case Option_Inactive:    break;
        case Option_Unavailable: return FBK_UnsupportedFeature;
    }

    // The following bits apply only to the STM32G4xx serie:
    // OPTR bit 26 nSWBOOT0 == 1 --> pin BOOT0 is enabled
    // OPTR bit 26 nSWBOOT0 == 0 --> pin BOOT0 is disabled, bit nBOOT0 defines boot mode
    // OPTR bit 27 nBOOT0   == 1 --> boot into main flash memory
    // OPTR bit 27 nBOOT0   == 0 --> nBOOT1 defines boot mode
    // OPTR bit 23 nBOOT1   == 1 --> boot into bootloader (System)
    // OPTR bit 23 nBOOT1   == 0 --> boot into SRAM1
    // By default the register OPTR has the value 0xFFEFFCXX
    // After disabling the pin BOOT0 it will have 0xFBEFFCXX
    FLASH_OBProgramInitTypeDef prog_values = {0};
    switch (e_Option)
    {
        case OPT_BOR_Level4: // set level = 2.8 Volt
            prog_values.OptionType = OPTIONBYTE_USER;
            prog_values.USERType   = OB_USER_BOR_LEV;
            prog_values.USERConfig = OB_BOR_LEVEL_4;  // Set reset level threshold to 2.8V
            break;
        case OPT_BOOT0_Enable: // pin BOOT0 defines boot mode (bootloader of flash memory)
            prog_values.OptionType = OPTIONBYTE_USER;
            prog_values.USERType   = OB_USER_nSWBOOT0  | OB_USER_nBOOT0 | OB_USER_nBOOT1;  // 0x00006200
            prog_values.USERConfig = OB_BOOT0_FROM_PIN | OB_nBOOT0_SET  | OB_BOOT1_SYSTEM; // 0x0C800000
            break;
        case OPT_BOOT0_Disable: // Option Byte bits nBOOT0 and nBOOT1 define boot mode
            prog_values.OptionType = OPTIONBYTE_USER;
            prog_values.USERType   = OB_USER_nSWBOOT0  | OB_USER_nBOOT0 | OB_USER_nBOOT1;  // 0x00006200
            prog_values.USERConfig = OB_BOOT0_FROM_OB  | OB_nBOOT0_SET  | OB_BOOT1_SYSTEM; // 0x08800000
            break;
        default:
            return FBK_InvalidParameter;
    }

    // The following flash programming procedure takes approx 25 ms.

    // IMPORTANT:
    // If previous errors are not cleared, HAL_FLASHEx_OBProgram() will fail.
    // This was wrong in all legacy firmware versions. (fixed by ElmüSoft)
    // The programmers did not even notice this bug because of a non-existent error handling (sloppy code).
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    // All the following functions return either HAL_OK or HAL_ERROR

    if (HAL_FLASH_Unlock()    != HAL_OK || // Unlock flash
        HAL_FLASH_OB_Unlock() != HAL_OK)   // Unlock option bytes
        return FBK_OptBytesProgrFailed;

    bool b_OK1 = HAL_FLASHEx_OBProgram(&prog_values) == HAL_OK; // Program option bytes

    // always lock, even if programming should have failed
    bool b_OK2 = HAL_FLASH_OB_Lock() == HAL_OK; // Lock option bytes
    bool b_OK3 = HAL_FLASH_Lock()    == HAL_OK; // Lock flash
    if (!b_OK1 || !b_OK2 || !b_OK3)
        return FBK_OptBytesProgrFailed;

    // NOTE:
    // The function HAL_FLASH_OB_Launch() does not work here to activate the new Option Bytes.
    // Even if the pin BOOT0 has been enabled, the pin will have no effect until a hardware reset is executed.
    // Therefore dfu_switch_to_bootloader() handles this special case.
    return FBK_Success;
}

// ----------------------------- R/W Flash Memory ----------------------------------

// Read/Write user data from/to one segment in flash memory.
// Firmware  is stored at the begin of the flash memory
// User data is stored at the end   of the flash memory
// This avoids that uploading a bigger firmware would corrupt the user data.

// Example: STM32G431 with 128 kB flash memory = 64 segments of 2 kB
// FLASH_BASE      = 0x08000000 (start address of flash memory)
// FLASH_SIZE      = 128 * 1024 (128 kB)
// FLASH_PAGE_SIZE = 2048       (2 kB)
// _etext          = linker constant pointing to end of firmware (.text section)

// ============================================
// ATTENTION:
// ST Microelectronics is so incredibly STUPID that FLASH_SIZE is wrong for the STM32G473.
// FLASH_SIZE is 128 kB although the processor has 512 kB flash.
// FLASH_BANK_SIZE is also wrong: 64 kB instead of 256 kB (the STM32G473 has 2 banks).
// Also LL_GetFlashSize() returns the same wrong size.
// There is no way to obtain the correct flash size because the STM32G473 may have 128, 256 or 512 kB.
// See RM0440 page 75.
// ============================================

// Get the start address of the segment (segment 0 is the last segment at the end of the flash memory)
// returns 0 if segment is invalid or occupied by firmware.
uint32_t system_get_flash_addr(uint32_t segment)
{
    if (segment > 255)
        return 0;

    uint32_t firm_end  = (uint32_t)&_etext; // end of firmware
    uint32_t dest_addr = FLASH_BASE + FLASH_SIZE - (segment + 1) * FLASH_PAGE_SIZE;

    if (dest_addr < firm_end)
        dest_addr = 0;

#if 0 // only for debugging
    char buf[300];
    sprintf(buf, "Fl=%lukB at x%08lX Pg=%lukB Fw=x%08lX Seg %lu --> x%08lX",
            FLASH_SIZE/1024, (uint32_t)FLASH_BASE, (uint32_t)FLASH_PAGE_SIZE/1024, firm_end, segment, dest_addr);
    control_send_debug_mesg(0, buf);
#endif
    return dest_addr;
}

// Erase a flash segment and write user data to it (this takes approx. 22 ms)
// The first 2 bytes in the segment store the data length.
// If the same data is already stored in the flash segment, the function does nothing.
// This avoids wearing off the flash memory.
// The buffer will be modified here and the buffer must have MAX_FLASH_DATA_LEN + 2 bytes!
eFeedback system_write_flash(uint32_t segment, uint8_t* buffer, uint16_t data_len)
{
    uint32_t flash_addr = system_get_flash_addr(segment);
    if (flash_addr == 0 || data_len > MAX_FLASH_DATA_LEN)
        return FBK_ParamOutOfRange;

    // Avoid wearing off the flash memory by useless erase and write operations.
    uint32_t cur_len = ((uint16_t*)flash_addr)[0];
    if (cur_len == 0xFFFF) cur_len = 0; // empty segment
    if (cur_len == data_len && memcmp((uint8_t*)(flash_addr + 2), buffer, data_len) == 0)
        return FBK_Success;

    // Clear pending flash errors
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

    if (HAL_FLASH_Unlock() != HAL_OK) // Unlock flash
        return FBK_ErrorFromHAL;

    FLASH_EraseInitTypeDef erase_init;
    erase_init.TypeErase = FLASH_TYPEERASE_PAGES;
    erase_init.Page      = (flash_addr - FLASH_BASE) / FLASH_PAGE_SIZE;
    erase_init.Banks     = FLASH_BANK_1;
    erase_init.NbPages   = 1;

    // Erase entire 2 kB flash segment.
    uint32_t page_error;
    if (HAL_FLASHEx_Erase(&erase_init, &page_error) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return FBK_ErrorFromHAL;
    }

    // If the user passes a length of zero --> only erase the flash segment (entirely FF FF FF ...)
    if (data_len > 0)
    {
        // Move data two bytes up and store the length (2 bytes) before the data.
        memmove(buffer + 2, buffer, data_len);
        ((uint16_t*)buffer)[0] = data_len;
        data_len += 2;

        // The HAL writes 64 bit double words to the flash memory
        uint16_t  len_64 = (data_len + 7) / 8;
        uint64_t* buf_64 = (uint64_t*)buffer;
        for (uint16_t i=0; i<len_64; i++, flash_addr += 8)
        {
            if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, flash_addr, buf_64[i]) != HAL_OK)
            {
                HAL_FLASH_Lock();
                return FBK_ErrorFromHAL;
            }
        }
    }

    HAL_FLASH_Lock();
    return FBK_Success;
}

// ===================================================================================================
//                                         GPIO Pins / Boot Pin
// ===================================================================================================

eFeedback system_set_pin_status(ePinID e_Pin, ePinOperation e_Operation)
{
    // Enabling the BOOT0 pin needs not to be implemented here.
    // The pin is automatically enabled when entering DFU mode in dfu_switch_to_bootloader()
    if (e_Pin == PINID_BOOT0 && e_Operation == PINOP_Disable)
    {
        return system_set_option_bytes(OPT_BOOT0_Disable);
    }
    
    // Set GPIO pin (for developer boards)
    GPIO_TypeDef* gpio_port;
    uint16_t      gpio_pin;
    if (system_pin_to_gpio(e_Pin, &gpio_port, &gpio_pin))
    {
        if (led_is_pin_used(gpio_port, gpio_pin) ||
            can_is_pin_used(gpio_port, gpio_pin) ||
            system_is_pin_reserved(gpio_port, gpio_pin))
            return FBK_InvalidParameter; // the pin is used for a LED, CAN,... --> do not modify
              
        GPIO_InitTypeDef init_struct = {0}; // set defaults: Pull = GPIO_NOPULL, Alternate = 0
        init_struct.Pin   = gpio_pin;        
        init_struct.Speed = GPIO_SPEED_FREQ_LOW;
        
        GPIO_PinState pin_state = -1; // invalid
        switch (e_Operation)
        {
            case PINOP_OutLow: // Set pin to output in push/pull mode and status = Low
                init_struct.Mode = GPIO_MODE_OUTPUT_PP;
                pin_state        = GPIO_PIN_RESET; // 0
                break;
            case PINOP_OutHigh: // Set pin to output in push/pull mode and status = High
                init_struct.Mode = GPIO_MODE_OUTPUT_PP;
                pin_state        = GPIO_PIN_SET; // 1
                break;
            case PINOP_InPullUp: // Set pin to input with pull Up resistor.
                init_struct.Mode = GPIO_MODE_INPUT;
                init_struct.Pull = GPIO_PULLUP; // 1                
                break;
            case PINOP_InPullDown: // Set pin to input with pull Down resistor.
                init_struct.Mode = GPIO_MODE_INPUT;            
                init_struct.Pull = GPIO_PULLDOWN; // 2
                break;
            case PINOP_InNoPull: // Set pin to input with no resistor (Tristate)
                init_struct.Mode = GPIO_MODE_INPUT;
                break;
            default: 
                return FBK_InvalidParameter;            
        }
        HAL_GPIO_Init(gpio_port, &init_struct);
        
        if (pin_state >= 0)
            HAL_GPIO_WritePin(gpio_port, gpio_pin, pin_state);        
        
        return FBK_Success;
    }
    return FBK_InvalidParameter;
}

eFeedback system_get_pin_status(ePinID e_Pin, ePinStatus* e_Status)
{   
    if (e_Pin == PINID_BOOT0)
    {
        switch (system_is_option_enabled(OPT_BOOT0_Enable))
        {
            case Option_Unavailable: return FBK_UnsupportedFeature;
            case Option_Active: *e_Status = PINST_Enabled; break;
            default:            *e_Status = 0; break;
        }
        return FBK_Success;
    }
    
    // get GPIO pin (for developer boards)
    GPIO_TypeDef* gpio_port;
    uint16_t      gpio_pin;
    if (system_pin_to_gpio(e_Pin, &gpio_port, &gpio_pin))
    {
        switch (HAL_GPIO_ReadPin(gpio_port, gpio_pin))
        {
            case GPIO_PIN_SET: *e_Status = PINST_High; break;
            default:           *e_Status = 0; break;
        }
        return FBK_Success;
    }
    return FBK_InvalidParameter;
}

// Load processor model specific values
// Pins that must never be changed by the host, otherwise the adapter stops working until power-on reset:
// PA11/PA12 = USB D-/D+, PA13/PA14 = SWD (debugger), PF0/PF1 = quartz (if used), NRST (PG10 on G4, PF2 on G0).
// Added in this fork, upstream does not check these pins.
bool system_is_pin_reserved(GPIO_TypeDef* gpio_port, uint16_t gpio_pin)
{
    if (gpio_port == GPIOA && (gpio_pin & (GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14)))
        return true;
#if HSE_VALUE > 0
    if (gpio_port == GPIOF && (gpio_pin & (GPIO_PIN_0 | GPIO_PIN_1)))
        return true;
#endif
#if defined(GPIOG)
    if (gpio_port == GPIOG && (gpio_pin & GPIO_PIN_10)) // NRST on STM32G4
        return true;
#else
    if (gpio_port == GPIOF && (gpio_pin & GPIO_PIN_2))  // NRST on STM32G0
        return true;
#endif
    return false;
}

bool system_pin_to_gpio(ePinID e_Pin, GPIO_TypeDef** gpio_port, uint16_t* gpio_pin)
{
    // Load values defined in the HAL of the corresponding processor
    switch (e_Pin & 0xF0)
    {
        case PINID_A_0: *gpio_port = GPIOA; break;
        case PINID_B_0: *gpio_port = GPIOB; break;
        case PINID_C_0: *gpio_port = GPIOC; break;
        case PINID_D_0: *gpio_port = GPIOD; break;
        case PINID_E_0: *gpio_port = GPIOE; break;
        case PINID_F_0: *gpio_port = GPIOF; break;
#if defined(GPIOG)
        case PINID_G_0: *gpio_port = GPIOG; break; // only valid for G4 processors
#endif
        default: return false;
    }
    
    // Load values defined in the HAL of the corresponding processor
    switch (e_Pin & 0x0F)
    {
        case  0: *gpio_pin = GPIO_PIN_0;  break;
        case  1: *gpio_pin = GPIO_PIN_1;  break;
        case  2: *gpio_pin = GPIO_PIN_2;  break;
        case  3: *gpio_pin = GPIO_PIN_3;  break;
        case  4: *gpio_pin = GPIO_PIN_4;  break;
        case  5: *gpio_pin = GPIO_PIN_5;  break;
        case  6: *gpio_pin = GPIO_PIN_6;  break;
        case  7: *gpio_pin = GPIO_PIN_7;  break;
        case  8: *gpio_pin = GPIO_PIN_8;  break;
        case  9: *gpio_pin = GPIO_PIN_9;  break;
        case 10: *gpio_pin = GPIO_PIN_10; break;
        case 11: *gpio_pin = GPIO_PIN_11; break;
        case 12: *gpio_pin = GPIO_PIN_12; break;
        case 13: *gpio_pin = GPIO_PIN_13; break;
        case 14: *gpio_pin = GPIO_PIN_14; break;
        case 15: *gpio_pin = GPIO_PIN_15; break;
        default: return false;
    }
    return true;
}