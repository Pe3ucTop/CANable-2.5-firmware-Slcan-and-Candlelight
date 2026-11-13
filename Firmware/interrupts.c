/*
    The MIT License
    Copyright (c) 2025 ElmueSoft / Nakanishi Kiyomaro / Normadotcom
    https://netcult.ch/elmue/CANable Firmware Update
*/

#include "settings.h"
#include "interrupts.h"
#include "can.h"
#include "led.h"
#include "system.h"

extern PCD_HandleTypeDef PCD_Handle;

// Non maskable interrupt.
void NMI_Handler()
{
    while (1)
    {
    }
}

void HardFault_Handler()
{
    while (1)
    {
    }
}

void MemManage_Handler()
{
    while (1)
    {
    }
}

void BusFault_Handler()
{
    while (1)
    {
    }
}

void UsageFault_Handler()
{
    while (1)
    {
    }
}

// ---------------------------------------------------------------------

// System service call via SWI instruction.
void SVC_Handler()
{
}

void DebugMon_Handler()
{
}

// Pendable request for system service.
void PendSV_Handler()
{
}

// Handle SysTick interrupt
void SysTick_Handler()
{
    HAL_IncTick();
    HAL_SYSTICK_IRQHandler();
}

// ---------------------------------------------------------------------

// Latch TIM2 (1 us) and the USB frame number at each Start Of Frame (every 1 ms).
// This is done at the very beginning of the interrupt, before HAL_PCD_IRQHandler() has processed other USB events.
static inline void usb_latch_sof()
{
    uint32_t tim2 = TIM2->CNT;
    if (PCD_Handle.Instance->ISTR & USB_ISTR_SOF)
        system_sof_latch(tim2, PCD_Handle.Instance->FNR & USB_FNR_FN);
}

// Handle Low Priority USB interrupts for STM32G4xx (Control, Bulk, Interrupt, Reset, Suspend, Wakeup, SOF)
void USB_LP_IRQHandler()
{
    usb_latch_sof();
    HAL_PCD_IRQHandler(&PCD_Handle);
}

// Handle High Priority USB interrupts for STM32G4xx (Isochronous, not used)
void USB_HP_IRQHandler()
{
    HAL_PCD_IRQHandler(&PCD_Handle);
}

// Handle all USB interrupts for STM32G0xx
void USB_UCPD1_2_IRQHandler()
{
    usb_latch_sof();
    HAL_PCD_IRQHandler(&PCD_Handle);
}

// ---------------------------------------------------------------------

// Handle FDCAN interrupts for STM32G4xx
void FDCAN1_IT0_IRQHandler(void)
{
    // This calls HAL_FDCAN_TimestampWraparoundCallback(). This FDCAN interrupt is currently not enabled.
    HAL_FDCAN_IRQHandler(can_get_handle(0));
}

// Handle FDCAN interrupts for STM32G0xx
void TIM16_FDCAN_IT0_IRQHandler(void)
{
    // This calls HAL_FDCAN_TimestampWraparoundCallback(). This FDCAN interrupt is currently not enabled.
    HAL_FDCAN_IRQHandler(can_get_handle(0));
}

