#pragma once
#include <stdint.h>
#include <stddef.h>
#include <cstring>

uint32_t millis();
inline void noInterrupts() {}
inline void interrupts() {}
inline uint32_t __get_PRIMASK() { return 0; }
inline void __disable_irq() {}
inline void __set_PRIMASK(uint32_t) {}

struct TIM_TypeDef { uint32_t CCMR1 = 0; };
struct GPIO_TypeDef { uint32_t PUPDR = 0, MODER = 0, OTYPER = 0, BSRR = 0; };
inline TIM_TypeDef testTim2;
inline TIM_TypeDef testTim4;
inline GPIO_TypeDef testGpioA;
#define TIM2 (&testTim2)
#define TIM4 (&testTim4)
#define GPIOA (&testGpioA)
#define TIM_CCMR1_IC1F_Pos 4
#define TIM_CCMR1_IC2F_Pos 12
constexpr uint32_t PA0 = 0, PA1 = 1;
constexpr uint32_t PA5 = 5, PA7 = 7, PA8 = 8, PB6 = 22, PB7 = 23, PC4 = 36;
constexpr uint32_t GPIO_PIN_5 = 1U << 5, GPIO_MODER_MODER5 = 3U << 10;
constexpr uint32_t GPIO_MODER_MODER5_0 = 1U << 10, GPIO_OTYPER_OT5 = GPIO_PIN_5;
constexpr uint32_t GPIO_MODE_OUTPUT_PP = 1, GPIO_PULLDOWN = 2, GPIO_SPEED_FREQ_LOW = 0;
struct GPIO_InitTypeDef { uint32_t Pin, Mode, Pull, Speed; };
inline void __HAL_RCC_GPIOA_CLK_ENABLE() {}
inline void HAL_GPIO_Init(GPIO_TypeDef *gpio, const GPIO_InitTypeDef *)
{
    gpio->MODER = (gpio->MODER & ~GPIO_MODER_MODER5) | GPIO_MODER_MODER5_0;
}
inline int PinMap_TIM = 0;
inline uint32_t digitalPinToPinName(uint32_t pin) { return pin; }
inline uintptr_t pinmap_peripheral(uint32_t, const int&) { return reinterpret_cast<uintptr_t>(TIM2); }
