/*
 * hal_conf_extra.h
 *
 * The STM32duino core leaves HAL_CAN_MODULE_ENABLED undefined by default on
 * many L4 boards. This file is auto-picked-up by the core's
 * stm32l4xx_hal_conf_default.h (via __has_include) when it sits next to the
 * sketch, and lets us turn the classic bxCAN HAL driver back on before the
 * rest of the HAL config is resolved.
 */

#ifndef HAL_CAN_MODULE_ENABLED
#define HAL_CAN_MODULE_ENABLED
#endif
