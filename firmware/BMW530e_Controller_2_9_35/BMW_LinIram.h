#pragma once
// ESP32-C6 only: cache-independent GPIO accesses and SDK contract.
#include <sdkconfig.h>
#include <esp_attr.h>
#include <esp_intr_alloc.h>
#include <soc/soc.h>
#include <soc/gpio_reg.h>
#include <esp_memory_utils.h>
#include <driver/gptimer.h>
#include <esp_timer.h>

#if !defined(CONFIG_IDF_TARGET_ESP32C6) || !CONFIG_IDF_TARGET_ESP32C6
#error "BMW Controller 2.9.1: target must be ESP32-C6"
#endif
#if !defined(CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM) || !CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM
#error "BMW 2.9.1: rebuild ESP-IDF/Arduino SDK with CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM=y; do not fake with -D"
#endif
#if !(defined(CONFIG_GPTIMER_ISR_IRAM_SAFE) && CONFIG_GPTIMER_ISR_IRAM_SAFE) && !(defined(CONFIG_GPTIMER_ISR_CACHE_SAFE) && CONFIG_GPTIMER_ISR_CACHE_SAFE)
#error "BMW 2.9.1: rebuild ESP-IDF/Arduino SDK with GPTIMER ISR IRAM/CACHE_SAFE=y"
#endif

// All LIN GPIOs are below 32 on this board (18, 19, 20, 21).
// W1TS/W1TC: atomic per-pin updates, no RMW and no GPIO driver calls in ISR.
static inline __attribute__((always_inline)) int linIramRead(unsigned pin) {
  return (REG_READ(GPIO_IN_REG) >> pin) & 1U;
}
static inline __attribute__((always_inline)) void linIramWrite(unsigned pin, unsigned value) {
  if(value) REG_WRITE(GPIO_OUT_W1TS_REG, 1U << pin);
  else REG_WRITE(GPIO_OUT_W1TC_REG, 1U << pin);
}
// Check actual linked addresses, not just preprocessor flags. This cannot
// establish the entire transitive closure; verify the ELF before flashing.
static bool linIramSdkAddressesOk() {
  return esp_ptr_in_iram((const void*)gptimer_get_raw_count) &&
         esp_ptr_in_iram((const void*)gptimer_set_alarm_action) &&
         esp_ptr_in_iram((const void*)esp_timer_get_time);
}
static DRAM_ATTR volatile bool linIramServiceActive=false;
