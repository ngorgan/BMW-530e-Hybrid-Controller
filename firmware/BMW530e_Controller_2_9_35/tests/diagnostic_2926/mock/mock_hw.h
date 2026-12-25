#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include <cstring>
#include <cstdio>
#include <cassert>
#define DRAM_ATTR
#define IRAM_ATTR
#define ARDUINO_USB_CDC_ON_BOOT 1
using esp_err_t=int;
constexpr int ESP_OK=0, UART_NUM_0=0,UART_DATA_8_BITS=8,UART_PARITY_DISABLE=0,UART_STOP_BITS_1=1,UART_HW_FLOWCTRL_DISABLE=0,UART_SCLK_DEFAULT=0, U0RXD_IN_IDX=0, ESP_LOG_NONE=0;
constexpr int GPTIMER_CLK_SRC_DEFAULT=0,GPTIMER_COUNT_UP=0;
constexpr unsigned LIN2_PIN_RX_PANEL=20;
constexpr unsigned UART_FRM_ERR_INT_RAW_M=1U<<3,UART_PARITY_ERR_INT_RAW_M=1U<<2,UART_RXFIFO_OVF_INT_RAW_M=1U<<4,UART_BRK_DET_INT_RAW_M=1U<<7;
#define UART_INT_RAW_REG(x) 1
#define UART_INT_CLR_REG(x) 2
#define UART_INT_ENA_REG(x) 3
static uint32_t mockRaw=0;
static uint64_t mockNow=0;
static bool mockArmFailure=false;
static uint32_t mockResetCalls=0,mockFifoReads=0;
static uint64_t mockAlarm=0;
static bool lin2Ready=true,linIramServiceActive=true;
static bool linIramSdkAddressesOk(){return true;}
struct FakeSerial {void println(const char*){} template<class... A>void printf(const char*,A...){} };
static FakeSerial Serial;
static uint64_t esp_timer_get_time(){return mockNow;}
static unsigned REG_READ(unsigned addr){assert(addr==1);return mockRaw;}
static void REG_WRITE(unsigned addr,unsigned value){if(addr==2)mockRaw&=~value;}
struct uart_dev_t {uint8_t data[128]={};uint32_t count=0;};
static uart_dev_t mockFifo;
#define UART_LL_GET_HW(x) (&mockFifo)
static uint32_t uart_ll_get_rxfifo_len(uart_dev_t* h){return h->count;}
static void uart_ll_read_rxfifo(uart_dev_t* h,uint8_t* p,uint32_t n){assert(n<=h->count && n<=12);++mockFifoReads;memcpy(p,h->data,n);memmove(h->data,h->data+n,h->count-n);h->count-=n;}
static void uart_ll_rxfifo_rst(uart_dev_t* h){++mockResetCalls;h->count=0;}
struct uart_config_t {int baud_rate,data_bits,parity,stop_bits,flow_ctrl,source_clk;};
static bool uart_is_driver_installed(int){return false;}
static int uart_param_config(int,uart_config_t*){return ESP_OK;}
static void esp_rom_gpio_connect_in_signal(int,int,bool){}
static void esp_rom_install_channel_putc(int,void*){}
static void esp_log_set_vprintf(int(*)(const char*,va_list)){}
static void esp_log_level_set(const char*,int){}
using gptimer_handle_t=void*;
struct gptimer_config_t {int clk_src,direction,resolution_hz,intr_priority;};
struct gptimer_alarm_config_t {uint64_t alarm_count=0;struct{bool auto_reload_on_alarm;} flags;};
struct gptimer_alarm_event_data_t {uint64_t count_value,alarm_value;};
struct gptimer_event_callbacks_t {bool(*on_alarm)(gptimer_handle_t,const gptimer_alarm_event_data_t*,void*);};
static int gptimer_get_raw_count(gptimer_handle_t,uint64_t* out){*out=mockNow;return ESP_OK;}
static int gptimer_set_alarm_action(gptimer_handle_t,const gptimer_alarm_config_t* a){if(mockArmFailure)return -1;mockAlarm=a->alarm_count;return ESP_OK;}
static int gptimer_new_timer(const gptimer_config_t*,gptimer_handle_t* h){*h=(void*)1;return ESP_OK;}
static int gptimer_register_event_callbacks(gptimer_handle_t,const gptimer_event_callbacks_t*,void*){return ESP_OK;}
static int gptimer_enable(gptimer_handle_t){return ESP_OK;}
static int gptimer_start(gptimer_handle_t){return ESP_OK;}
