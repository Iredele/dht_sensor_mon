#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define HEARTBEAT_LED_PIN (GPIO_NUM_2)
#define ALARM_LED_PIN     (GPIO_NUM_4)
#define DHT22_PIN         (GPIO_NUM_26)
#define GPIO_OUTPUT_PIN_SEL                                                   \
   ((1ULL << ALARM_LED_PIN) | (1ULL << HEARTBEAT_LED_PIN)                     \
    | (1ULL << DHT22_PIN))
#define CMD_BUFFER_SZ (32)

// one bit per alarm condition; each value is a bit index into alm_bnk
enum
{
   ALM_LOW_TEMP = 0,
   ALM_LOW_HUMIDITY,
   ALM_HIGH_TEMP,
   ALM_HIGH_HUMIDITY,

   ALM_MAX
};

static uint8_t alm_bnk; // keep track of active alarms

static const char *TAG = "main";

typedef void (*handler_fn)(void);

const uart_port_t uart_num = UART_NUM_2;

char     cmd[CMD_BUFFER_SZ];
uint32_t heartbeat_sts   = 0; // toggled each heartbeat blink
uint32_t alarm_led_sts   = 0; // toggled each alarm blink
uint32_t heartbeat_tick  = 0;
uint32_t spoll_tick      = 0;
uint32_t log_tick        = 0;
float    temperature     = 0;
float    humidity        = 0;
uint8_t  alarm_triggered = 0;

// formats into a fixed buffer and writes it out over UART; output is
// truncated if the formatted string exceeds sizeof(buf)
void log_write(const char *fmt, ...)
{
   char    buf[64];
   va_list args;

   va_start(args, fmt);

   vsnprintf(buf, sizeof(buf) - 1, fmt, args);
   uart_write_bytes(uart_num, (uint8_t *)buf, strlen(buf));

   va_end(args);
}

// returns number of bytes read
uint32_t log_read(char *buff, uint32_t buff_sz)
{
   uint32_t avail;
   uart_get_buffered_data_len(uart_num, (size_t *)&avail);
   if (avail > 0)
   {
      uint32_t to_read = (avail > buff_sz) ? buff_sz - 1 : avail;
      uint32_t n = uart_read_bytes(uart_num, (uint8_t *)buff, to_read, 100);
      buff[n]    = '\0';

      return n;
   }

   return 0;
}

void cmd_log_on(void) { log_write("\r\nlog on successful"); }

void cmd_log_off(void) { log_write("\r\nlog off successful"); }

static const char *alm_names[ALM_MAX]
    = { "LOW_TEMP", "LOW_HUMIDITY", "HIGH_TEMP", "HIGH_HUMIDITY" };

// reports the latest reading plus any alarms currently set in alm_bnk
void cmd_status(void)
{
   log_write("\r\nstatus OK");
   log_write("\r\nT=%.2f C H=%.2f%%", temperature, humidity);

   if (alm_bnk == 0)
   {
      log_write("\r\nno active alarms");
      return;
   }

   for (int i = 0; i < ALM_MAX; i++)
   {
      if (alm_bnk & (1 << i))
         log_write("\r\nALARM: %s", alm_names[i]);
   }
}

void cmd_reset(void) { log_write("\r\nresetting..."); }

// cmds[i] and handlers[i] must stay in sync by index
static const char      *cmds[] = { "LOG ON", "LOG OFF", "STATUS", "RESET" };
static const handler_fn handlers[]
    = { cmd_log_on, cmd_log_off, cmd_status, cmd_reset };
static const uint32_t cmds_count = sizeof(cmds) / sizeof(cmds[0]);

uint32_t get_tick(void) { return xTaskGetTickCount(); }

// true (and resets *since) once period_ms has elapsed since the last call
// that returned true; false otherwise
static bool time_elapsed_ms(TickType_t *since, TickType_t period_ms)
{
   if (get_tick() - *since >= pdMS_TO_TICKS(period_ms))
   {
      *since = get_tick();
      return true;
   }

   return false;
}

void board_init(void)
{
   // Setup UART buffered IO with event queue
   const int     uart_buffer_size = (1024 * 2);
   QueueHandle_t uart_queue;
   uart_config_t uart_config = {
      .baud_rate = 115200,
      .data_bits = UART_DATA_8_BITS,
      .parity    = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
   };
   // Configure UART parameters
   ESP_ERROR_CHECK(uart_param_config(uart_num, &uart_config));

   // Set UART pins(TX: IO4, RX: IO5, RTS: IO18, CTS: IO19)
   ESP_ERROR_CHECK(
       uart_set_pin(uart_num, 17, 16, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

   // Install UART driver using an event queue here
   ESP_ERROR_CHECK(uart_driver_install(uart_num, uart_buffer_size,
                                       uart_buffer_size, 10, &uart_queue, 0));

   // gpio
   // zero-initialize the config structure.
   gpio_config_t io_conf = {};
   // disable interrupt
   io_conf.intr_type = GPIO_INTR_DISABLE;
   // set as output mode
   io_conf.mode = GPIO_MODE_OUTPUT;
   // bit mask of the pins that you want to set,e.g.GPIO18/19
   io_conf.pin_bit_mask = GPIO_OUTPUT_PIN_SEL;
   // disable pull-down mode
   io_conf.pull_down_en = 0;
   // disable pull-up mode
   io_conf.pull_up_en = 0;
   // configure GPIO with the given settings
   gpio_config(&io_conf);
}

bool dht22_init(void)
{
   gpio_set_direction(DHT22_PIN, GPIO_MODE_OUTPUT);
   // DHT22 only ever pulls the line low, so a pull-up is required to bring
   // it back high during reads; board_init() left this pin's pull disabled
   gpio_set_pull_mode(DHT22_PIN, GPIO_PULLUP_ONLY);

   gpio_set_level(DHT22_PIN, 1);

   return true;
}

// busy-waits for pin to reach level; returns elapsed us, or -1 on timeout
static int wait_for_level(gpio_num_t pin, int level, int timeout_us)
{
   int64_t start = esp_timer_get_time();
   while (gpio_get_level(pin) != level)
   {
      if (esp_timer_get_time() - start > timeout_us)
         return -1;
   }
   return (int)(esp_timer_get_time() - start);
}

// DHT22 bus timing per datasheet, all in microseconds
#define DHT22_START_LOW_US (1200) // host start pulse; datasheet requires >=1ms
#define DHT22_START_RELEASE_US                                                \
   (40)                        // settle time before sampling the sensor's ack
#define DHT22_TIMEOUT_US (100) // max wait for any expected edge
#define DHT22_BIT_THRESHOLD_US                                                \
   (40) // high pulse longer than this decodes as '1'

// bit-bangs one DHT22 transaction; returns 1 with *temp/*hum set, or -1 on
// any protocol error (each failure mode is logged so wiring/timing issues
// can be distinguished from a healthy sensor that just missed a cycle)
int dht22_read_sensor(float *temp, float *hum)
{
   // host start signal: pull low >=1ms, then release
   gpio_set_direction(DHT22_PIN, GPIO_MODE_OUTPUT);
   gpio_set_level(DHT22_PIN, 0);
   esp_rom_delay_us(DHT22_START_LOW_US);
   gpio_set_level(DHT22_PIN, 1);
   gpio_set_direction(DHT22_PIN, GPIO_MODE_INPUT);
   esp_rom_delay_us(DHT22_START_RELEASE_US);

   // DHT22 response: 80µs low, 80µs high
   if (wait_for_level(DHT22_PIN, 0, DHT22_TIMEOUT_US) < 0)
   {
      log_write("\r\ndht22: no ack-low");
      return -1;
   }
   if (wait_for_level(DHT22_PIN, 1, DHT22_TIMEOUT_US) < 0)
   {
      log_write("\r\ndht22: no ack-high");
      return -1;
   }
   if (wait_for_level(DHT22_PIN, 0, DHT22_TIMEOUT_US) < 0)
   {
      log_write("\r\ndht22: no data-start");
      return -1;
   }

   // read 40 bits (5 bytes), MSB first; each bit is a low separator pulse
   // followed by a high pulse whose length encodes the bit value
   uint8_t data[5] = { 0 };
   for (int i = 0; i < 5; i++)
   {
      for (int j = 0; j < 8; j++)
      {
         if (wait_for_level(DHT22_PIN, 1, DHT22_TIMEOUT_US) < 0)
         {
            log_write("\r\ndht22: bit-start timeout byte=%d bit=%d", i, j);
            return -1;
         }
         int dur = wait_for_level(DHT22_PIN, 0, DHT22_TIMEOUT_US);
         if (dur < 0)
         {
            log_write("\r\ndht22: bit-end timeout byte=%d bit=%d", i, j);
            return -1;
         }
         if (dur > DHT22_BIT_THRESHOLD_US)
            data[i] |= 1 << (7 - j);
      }
   }

   if (((data[0] + data[1] + data[2] + data[3]) & 0xFF) != data[4])
   {
      log_write("\r\ndht22: checksum fail %02x%02x%02x%02x/%02x", data[0],
                data[1], data[2], data[3], data[4]);
      return -1;
   }

   *hum  = (data[0] << 8 | data[1]) / 10.0f;
   *temp = ((data[2] & 0x7F) << 8 | data[3]) / 10.0f;
   if (data[2] & 0x80) // sign-magnitude encoding, not two's complement
      *temp = -*temp;

   return 1;
}

void system_init(void)
{
   ESP_LOGI(TAG, "Hello, ESP-IDF!");

   heartbeat_sts  = gpio_get_level(HEARTBEAT_LED_PIN);
   spoll_tick     = get_tick();
   heartbeat_tick = get_tick();
   alm_bnk        = 0;
}

// matches cmd against the known command table by prefix and dispatches its
// handler
void process_cmds(const char *cmd, const uint32_t len)
{
   if (len == 0)
   {
      return;
   }

   for (uint32_t i = 0; i < cmds_count; i++)
   {
      if (strncmp(cmd, cmds[i], strlen(cmds[i])) == 0)
      {
         log_write("\r\nprocessing cmd:%s", cmds[i]);
         handlers[i]();
         return;
      }
   }

   log_write("\r\nINVALID COMMAND:%s", cmd);
}

// alarm thresholds: temperature in °C, humidity in %RH
#define THRESHOLD_LOW_TEMP      (25u)
#define THRESHOLD_HIGH_TEMP     (32u)
#define THRESHOLD_LOW_HUMIDITY  (20u)
#define THRESHOLD_HIGH_HUMIDITY (40u)

// evaluates the latest temperature/humidity against thresholds; sets one bit
// per active condition so multiple simultaneous alarms all show up in alm_bnk
void alarm_check(void)
{
   uint8_t mask = 0;

   if (temperature < THRESHOLD_LOW_TEMP)
      mask |= (1 << ALM_LOW_TEMP);
   if (temperature > THRESHOLD_HIGH_TEMP)
      mask |= (1 << ALM_HIGH_TEMP);
   if (humidity < THRESHOLD_LOW_HUMIDITY)
      mask |= (1 << ALM_LOW_HUMIDITY);
   if (humidity > THRESHOLD_HIGH_HUMIDITY)
      mask |= (1 << ALM_HIGH_HUMIDITY);

   alarm_triggered = (mask != 0);
   alm_bnk         = mask;
}

#define SAMPLE_MAX (10u) // samples per batch; DHT22 needs >=2s between reads

// non-blocking state machine: called every main-loop tick, but only takes a
// DHT22 reading once every 2s. Accumulates SAMPLE_MAX samples, rejects the
// batch if they disagree too much, then averages the valid ones.
void sensor_job(void)
{
   static bool  init_ok = false;
   static float samp_temp[SAMPLE_MAX];
   static float samp_hum[SAMPLE_MAX];
   static int   sample_idx  = 0;
   static int   fail_count  = 0;
   static int   valid_count = 0;

   if (!init_ok)
   {
      init_ok = dht22_init();
   }

   // gates both the start of a new batch and the >=2s spacing DHT22
   // requires between successive reads, without blocking the caller
   if (!time_elapsed_ms((TickType_t *)&spoll_tick, 2000))
      return;

   if (sample_idx == 0)
   {
      fail_count  = 0;
      valid_count = 0;
   }

   float t, h;
   if (dht22_read_sensor(&t, &h) < 0)
   {
      fail_count++;
   }
   else
   {
      // failed reads are skipped rather than zero-filled, so a single
      // dropped read can't drag the average or spread check toward 0
      samp_temp[valid_count] = t;
      samp_hum[valid_count]  = h;
      valid_count++;
   }

   sample_idx++;
   if (sample_idx < SAMPLE_MAX)
      return; // wait for the next 2s window before taking the next sample
   sample_idx = 0;

   {
      int i;
      log_write("\r\nsensor_job: %d/%d reads failed", fail_count, SAMPLE_MAX);

      if (valid_count == 0)
      {
         log_write("\r\nsensor_job: no valid reads, rejecting");
         temperature = 0;
         humidity    = 0;
         return;
      }

      // sorted independently: both arrays are only ever used for a spread
      // check on temperature and independent sums below, so they don't need
      // to stay paired sample-for-sample
      for (i = 0; i < valid_count - 1; i++)
      {
         int j;
         for (j = i + 1; j < valid_count; j++)
         {
            if (samp_temp[i] > samp_temp[j])
            {
               float tmp    = samp_temp[i];
               samp_temp[i] = samp_temp[j];
               samp_temp[j] = tmp;
            }
            if (samp_hum[i] > samp_hum[j])
            {
               float tmp   = samp_hum[i];
               samp_hum[i] = samp_hum[j];
               samp_hum[j] = tmp;
            }
         }
      }

      // reject the whole batch if readings disagree by >=2°C: a sign of a
      // noisy/marginal read, not a real temperature swing within ~20s
      if (samp_temp[valid_count - 1] - samp_temp[0] >= 2)
      {
         log_write("\r\nsensor_job: spread too wide (%.2f - %.2f), rejecting",
                   samp_temp[valid_count - 1], samp_temp[0]);
         temperature = 0;
         humidity    = 0;
         return;
      }

      float temp_vals = 0.0f;
      float hum_vals  = 0.0f;
      for (i = 0; i < valid_count; i++)
      {
         temp_vals += samp_temp[i];
         hum_vals += samp_hum[i];
      }

      temperature = temp_vals / valid_count;
      humidity    = hum_vals / valid_count;

      alarm_check();
   }
}

void app_main(void)
{
   board_init();

   system_init();

   while (1)
   {
      // sample sensor (non-blocking; actually reads roughly once every 2s)
      sensor_job();

      if (alarm_triggered)
      {
         alarm_led_sts ^= 1;
         gpio_set_level(ALARM_LED_PIN, alarm_led_sts);
      }
      // log reading
      if (time_elapsed_ms((TickType_t *)&log_tick, 5000))
      {
         log_write("\r\n[%lu] T=%.2f C(%.2f F) H=%.2f%%", get_tick(),
                   temperature, ((temperature * 1.8f) + 32), humidity);
      }

      // blink LED (heartbeat)
      if (time_elapsed_ms((TickType_t *)&heartbeat_tick, 1000))
      {
         heartbeat_sts ^= 1;
         gpio_set_level(HEARTBEAT_LED_PIN, heartbeat_sts);
      }

      uint32_t len = log_read(cmd, CMD_BUFFER_SZ);
      if (len > 0)
      {
         process_cmds(cmd, len);
      }
      vTaskDelay(pdMS_TO_TICKS(10));
   }
}