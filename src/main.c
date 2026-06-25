#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define HEARTBEAT_LED_PIN (GPIO_NUM_2)
#define ALARM_LED_PIN     (GPIO_NUM_4)
#define DHT22_PIN         (GPIO_NUM_10)
#define GPIO_OUTPUT_PIN_SEL                                                   \
   ((1ULL << ALARM_LED_PIN) | (1ULL << HEARTBEAT_LED_PIN)                     \
    | (1ULL << DHT22_PIN))
#define CMD_BUFFER_SZ (32)
#define CMD_COUNT_MAX (4)

static const char *TAG = "main";

typedef void (*handler_fn)(void);

const uart_port_t uart_num = UART_NUM_2;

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

void cmd_status(void) { log_write("\r\nstatus OK"); }

void cmd_reset(void) { log_write("\r\nresetting..."); }

static const char    *cmds[] = { "LOG ON", "LOG OFF", "STATUS", "RESET" };
static const uint32_t cmds_count
    = CMD_COUNT_MAX; // TODO: make this more dynamic

static const handler_fn handlers[]
    = { cmd_log_on, cmd_log_off, cmd_status, cmd_reset };

char     cmd[CMD_BUFFER_SZ];
uint32_t sts             = 0;
uint32_t alarm_sts       = 0;
uint32_t heartbeat_tick  = 0;
uint32_t alarm_tick      = 0;
uint32_t spoll_tick      = 0;
uint32_t log_tick        = 0;
float    temperature     = 0;
float    humidity        = 0;
uint8_t  alarm_triggered = 0;

uint32_t get_tick(void) { return xTaskGetTickCount(); }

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

   gpio_set_level(DHT22_PIN, 1);

   return true;
}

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

int dht22_read_sensor(float *temp, float *hum)
{
   // host start signal: pull low ≥1ms, then release
   gpio_set_direction(DHT22_PIN, GPIO_MODE_OUTPUT);
   gpio_set_level(DHT22_PIN, 0);
   vTaskDelay(pdMS_TO_TICKS(1));
   gpio_set_level(DHT22_PIN, 1);
   gpio_set_direction(DHT22_PIN, GPIO_MODE_INPUT);
   esp_rom_delay_us(40);

   // DHT22 response: 80µs low, 80µs high
   if (wait_for_level(DHT22_PIN, 0, 100) < 0)
      return -1;
   if (wait_for_level(DHT22_PIN, 1, 100) < 0)
      return -1;
   if (wait_for_level(DHT22_PIN, 0, 100) < 0)
      return -1;

   // read 40 bits (5 bytes), MSB first
   uint8_t data[5] = { 0 };
   for (int i = 0; i < 5; i++)
   {
      for (int j = 0; j < 8; j++)
      {
         if (wait_for_level(DHT22_PIN, 1, 100) < 0)
            return -1;
         int dur = wait_for_level(DHT22_PIN, 0, 100);
         if (dur < 0)
            return -1;
         if (dur > 40)
            data[i] |= 1 << (7 - j);
      }
   }

   if (((data[0] + data[1] + data[2] + data[3]) & 0xFF) != data[4])
      return -1;

   *hum  = (data[0] << 8 | data[1]) / 10.0f;
   *temp = ((data[2] & 0x7F) << 8 | data[3]) / 10.0f;
   if (data[2] & 0x80)
      *temp = -*temp;

   return 1;
}

void system_init(void)
{
   ESP_LOGI(TAG, "Hello, ESP-IDF!");

   sts            = gpio_get_level(HEARTBEAT_LED_PIN);
   spoll_tick     = get_tick();
   heartbeat_tick = get_tick();
}

void process_cmds(const char *cmd, const uint32_t len)
{
   if (len == 0)
   {
      return;
   }
   int i;
   for (i = 0; i < cmds_count; i++)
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

void alarm_check(void)
{
   if (temperature < 22)
   {
      alarm_triggered = 1;
      log_write("\r\nALARM: LOW Temp");
   }
   else if (temperature > 32)
   {
      alarm_triggered = 1;
      log_write("\r\nALARM: HIGH Temp");
   }
   else if (humidity < 50)
   {
      alarm_triggered = 1;
      log_write("\r\nALARM: LOW Humidity");
   }
   else if (humidity > 70)
   {
      alarm_triggered = 1;
      log_write("\r\nALARM: HIGH Humidity");
   }
   else
   {
      alarm_triggered = 0;
   }
}

void sensor_job(void)
{
   static bool init_ok = false;
   float       samp_temp[10];
   float       samp_hum[10];

   if (!init_ok)
   {
      init_ok = dht22_init();
   }
   if (time_elapsed_ms((TickType_t *)&spoll_tick, 2000))
   {
      int i;
      for (i = 0; i < 10; i++) // collect samples
      {
         if (dht22_read_sensor(samp_temp, samp_hum) < 0)
         {
            samp_temp[i] = 0;
            samp_hum[i]  = 0;
         }
      }
      for (i = 0; i < 10 - 1; i++) // sort
      {
         int j;
         for (j = i + 1; j < 10; j++)
         {
            if (samp_temp[i] > samp_temp[j])
            {
               int temp     = samp_temp[i];
               samp_temp[i] = samp_temp[j];
               samp_temp[j] = temp;
            }
            if (samp_hum[i] > samp_hum[j])
            {
               int temp    = samp_hum[i];
               samp_hum[i] = samp_hum[j];
               samp_hum[j] = temp;
            }
         }
      }

      // validate sample readings
      if (samp_temp[9] - samp_temp[0] >= 2)
      {
         temperature = 0;
         humidity    = 0;
         return;
      }

      float temp_vals;
      float hum_vals;
      for (i = 0; i < 10; i++)
      {
         temp_vals += samp_temp[i];
         hum_vals += samp_hum[i];
      }

      temperature = temp_vals / 10;
      humidity    = hum_vals / 10;

      alarm_check();
   }
}

void app_main(void)
{
   board_init();

   system_init();

   while (1)
   {
      // sample sensor
      sensor_job();

      if (alarm_triggered)
      {
         alarm_sts ^= alarm_sts;
         gpio_set_level(ALARM_LED_PIN, alarm_sts);
      }
      // log reading
      if (time_elapsed_ms((TickType_t *)&log_tick, 5000))
      {
         log_write("\r\n[%lu] T=%.2f C", get_tick(), temperature);
      }

      // blink LED (heartbeat)
      if (time_elapsed_ms((TickType_t *)&heartbeat_tick, 1000))
      {
         sts ^= sts;
         gpio_set_level(HEARTBEAT_LED_PIN, sts);
      }

      uint32_t len = log_read(cmd, CMD_BUFFER_SZ);
      if (len > 0)
      {
         process_cmds(cmd, len);
      }
      vTaskDelay(pdMS_TO_TICKS(10));
   }
}