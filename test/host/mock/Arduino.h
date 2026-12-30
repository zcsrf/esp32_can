//Just enough of Arduino, FreeRTOS and the TWAI driver to run the library on a PC. Implemented in test_main.cpp.
//Built with -DMOCK_OLD_IDF this looks like IDF 4.4, where the driver has no _v2 functions.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

typedef bool boolean;
typedef uint8_t byte;

#define ESP_IDF_VERSION_VAL(a, b, c) (((a) << 16) | ((b) << 8) | (c))
#ifdef MOCK_OLD_IDF
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(4, 4, 7)
#else
#define ESP_IDF_VERSION ESP_IDF_VERSION_VAL(5, 5, 0)
#endif

typedef int esp_err_t;
enum { ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_INVALID_ARG = 0x102, ESP_ERR_INVALID_STATE = 0x103,
       ESP_ERR_NOT_SUPPORTED = 0x106, ESP_ERR_TIMEOUT = 0x107 };
#define ESP_LOGD(...)

typedef int gpio_num_t;
enum { GPIO_NUM_16 = 16, GPIO_NUM_17 = 17 };

struct SerialMock
{
    template <class... A> void print(A...) {}
    template <class... A> void println(A...) {}
    template <class... A> void write(A...) {}
};
extern SerialMock Serial;

void delay(uint32_t ms);
int mockPrintf(const char *format, ...); //printing isn't allowed in a critical section, so this checks for it
#define printf mockPrintf

//---- FreeRTOS ----
typedef uint32_t TickType_t;
typedef int BaseType_t;
enum { pdFALSE = 0, pdTRUE = 1, pdPASS = 1 };
#define pdMS_TO_TICKS(x) (x)
#define portTICK_PERIOD_MS 1
#define portMAX_DELAY 0xffffffffu

extern int criticalDepth;
struct portMUX_TYPE { int depth; };
#define portMUX_INITIALIZER_UNLOCKED {0}
#define portENTER_CRITICAL(mux) ((mux)->depth++, criticalDepth++)
#define portEXIT_CRITICAL(mux) ((mux)->depth--, criticalDepth--)

typedef void (*TaskFunction_t)(void *);
struct MockTask { TaskFunction_t function; void *arg; std::string name; bool deleted; };
typedef MockTask *TaskHandle_t;
BaseType_t xTaskCreate(TaskFunction_t function, const char *name, int stack, void *arg, int priority, TaskHandle_t *handle);
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t function, const char *name, int stack, void *arg, int priority,
                                          TaskHandle_t *handle, int /*core*/)
{
    return xTaskCreate(function, name, stack, arg, priority, handle);
}
void vTaskDelete(TaskHandle_t task);
void vTaskDelay(TickType_t ticks);
TaskHandle_t xTaskGetCurrentTaskHandle();

struct MockQueue { size_t length, itemSize; std::deque<std::vector<char>> items; bool deleted; };
typedef MockQueue *QueueHandle_t;
QueueHandle_t xQueueCreate(int length, int itemSize);
void vQueueDelete(QueueHandle_t queue);
BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t wait);
BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t wait);
unsigned uxQueueMessagesWaiting(QueueHandle_t queue);

//---- TWAI driver ----
enum twai_mode_t { TWAI_MODE_NORMAL, TWAI_MODE_NO_ACK, TWAI_MODE_LISTEN_ONLY };
enum twai_state_t { TWAI_STATE_STOPPED, TWAI_STATE_RUNNING, TWAI_STATE_BUS_OFF, TWAI_STATE_RECOVERING };
enum { TWAI_ALERT_ERR_PASS = 1, TWAI_ALERT_BUS_OFF = 2, TWAI_ALERT_AND_LOG = 4, TWAI_ALERT_ERR_ACTIVE = 8,
       TWAI_ALERT_ARB_LOST = 16, TWAI_ALERT_BUS_ERROR = 32, TWAI_ALERT_TX_FAILED = 64, TWAI_ALERT_RX_QUEUE_FULL = 128 };

struct twai_general_config_t { int controller_id; twai_mode_t mode; gpio_num_t tx_io, rx_io; uint32_t tx_queue_len, rx_queue_len; };
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) {0, mode, tx, rx, 5, 5}

struct twai_timing_config_t { uint32_t brp; uint8_t tseg_1, tseg_2, sjw; bool triple_sampling; };
#define MOCK_TIMING(divider) {.brp = divider, .tseg_1 = 15, .tseg_2 = 4, .sjw = 3, .triple_sampling = false}
#define TWAI_TIMING_CONFIG_1MBITS() MOCK_TIMING(4)
#define TWAI_TIMING_CONFIG_800KBITS() MOCK_TIMING(5)
#define TWAI_TIMING_CONFIG_500KBITS() MOCK_TIMING(8)
#define TWAI_TIMING_CONFIG_250KBITS() MOCK_TIMING(16)
#define TWAI_TIMING_CONFIG_125KBITS() MOCK_TIMING(32)
#define TWAI_TIMING_CONFIG_100KBITS() MOCK_TIMING(40)
#define TWAI_TIMING_CONFIG_50KBITS() MOCK_TIMING(80)
#define TWAI_TIMING_CONFIG_25KBITS() MOCK_TIMING(128)

struct twai_filter_config_t { int unused; };
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() {0}

struct twai_message_t
{
    uint32_t extd : 1, rtr : 1, ss : 1, self : 1, dlc_non_comp : 1, reserved : 27;
    uint32_t identifier;
    uint8_t data_length_code;
    uint8_t data[8];
};
struct twai_status_info_t { twai_state_t state; };

struct MockDriver
{
    int controller;
    twai_state_t state;
    twai_mode_t mode;
    uint32_t brp;
    size_t rxQueueLength;
    std::deque<twai_message_t> rxQueue;
    bool freed;
};
typedef MockDriver *twai_handle_t;
extern MockDriver *drivers[2];

esp_err_t twai_driver_install_v2(const twai_general_config_t *general, const twai_timing_config_t *timing,
                                 const twai_filter_config_t *filter, twai_handle_t *handle);
esp_err_t twai_driver_uninstall_v2(twai_handle_t handle);
esp_err_t twai_start_v2(twai_handle_t handle);
esp_err_t twai_stop_v2(twai_handle_t handle);
esp_err_t twai_initiate_recovery_v2(twai_handle_t handle);
esp_err_t twai_get_status_info_v2(twai_handle_t handle, twai_status_info_t *info);
esp_err_t twai_transmit_v2(twai_handle_t handle, const twai_message_t *message, TickType_t wait);
esp_err_t twai_receive_v2(twai_handle_t handle, twai_message_t *message, TickType_t wait);
inline esp_err_t twai_reconfigure_alerts_v2(twai_handle_t, uint32_t, uint32_t *) { return ESP_OK; }

//as in the real driver, these always act on controller 0
inline esp_err_t twai_driver_install(const twai_general_config_t *general, const twai_timing_config_t *timing,
                                     const twai_filter_config_t *filter)
{
    return twai_driver_install_v2(general, timing, filter, &drivers[0]);
}
inline esp_err_t twai_driver_uninstall() { return twai_driver_uninstall_v2(drivers[0]); }
inline esp_err_t twai_start() { return twai_start_v2(drivers[0]); }
inline esp_err_t twai_stop() { return twai_stop_v2(drivers[0]); }
inline esp_err_t twai_initiate_recovery() { return twai_initiate_recovery_v2(drivers[0]); }
inline esp_err_t twai_get_status_info(twai_status_info_t *info) { return twai_get_status_info_v2(drivers[0], info); }
inline esp_err_t twai_transmit(const twai_message_t *message, TickType_t wait) { return twai_transmit_v2(drivers[0], message, wait); }
inline esp_err_t twai_receive(twai_message_t *message, TickType_t wait) { return twai_receive_v2(drivers[0], message, wait); }
inline esp_err_t twai_reconfigure_alerts(uint32_t, uint32_t *) { return ESP_OK; }
