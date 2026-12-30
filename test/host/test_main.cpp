//Runs the library against a simulated TWAI driver and FreeRTOS. Started by run_tests.py.
//
//Nothing runs concurrently here. The tasks are only recorded when they get created, and a test runs one by hand with
//runTask(). The mock reports misuse that would crash or corrupt memory on the real hardware, see misuse().

//the standard headers have to come before the defines below
#include "Arduino.h"
#include <cstdarg>
#include <functional>
#include <memory>
#include <new>
#include <sstream>

//the sources are included here to get at the members that aren't public
#define private public
#define protected public
#include "esp32_can_builtin.cpp"
#include "can_common.cpp"
#undef private
#undef protected
#undef printf

//---- mock state, reset before each test ----
struct StopTask {}; //thrown to get out of the endless loop of a task

SerialMock Serial;
int criticalDepth = 0;
MockDriver *drivers[2];
std::vector<MockTask *> tasks;
MockTask loopTask = {nullptr, nullptr, "loopTask", false};
TaskHandle_t currentTask = &loopTask;
std::function<void()> onDelay;      //called for every delay, to let something happen meanwhile
int delaysLeft = -1;                //runTask() stops the task after this many delays
int failTaskCreate = 0;             //make the nth task creation from now fail
int failQueueCreate = 0;            //same for queues
bool failDriverStart = false;
bool readyWhenRxTaskCreated = false;

std::string firstMisuse;
std::string firstFailure;

void misuse(const char *what) { if (firstMisuse.empty()) firstMisuse = what; }
#define CHECK(condition) do { if (!(condition) && firstFailure.empty()) firstFailure = #condition; } while (0)

//---- Arduino and FreeRTOS ----
int mockPrintf(const char *, ...)
{
    if (criticalDepth) misuse("printf in a critical section");
    return 0;
}

void delay(uint32_t) { if (onDelay) onDelay(); }

void vTaskDelay(TickType_t)
{
    if (criticalDepth) misuse("delay in a critical section");
    if (onDelay) onDelay();
    if (delaysLeft >= 0 && delaysLeft-- == 0) throw StopTask();
}

BaseType_t xTaskCreate(TaskFunction_t function, const char *name, int, void *arg, int, TaskHandle_t *handle)
{
    if (failTaskCreate && --failTaskCreate == 0) return pdFALSE;
    MockTask *task = new MockTask{function, arg, name, false};
    tasks.push_back(task);
    if (handle) *handle = task;
    if (function == &ESP32CAN::task_LowLevelRX) readyWhenRxTaskCreated = ((ESP32CAN *)arg)->readyForTraffic;
    return pdPASS;
}

void vTaskDelete(TaskHandle_t task)
{
    if (!task) return;
    if (task->deleted) misuse("task deleted twice");
    task->deleted = true;
}

TaskHandle_t xTaskGetCurrentTaskHandle() { return currentTask; }

bool usable(QueueHandle_t queue)
{
    if (!queue) misuse("NULL queue used");
    else if (queue->deleted) misuse("deleted queue used");
    return queue && !queue->deleted;
}

QueueHandle_t xQueueCreate(int length, int itemSize)
{
    if (failQueueCreate && --failQueueCreate == 0) return nullptr;
    return new MockQueue{(size_t)length, (size_t)itemSize, {}, false};
}

void vQueueDelete(QueueHandle_t queue) { if (usable(queue)) queue->deleted = true; }

BaseType_t xQueueSend(QueueHandle_t queue, const void *item, TickType_t)
{
    if (!usable(queue) || queue->items.size() >= queue->length) return pdFALSE;
    queue->items.emplace_back((const char *)item, (const char *)item + queue->itemSize);
    return pdTRUE;
}

BaseType_t xQueueReceive(QueueHandle_t queue, void *item, TickType_t)
{
    if (!usable(queue) || queue->items.empty()) return pdFALSE;
    memcpy(item, queue->items.front().data(), queue->itemSize);
    queue->items.pop_front();
    return pdTRUE;
}

unsigned uxQueueMessagesWaiting(QueueHandle_t queue) { return usable(queue) ? (unsigned)queue->items.size() : 0; }

//---- TWAI driver, with the same state checks as the real one ----
#define CHECK_HANDLE(handle) \
    if (!handle) return ESP_ERR_INVALID_ARG; \
    if (handle->freed) { misuse("freed driver used"); return ESP_ERR_INVALID_STATE; }

esp_err_t twai_driver_install_v2(const twai_general_config_t *general, const twai_timing_config_t *timing,
                                 const twai_filter_config_t *, twai_handle_t *handle)
{
    if (drivers[general->controller_id]) return ESP_ERR_INVALID_STATE;
    MockDriver *driver = new MockDriver{general->controller_id, TWAI_STATE_STOPPED, general->mode, timing->brp,
                                        general->rx_queue_len, {}, false};
    drivers[general->controller_id] = driver;
    *handle = driver;
    return ESP_OK;
}

esp_err_t twai_driver_uninstall_v2(twai_handle_t handle)
{
    CHECK_HANDLE(handle);
    if (handle->state != TWAI_STATE_STOPPED && handle->state != TWAI_STATE_BUS_OFF) return ESP_ERR_INVALID_STATE;
    for (MockTask *task : tasks)
    {
        if (task->deleted || task->function != &ESP32CAN::task_LowLevelRX) continue;
        if (((ESP32CAN *)task->arg)->twai_general_cfg.controller_id == handle->controller)
            misuse("driver freed while an RX task waits on it");
    }
    drivers[handle->controller] = nullptr;
    handle->freed = true;
    return ESP_OK;
}

esp_err_t twai_start_v2(twai_handle_t handle)
{
    CHECK_HANDLE(handle);
    if (failDriverStart || handle->state != TWAI_STATE_STOPPED) return ESP_ERR_INVALID_STATE;
    handle->state = TWAI_STATE_RUNNING;
    return ESP_OK;
}

esp_err_t twai_stop_v2(twai_handle_t handle)
{
    CHECK_HANDLE(handle);
    if (handle->state != TWAI_STATE_RUNNING) return ESP_ERR_INVALID_STATE;
    handle->state = TWAI_STATE_STOPPED;
    return ESP_OK;
}

esp_err_t twai_initiate_recovery_v2(twai_handle_t handle)
{
    CHECK_HANDLE(handle);
    if (handle->state != TWAI_STATE_BUS_OFF) return ESP_ERR_INVALID_STATE;
    handle->state = TWAI_STATE_RECOVERING;
    return ESP_OK;
}

esp_err_t twai_get_status_info_v2(twai_handle_t handle, twai_status_info_t *info)
{
    CHECK_HANDLE(handle);
    info->state = handle->state;
    return ESP_OK;
}

esp_err_t twai_transmit_v2(twai_handle_t handle, const twai_message_t *message, TickType_t)
{
    CHECK_HANDLE(handle);
    if (message->data_length_code > 8) return ESP_ERR_INVALID_ARG;
    if (handle->mode == TWAI_MODE_LISTEN_ONLY) return ESP_ERR_NOT_SUPPORTED;
    return handle->state == TWAI_STATE_RUNNING ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t twai_receive_v2(twai_handle_t handle, twai_message_t *message, TickType_t ticks)
{
    CHECK_HANDLE(handle);
    if (handle->rxQueue.empty())
    {
        vTaskDelay(ticks);
        return ESP_ERR_TIMEOUT;
    }
    *message = handle->rxQueue.front();
    handle->rxQueue.pop_front();
    return ESP_OK;
}

//---- helpers ----
struct FreeCan { void operator()(ESP32CAN *can) { can->~ESP32CAN(); free(can); } };
typedef std::unique_ptr<ESP32CAN, FreeCan> Can;

//zeroed memory, just like the global objects of the library have
Can makeCan(int bus = 0) { return Can(new (calloc(1, sizeof(ESP32CAN))) ESP32CAN(GPIO_NUM_16, GPIO_NUM_17, bus)); }

int rxTasks()
{
    int count = 0;
    for (MockTask *task : tasks) if (!task->deleted && task->function == &ESP32CAN::task_LowLevelRX) count++;
    return count;
}

void runTask(TaskFunction_t function, ESP32CAN &can, int delays)
{
    int outer = delaysLeft;
    delaysLeft = delays;
    try { function(&can); } catch (StopTask &) {}
    delaysLeft = outer;
}

twai_message_t message(uint32_t id, uint8_t firstByte = 0)
{
    twai_message_t result = {};
    result.identifier = id;
    result.data_length_code = 8;
    result.data[0] = firstByte;
    return result;
}

CAN_FRAME frameToSend()
{
    CAN_FRAME frame;
    frame.id = 0x7DF;
    frame.length = 8;
    return frame;
}

bool canSend(ESP32CAN &can)
{
    CAN_FRAME frame = frameToSend();
    return can.sendFrame(frame);
}

class TestListener : public CANListener
{
public:
    int count = 0;
    int lastMailbox = -99;
    void gotFrame(CAN_FRAME *, int mailbox) { count++; lastMailbox = mailbox; }
};

//---- tests ----
struct Test { const char *name; std::function<void()> run; };

std::vector<Test> tests = {
    {"begin() creates one RX task that can receive right away", [] {
        Can can = makeCan();
        CHECK(can->begin(500000) == 500000);
        CHECK(rxTasks() == 1);
        CHECK(readyWhenRxTaskCreated);
        CHECK(drivers[0] && drivers[0]->state == TWAI_STATE_RUNNING);
    }},
    {"begin() again and set_baudrate() restart cleanly", [] {
        Can can = makeCan();
        can->begin(500000);
        CHECK(can->begin(250000) == 250000);
        CHECK(can->set_baudrate(125000) == 125000);
        CHECK(rxTasks() == 1);
        CHECK(drivers[0] && drivers[0]->brp == 32);
    }},
    {"unsupported speed returns 0 and can be retried", [] {
        Can can = makeCan();
        CAN_FRAME frame;
        can->begin(500000);
        CHECK(can->begin(123) == 0);
        CHECK(!can->rx_avail());
        CHECK(can->available() == 0);
        CHECK(!can->read(frame));
        CHECK(!canSend(*can));
        CHECK(can->begin(500000) == 500000);
        CHECK(canSend(*can));
    }},
    {"everything is safe to call after disable()", [] {
        Can can = makeCan();
        CAN_FRAME frame;
        can->begin(500000);
        can->disable();
        can->disable();
        CHECK(can->available() == 0);
        CHECK(!can->read(frame));
        runTask(&ESP32CAN::CAN_WatchDog_Builtin, *can, 3);
        CHECK(rxTasks() == 0);
        can->enable();
        CHECK(canSend(*can));
        CHECK(rxTasks() == 1);
    }},
    {"sendFrame() reports failures", [] {
        Can can = makeCan();
        can->begin(500000);
        CHECK(canSend(*can));
        CAN_FRAME tooLong = frameToSend();
        tooLong.length = 9;
        CHECK(!can->sendFrame(tooLong));
        if (drivers[0]) drivers[0]->state = TWAI_STATE_BUS_OFF;
        CHECK(!canSend(*can));
    }},
    {"watchdog recovers from bus-off", [] {
        Can can = makeCan();
        can->begin(500000);
        drivers[0]->state = TWAI_STATE_BUS_OFF;
        int delays = 0;
        onDelay = [&] { if (++delays == 3) drivers[0]->state = TWAI_STATE_STOPPED; }; //the recovery is done
        runTask(&ESP32CAN::CAN_WatchDog_Builtin, *can, 5);
        CHECK(drivers[0]->state == TWAI_STATE_RUNNING);
        CHECK(canSend(*can));
    }},
    {"begin() waits for a bus-off recovery to end", [] {
        Can can = makeCan();
        can->begin(500000);
        drivers[0]->state = TWAI_STATE_RECOVERING;
        int delays = 0;
        onDelay = [&] { if (++delays == 3 && drivers[0]) drivers[0]->state = TWAI_STATE_STOPPED; };
        CHECK(can->begin(250000) == 250000);
        CHECK(drivers[0] && drivers[0]->brp == 16);
        CHECK(rxTasks() == 1);
    }},
    {"begin() fails on a stuck bus, which still recovers later", [] {
        Can can = makeCan();
        can->begin(500000);
        MockDriver *driver = drivers[0];
        driver->state = TWAI_STATE_BUS_OFF;
        int delays = 0;
        std::function<void()> steps = [&] {
            delays++;
            if (delays == 2) //the watchdog has started the recovery by now
            {
                int outer = delaysLeft;
                delaysLeft = -1;
                onDelay = nullptr;
                CHECK(can->begin(250000) == 0);
                CHECK(can->beginAutoSpeed() == 0);
                CHECK(can->available() == 0);
                delaysLeft = outer;
            }
            if (delays == 4) driver->state = TWAI_STATE_STOPPED;
        };
        std::function<void()> hook = [&] { steps(); onDelay = hook; };
        onDelay = hook;
        runTask(&ESP32CAN::CAN_WatchDog_Builtin, *can, 6);
        CHECK(!driver->freed);
        CHECK(driver->state == TWAI_STATE_RUNNING);
        CHECK(rxTasks() == 1);
    }},
    {"watchdog leaves the driver alone during disable()", [] {
        Can can = makeCan();
        can->begin(500000);
        bool busy = false;
        onDelay = [&] {
            if (busy) return;
            busy = true;
            runTask(&ESP32CAN::CAN_WatchDog_Builtin, *can, 3);
        };
        can->disable();
        CHECK(drivers[0] == nullptr);
    }},
    {"reconfiguring from a callback is refused", [] {
        Can can = makeCan();
        can->begin(500000);
        currentTask = can->task_CAN_handler;
        CHECK(can->set_baudrate(250000) == 0);
        currentTask = &loopTask;
        CHECK(canSend(*can));
        CHECK(can->set_baudrate(250000) == 250000);
    }},
    {"begin() cleans up if the driver doesn't start", [] {
        Can can = makeCan();
        failDriverStart = true;
        CHECK(can->begin(500000) == 0);
        CHECK(!drivers[0]);
        CHECK(rxTasks() == 0);
        failDriverStart = false;
        CHECK(can->begin(500000) == 500000);
    }},
    {"begin() cleans up if a task can't be created", [] {
        Can can = makeCan();
        failTaskCreate = 3; //watchdog, callbacks, RX
        CHECK(can->begin(500000) == 0);
        CHECK(!drivers[0]);
        CHECK(rxTasks() == 0);
        CHECK(can->begin(500000) == 500000);
    }},
    {"begin() cleans up if a queue can't be created", [] {
        Can can = makeCan();
        failQueueCreate = 2;
        CHECK(can->begin(500000) == 0);
        CHECK(!drivers[0]);
        CHECK(can->begin(500000) == 500000);
    }},
    {"beginAutoSpeed() finds the speed", [] {
        Can can = makeCan();
        can->begin(250000);
        onDelay = [&] { can->cyclesSinceTraffic = (drivers[0] && drivers[0]->brp == 8) ? 0 : 3; };
        CHECK(can->beginAutoSpeed() == 500000);
        CHECK(drivers[0] && drivers[0]->mode == TWAI_MODE_NORMAL);
        CHECK(rxTasks() == 1);
    }},
    {"a failed beginAutoSpeed() doesn't leave it in listen only mode", [] {
        Can can = makeCan();
        onDelay = [&] { can->cyclesSinceTraffic = 3; };
        CHECK(can->beginAutoSpeed() == 0);
        CHECK(!drivers[0]);
        CHECK(rxTasks() == 0);
        CHECK(can->begin(500000) == 500000);
        CHECK(drivers[0] && drivers[0]->mode == TWAI_MODE_NORMAL);
        CHECK(canSend(*can));
    }},
    {"a failed beginAutoSpeed() keeps a listen only mode set by the user", [] {
        Can can = makeCan();
        can->setListenOnlyMode(true);
        onDelay = [&] { can->cyclesSinceTraffic = 3; };
        CHECK(can->beginAutoSpeed() == 0);
        can->begin(500000);
        CHECK(drivers[0] && drivers[0]->mode == TWAI_MODE_LISTEN_ONLY);
    }},
    {"listen only mode can be set before begin() and cleared after it", [] {
        Can can = makeCan();
        can->setListenOnlyMode(true);
        can->begin(500000);
        CHECK(drivers[0]->mode == TWAI_MODE_LISTEN_ONLY);
        CHECK(!canSend(*can));
        can->setListenOnlyMode(false);
        CHECK(canSend(*can));
        CHECK(rxTasks() == 1);
    }},
    {"a burst of 32 frames is received without losing any", [] {
        Can can = makeCan();
        can->begin(500000);
        can->watchFor(0x7E8);
        MockDriver *driver = drivers[0];
        for (int i = 0; i < 32; i++) //the driver drops what doesn't fit while the RX task has to wait
            if (driver->rxQueue.size() < driver->rxQueueLength) driver->rxQueue.push_back(message(0x7E8, i));
        runTask(&ESP32CAN::task_LowLevelRX, *can, 0);
        CHECK(can->available() == 32);
        CAN_FRAME frame;
        for (int i = 0; i < 32; i++) CHECK(can->read(frame) && frame.id == 0x7E8 && frame.data.byte[0] == i);
    }},
    {"the default constructor uses the same driver queue size", [] {
        Can can(new (calloc(1, sizeof(ESP32CAN))) ESP32CAN());
        can->begin(500000);
        CHECK(drivers[0]->rxQueueLength == 32);
    }},
    {"frames that match no filter are ignored", [] {
        Can can = makeCan();
        can->begin(500000);
        can->watchFor(0x7E8);
        twai_message_t other = message(0x123);
        CHECK(!can->processFrame(other));
        CHECK(can->available() == 0);
    }},
    {"a general listener handler gets the frame", [] {
        Can can = makeCan();
        TestListener listener;
        can->begin(500000);
        can->watchFor(0x7E8);
        can->attachObj(&listener);
        listener.setGeneralHandler();
        twai_message_t reply = message(0x7E8);
        CHECK(can->processFrame(reply));
        runTask(&ESP32CAN::task_CAN, *can, 3);
        CHECK(listener.count == 1);
        CHECK(listener.lastMailbox == -1);
        CHECK(can->available() == 0);
    }},
    {"a mailbox listener handler gets the frame and its mailbox", [] {
        Can can = makeCan();
        TestListener listener;
        can->begin(500000);
        can->watchFor(0x123);
        can->watchFor(0x7E8);
        can->attachObj(&listener);
        listener.setCallback(1);
        listener.setGeneralHandler();
        twai_message_t reply = message(0x7E8);
        can->processFrame(reply);
        runTask(&ESP32CAN::task_CAN, *can, 3);
        CHECK(listener.count == 1);
        CHECK(listener.lastMailbox == 1);
    }},
    {"a listener without handlers leaves the frame to read()", [] {
        Can can = makeCan();
        TestListener listener;
        can->begin(500000);
        can->watchFor(0x7E8);
        can->attachObj(&listener);
        twai_message_t reply = message(0x7E8);
        can->processFrame(reply);
        CHECK(can->available() == 1);
        CHECK(listener.count == 0);
    }},
#ifndef MOCK_OLD_IDF
    {"starting and stopping CAN1 leaves CAN0 alone", [] {
        Can can0 = makeCan(0), can1 = makeCan(1);
        can0->begin(500000);
        MockDriver *driver0 = drivers[0];
        CHECK(can1->begin(250000) == 250000);
        CHECK(can1->begin(125000) == 125000);
        can1->disable();
        CHECK(!drivers[1]);
        CHECK(drivers[0] == driver0 && !driver0->freed && driver0->state == TWAI_STATE_RUNNING);
        CHECK(canSend(*can0));
    }},
    {"the tasks have readable names", [] {
        Can can = makeCan(1);
        can->begin(500000);
        std::string names;
        for (MockTask *task : tasks) names += task->name + " ";
        CHECK(names == "CAN_WD_BI_CAN1 CAN_RX_CAN1 CAN_LORX_CAN1 ");
    }},
#endif
};

//Without arguments this prints the number of tests, otherwise it runs the test with the given number.
//Each test gets its own process, so that a crash only fails that test.
int main(int argc, char **argv)
{
    if (argc < 2)
    {
        printf("%d\n", (int)tests.size());
        return 0;
    }
    setvbuf(stdout, nullptr, _IONBF, 0);
    Test &test = tests.at(atoi(argv[1]));
    printf("%s", test.name);
    test.run();
    if (criticalDepth) misuse("critical section not left");
    if (!firstFailure.empty()) printf("\n      failed: %s", firstFailure.c_str());
    if (!firstMisuse.empty()) printf("\n      misuse: %s", firstMisuse.c_str());
    printf("\n");
    return firstFailure.empty() && firstMisuse.empty() ? 0 : 1;
}
