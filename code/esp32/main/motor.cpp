#include <stdlib.h>
#include <atomic>
using std::atomic_int;
using std::atomic_bool;
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
#include "can.h"

static QueueHandle_t jobs, motions;
static SemaphoreHandle_t lock;
static Status live, view;
static atomic_int requested;
static atomic_bool leveling=true;

bool drive_level(void){return atomic_load(&leveling);}
void set_level(bool enabled){atomic_store(&leveling,enabled);}

int drive_target(void){return atomic_load(&requested);}

bool drive_command(int target)
{
    xSemaphoreTake(lock,portMAX_DELAY);
    int phase=view.drive.phase;
    bool running=phase>=DRIVE_PREPARE && phase<=DRIVE_PARK;
    bool ok=running && (target==DRIVE_ESTOP ||
            (drive_target()>=0 && (target==DRIVE_STOP || phase==DRIVE_BALANCE)));
    if(ok)atomic_store(&requested,target);
    xSemaphoreGive(lock);
    return ok;
}
bool request_motion(MotionRequest request)
{
    xSemaphoreTake(lock,portMAX_DELAY);
    bool ok=view.drive.phase==DRIVE_BALANCE && view.drive.mobile && drive_target()>=0;
    if(ok){
        request.stamp=esp_timer_get_time();
        xQueueOverwrite(motions,&request);
    }
    xSemaphoreGive(lock);
    return ok;
}

bool take_motion(MotionRequest *request)
{
    return xQueueReceive(motions,request,0)==pdTRUE;
}
static constexpr UID empty{};

void motor_publish(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    /* 扫描期间可能刚收到新任务。保留 submit 已发布的忙状态，直到任务出队。 */
    if(!uxQueueMessagesWaiting(jobs))view=live;
    xSemaphoreGive(lock);
}

void snapshot(Status *out)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    *out = view;
    xSemaphoreGive(lock);
}

bool submit(const Job *job)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = !view.busy && xQueueSend(jobs, job, 0);
    if (ok) {
        if (job->action==DRIVE){
            xQueueReset(motions);
            atomic_store(&requested,job->profile);
            view.drive=DriveStatus{.phase=DRIVE_PREPARE};
        }
        if (job->action==EXPERIMENT) prepare_test();
        view.busy = true;
    }
    xSemaphoreGive(lock);
    return ok;
}

static int bound(UID uid)
{
    for (int i = 0; i < SLOT_COUNT; ++i)
        if (uid_equal(live.setup.binding[i], uid)) return i+1;
    return 0;
}

Device *motor_find(UID uid)
{
    for (int i = 0; i < live.count; i++)
        if (!live.devices[i].conflict && uid_equal(live.devices[i].uid, uid)) return &live.devices[i];
    return NULL;
}

static void discover(void)
{
    unsigned ids[SLOT_COUNT];
    DeviceInfo info[SLOT_COUNT];
    bool duplicate[SLOT_COUNT] = {};
    int n = 0;
    can_flush();
    uint8_t zero = 0;
    can_send(CAN_EXT(DISCOVER, BROADCAST), &zero, 1);
    Frame f;
    int64_t end = esp_timer_get_time() + 30000, left;
    while ((left=end-esp_timer_get_time()) > 0 && can_receive(&f, left)) {
        if ((f.id >> 24) != INFO || f.len != 8) continue;
        unsigned id = f.id & BROADCAST;
        int i = 0;
        while (i < n && ids[i] != id) i++;
        if (i < n) duplicate[i] = true;
        else if (n < SLOT_COUNT) {
            ids[n] = id;
            memcpy(&info[n++], f.data, 8);
        }
    }
    live.count = 0;
    for (int i = 0; i < n; i++) {
        UID uid;
        if (!can_identity(ids[i], &uid)) continue;
        Device *d = &live.devices[live.count++];
        *d = Device{uid,info[i],duplicate[i]};
        if (!d->conflict && d->info.app && d->info.slot != bound(uid))
            can_describe(ids[i], ASSIGN_SLOT, bound(uid), &d->info);
    }
    if (!live.scans) ESP_LOGI("hub","Discovered %d nodes, first %06X",live.count,live.count ? uid_address(live.devices[0].uid) : 0);
    sync_devices(&live);
    live.scans++;
}

static bool assign(UID uid, int slot)
{
    int old = bound(uid);
    Device *d = motor_find(uid);
    if (slot && (!d || !d->info.app || !uid_equal(live.setup.binding[slot-1], empty))) return false;
    if (!slot && !old) return false;
    if (d && d->info.app && (!can_describe(uid_address(uid),ASSIGN_SLOT,slot,&d->info) ||
                              d->info.slot != slot)) return false;
    if (old) live.synced[old-1]=false;
    if (slot) live.synced[slot-1]=false;
    return config_bind(&live.setup,uid,old,slot);
}

static bool tick(gptimer_handle_t timer, const gptimer_alarm_event_data_t *event, void *task)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(task),&wake);
    return wake == pdTRUE;
}

static gptimer_handle_t timer;

void period_start(void)
{
    const gptimer_config_t cfg = {
        .clk_src=GPTIMER_CLK_SRC_DEFAULT,.direction=GPTIMER_COUNT_UP,.resolution_hz=1000000
    };
    const gptimer_event_callbacks_t cb = {.on_alarm=tick};
    const gptimer_alarm_config_t alarm = {.alarm_count=2000,.flags={.auto_reload_on_alarm=true}};
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg,&timer));
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer,&cb,xTaskGetCurrentTaskHandle()));
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer,&alarm));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ulTaskNotifyTake(pdTRUE,0);
    ESP_ERROR_CHECK(gptimer_start(timer));
}

bool period_wait(void)
{
    return ulTaskNotifyTake(pdTRUE,portMAX_DELAY)==1;
}

void period_stop(void)
{
    if (!timer) return;
    gptimer_stop(timer);
    gptimer_disable(timer);
    gptimer_del_timer(timer);
    timer=NULL;
}

static void sample(void)
{
    memset(live.samples,0,sizeof live.samples);
    live.cycles = live.late = live.overrun = 0;
    live.balance=Balance{0};
    Attitude a;
    WheelHistory history={};
    balance_read(&a);
    unsigned first=a.samples;
    int signs[]={live.active[2].v[P_MECH_DIR],live.active[5].v[P_MECH_DIR]};
    live.balance.wheel_dirs=signs[0] && signs[1];
    can_flush();
    int64_t start=esp_timer_get_time();
    period_start();
    for (int i = 0; i < 1000; i++) {
        uint32_t wheel_us=esp_timer_get_time();
        ControlFrame cmd = {.sequence = uint8_t(i),.flags=WHEEL_SPEED};
        if (!can_send(CONTROL_A,&cmd,8) || !can_send(CONTROL_B,&cmd,8)) break;
        live.cycles++;
        unsigned wheels=0;
        if (!period_wait()) live.overrun++;
        Frame f;
        while (can_receive(&f, 0)) {
            unsigned slot = f.id - FEEDBACK_BASE;
            if (slot >= SLOT_COUNT || (f.len!=4 && f.len!=8)) continue;
            if ((f.data[1]>>4) != (i&15)) { live.late++; continue; }
            FeedbackFrame fb;
            memcpy(&fb,f.data,4);
            live.samples[slot]++;
            live.angle[slot] = fb.angle_seq & 4095;
            live.speed[slot] = fb.speed_centi_rad_s;
            if(wheel_slot(slot+1))wheels|=1u<<slot;
        }
        balance_read(&a);
        if(a.samples)live.balance.samples=a.samples-first;
        if(wheels==0x24)balance_step(&live.balance,&history,wheel_us,&a,live.angle,live.speed,signs,0);
    }
    live.elapsed_us = esp_timer_get_time() - start;
    period_stop();
    ESP_LOGI("can","%u groups, %u late replies, %u timer overruns",live.cycles,live.late,live.overrun);
}

static void worker(void *arg)
{
    can_init();
    Job j;
    discover();
    live.message = "就绪";
    motor_publish();
    for (;;) {
        if (!xQueueReceive(jobs,&j,pdMS_TO_TICKS(2000))) {
            discover();
            motor_publish();
            continue;
        }
        if(j.action==DRIVE)live.drive=DriveStatus{.phase=DRIVE_PREPARE,.park_after_s=j.park_after_s,.align_only=j.align_only};
        live.busy = true;
        live.message = "处理中";
        motor_publish();
        can_flush();
        switch (j.action) {
        case BIND:
            live.message = assign(j.target[0],j.slot) ? "已保存位置" : "绑定失败，请检查设备和位置";
            memset(live.samples,0,sizeof live.samples);
            live.cycles = live.elapsed_us = live.late = live.overrun = 0;
            break;
        case BLINK: {
            Device *d = motor_find(j.target[0]);
            live.message = d && d->info.app && can_describe(uid_address(d->uid),IDENTIFY,0,&d->info)
                ? "指示灯闪烁 3 秒" : "设备没有应答";
            break;
        }
        case UPDATE:
            upgrade_batch(&j, &live);
            free(j.image);
            break;
        case DRIVE:
            drive_run(&live);
            break;
        case SAMPLE:
            drive_check_idle(&live.drive);
            sample();
            live.message = live.cycles == 1000 ? "零电压测试完成" : "发送超时";
            break;
        case RECOVER:
            live.message = "等待进入引导，请在 9 秒内重启目标板";
            motor_publish();
            live.message = recover(j.target[0]) ? "已请求停留在引导" : "引导没有应答";
            break;
        case EXPERIMENT:
            experiment(&live,&j);
            break;
        case APPLY: case READ_BACK: case SAVE: case RESTORE: case IMPORT:
            live.message = configure(&live,&j) ?
                (j.action==SAVE || j.action==IMPORT ? "参数已保存" : "参数回读一致") :
                "参数操作失败，请检查绑定、固件和回读";
            break;
        case SCAN:
            live.message = "扫描完成";
            break;
        }
        discover();
        live.busy = false;
        motor_publish();
    }
}

void motor_init(void)
{
    balance_start();
    lock = xSemaphoreCreateMutex();
    jobs = xQueueCreate(1,sizeof(Job));
    motions = xQueueCreate(1,sizeof(MotionRequest));
    config_load(&live.setup);
    xTaskCreatePinnedToCore(worker, "can", 12288, NULL, 22, NULL, 1);
}
