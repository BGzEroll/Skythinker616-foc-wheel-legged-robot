#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "can.h"

bool image_ok(Job *j)
{
    const uint32_t *v = (const uint32_t *)j->image;
    j->version = v[8];
    unsigned entry = v[1]&~1u;
    return v[0]>0x20000000 && v[0]<=0x200027f8 && !(v[0]&7) &&
           (v[1]&1) && entry>=0x08000808 && entry<=0x08000800+j->length-2 &&
           v[7]==APP_MAGIC && j->version && j->version<=65535 &&
           can_crc32(j->image,j->length)==j->crc;
}

/* 正值原样保留 STM32 状态，负值表示主板未收到预期应答。 */
enum { NO_ACK = -1, ACK_OFFSET_MISMATCH = -2 };

static bool ack(Result *r, unsigned op, const void *data, int n, int expected)
{
    Frame f;
    if (!can_request(uid_address(r->uid), op, data, n, ACK, &f)) {
        r->error = NO_ACK;
        return false;
    }
    r->received = f.data[2] | (f.data[3] << 8);
    r->error = f.data[1];
    if (r->error == OK && expected >= 0 && r->received != expected)
        r->error = ACK_OFFSET_MISMATCH;
    return r->error == OK;
}

static void progress(Result *r, const char *phase, unsigned pct)
{
    r->phase = phase;
    r->progress = pct;
    motor_publish();
}

static const char *upgrade(const Job *job, Result *r)
{
    unsigned id = uid_address(r->uid);
    UID uid;
    if (!motor_find(r->uid) || !can_identity(id,&uid) || !uid_equal(uid,r->uid)) return "身份核对失败";
    uint8_t zero = 0;
    progress(r,"进入引导",1);
    if (!ack(r,ENTER_BOOT,&zero,1,-1)) return "引导无应答";
    DeviceInfo info;
    if (!can_describe(id,DISCOVER,0,&info) || info.app ||
        !can_identity(id,&uid) || !uid_equal(uid,r->uid)) return "引导身份不符";
    progress(r,"擦除",2);
    uint8_t msg[8];
    uint16_t size = job->length;
    memcpy(msg,&size,2);
    memcpy(msg+2,&job->crc,4);
    if (!ack(r,BEGIN_UPDATE,msg,6,0)) return "擦除失败";
    for (uint16_t off=0; off<size;) {
        unsigned len = size-off < 6 ? size-off : 6;
        memcpy(msg,&off,2);
        memset(msg+2,0xff,6);
        memcpy(msg+2,job->image+off,len);
        if (!ack(r, WRITE_DATA, msg, 8, off + len)) {
            r->offset = off;
            return "数据传输失败";
        }
        off += len;
        unsigned p = 3+off*92/size;
        if (p != r->progress) progress(r,"写入",p);
    }
    progress(r,"回读校验",96);
    if (!ack(r,FINISH_UPDATE,&zero,1,-1)) return "校验失败";
    progress(r,"重启",98);
    if (!ack(r, RUN_APP, &zero, 1, -1) && r->error != NO_ACK) return "启动被拒绝";
    /* 复位时最后一帧可能丢失，以启动后的身份和版本核对为准。 */
    vTaskDelay(pdMS_TO_TICKS(380));
    if (!can_describe(id,DISCOVER,0,&info) || !info.app || info.version != job->version ||
        !can_identity(id,&uid) || !uid_equal(uid,r->uid)) return "启动核对失败";
    r->error = OK;
    r->progress = 100;
    return "完成";
}

void upgrade_batch(const Job *job, Status *status)
{
    status->results = job->count;
    for (int i = 0; i < job->count; ++i)
        status->result[i] = (Result){.uid=job->target[i], .phase="等待", .offset=-1, .received=-1};
    status->message = "正在升级";
    motor_publish();
    int ok = 0;
    for (int i = 0; i < job->count; ++i) {
        Result *r = &status->result[i];
        r->phase = upgrade(job, r);
        ok += r->progress == 100;
        motor_publish();
    }
    status->message = ok == job->count ? "升级完成" : "升级有失败项";
}

bool recover(UID uid)
{
    uint8_t zero = 0;
    Result reply = {.uid=uid};
    for (int i=0; i<60; ++i)
        if (ack(&reply, ENTER_BOOT, &zero, 1, -1)) return true;
    return false;
}
