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

static bool ack(unsigned id, unsigned op, const void *data, int n, int expected)
{
    Frame f;
    if (!can_request(id, op, data, n, ACK, &f) || f.data[1] != OK) return false;
    return expected < 0 || (f.data[2] | (f.data[3]<<8)) == expected;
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
    if (!ack(id,ENTER_BOOT,&zero,1,-1)) return "引导无应答";
    DeviceInfo info;
    if (!can_describe(id,DISCOVER,0,&info) || info.app ||
        !can_identity(id,&uid) || !uid_equal(uid,r->uid)) return "引导身份不符";
    progress(r,"擦除",2);
    uint8_t msg[8];
    uint16_t size = job->length;
    memcpy(msg,&size,2);
    memcpy(msg+2,&job->crc,4);
    if (!ack(id,BEGIN_UPDATE,msg,6,0)) return "擦除失败";
    for (uint16_t off=0; off<size;) {
        unsigned len = size-off < 6 ? size-off : 6;
        memcpy(msg,&off,2);
        memset(msg+2,0xff,6);
        memcpy(msg+2,job->image+off,len);
        off += len;
        if (!ack(id,WRITE_DATA,msg,8,off)) return "数据传输失败";
        unsigned p = 3+off*92/size;
        if (p != r->progress) progress(r,"写入",p);
    }
    progress(r,"回读校验",96);
    if (!ack(id,FINISH_UPDATE,&zero,1,-1)) return "校验失败";
    progress(r,"重启",98);
    ack(id,RUN_APP,&zero,1,-1);
    vTaskDelay(pdMS_TO_TICKS(380));
    if (!can_describe(id,DISCOVER,0,&info) || !info.app || info.version != job->version ||
        !can_identity(id,&uid) || !uid_equal(uid,r->uid)) return "启动核对失败";
    r->progress = 100;
    return "完成";
}

void upgrade_batch(const Job *job, Status *status)
{
    status->results = job->count;
    for (int i = 0; i < job->count; ++i)
        status->result[i] = (Result){job->target[i], 0, "等待"};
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
    for (int i=0; i<60; ++i)
        if (ack(uid_address(uid),ENTER_BOOT,&zero,1,-1)) return true;
    return false;
}
