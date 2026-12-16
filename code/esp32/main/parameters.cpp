#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "can.h"

static bool request(unsigned id, int op, unsigned key, int32_t *value)
{
    static uint8_t sequence;
    ParamFrame req={uint8_t(op),++sequence,uint16_t(key),*value};
    Frame f;
    if (!can_request(id,PARAM_REQ,&req,8,PARAM_REPLY,&f) || f.data[0]!=op) return false;
    memcpy(value,f.data+4,4);
    return true;
}

static bool available(Device *d, int i)
{
    return d && d->info.app && d->info.slot==i+1 && (d->info.flags&255)==PARAM_SCHEMA;
}

bool transfer_params(Status *s, int i, const Params *write)
{
    s->synced[i]=false;
    UID uid=s->setup.binding[i];
    Device *d=motor_find(uid);
    if (!available(d,i)) return false;
    unsigned id=uid_address(uid);
    if (write) {
        Params buf=*write;
        for (int k=0;k<PARAM_COUNT;k++)
            if (!request(id,PARAM_WRITE,k,&buf.v[k])) return false;
        int32_t crc=can_crc32(write,sizeof *write);
        if (!request(id,PARAM_APPLY,PARAM_SCHEMA,&crc)) return false;
        vTaskDelay(pdMS_TO_TICKS(3));  /* 等待 AS5600 重配 */
    }
    Params read={};
    for (int k=0;k<PARAM_COUNT;k++)
        if (!request(id,PARAM_READ,k,&read.v[k])) return false;
    int32_t crc=0;
    if (!request(id,PARAM_CRC,0,&crc) || (uint32_t)crc!=can_crc32(&read,sizeof read) ||
        (write && memcmp(&read,write,sizeof read))) return false;
    s->active[i]=read;
    s->synced[i]=true;
    return true;
}

void sync_devices(Status *s)
{
    for (int i=0;i<SLOT_COUNT;i++) {
        Device *d=motor_find(s->setup.binding[i]);
        if (!available(d,i)) s->synced[i]=false;
        else if (!s->synced[i] || !(d->info.flags&PARAM_READY))
            transfer_params(s,i,&s->setup.saved[i]);
    }
}

bool configure(Status *s, const Job *j)
{
    Setup next=s->setup;
    if (j->action==IMPORT) {
        /* 只向同 UID 的板写入。允许空主控从整车备份恢复。 */
        for (int i=0;i<SLOT_COUNT;i++) {
            UID u=j->setup.binding[i];
            if (!uid_equal(next.binding[i],UID{}) && !uid_equal(next.binding[i],u)) return false;
            if (uid_equal(u,UID{})) continue;
            Device *d=motor_find(u);
            if (!d || !d->info.app || (d->info.flags&255)!=PARAM_SCHEMA) return false;
        }
        s->setup=j->setup;
        for (int i=0;i<SLOT_COUNT;i++) {
            UID u=s->setup.binding[i];
            if (uid_equal(u,UID{})) continue;
            Device *d=motor_find(u);
            if (d->info.slot!=i+1 && !can_describe(uid_address(u),ASSIGN_SLOT,i+1,&d->info)) goto revert;
            if (!transfer_params(s,i,&s->setup.saved[i])) goto revert;
        }
        if (config_save(&s->setup)) return true;
    revert:
        s->setup=next;
        memset(s->synced,0,sizeof s->synced); /* 紧接的 discover 恢复已保存组 */
        return false;
    }
    int i=j->slot-1;
    if (!uid_equal(j->target[0],s->setup.binding[i])) return false;
    if (j->action==RESTORE) return transfer_params(s,i,&next.saved[i]);
    if (j->action==APPLY) return transfer_params(s,i,&j->setup.saved[i]);
    if (!transfer_params(s,i,NULL)) return false;
    if (j->action==READ_BACK) return true;
    next.saved[i]=s->active[i];
    if (!config_save(&next)) return false;
    s->setup=next;
    return true;
}
