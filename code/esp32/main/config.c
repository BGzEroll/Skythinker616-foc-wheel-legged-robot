#include <stdio.h>
#include "nvs_flash.h"
#include "hub.h"

static nvs_handle_t store;

void config_init(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(nvs_open("motors", NVS_READWRITE, &store));
}

/* 仅用于首次从旧版 slots 迁移及与现有 LQR 基线比较。 */
static const UID wheels[] = {
    {{0x05d9ff39,0x39375746,0x43065522}},
    {{0x05d9ff33,0x38305450,0x43235770}}
};

static Params defaults(UID uid)
{
    Params p={.v={[P_POLES]=7,[P_PLL]=450,[P_SF]=3,[P_LEAD]=200,
        [P_DELTA]=1000,[P_IMAX]=923,[P_UMAX]=923,[P_VMAX]=4000}};
    bool right=uid_equal(uid,wheels[1]);
    if (right || uid_equal(uid,wheels[0])) {
        p.v[P_DIR]=right ? 1 : -1;
        p.v[P_ZERO]=right ? 49791 : 43846;
        p.v[P_KP]=right ? 44 : 38;
        p.v[P_KI]=right ? 1000 : 1200;
        p.v[P_RES]=2800;
        p.v[P_IND]=900;
    }
    return p;
}

bool matches_lqr(int slot, UID uid, const Params *p)
{
    Params ref=defaults(uid);
    /* 安装方向和机械零点不会改变单轮速度响应。 */
    ref.v[P_MECH_DIR]=p->v[P_MECH_DIR];
    ref.v[P_MECH_ZERO]=p->v[P_MECH_ZERO];
    return wheel_slot(slot) && uid_equal(uid,wheels[slot==6]) && !memcmp(&ref,p,sizeof ref);
}

bool config_save(const Setup *s)
{
    return nvs_set_blob(store,"setup1",s,sizeof *s)==ESP_OK && nvs_commit(store)==ESP_OK;
}

void config_load(Setup *s)
{
    size_t size=sizeof *s;
    if (nvs_get_blob(store,"setup1",s,&size)==ESP_OK) return;
    size=sizeof s->binding;
    nvs_get_blob(store,"slots",s->binding,&size);
    for (int i=0;i<SLOT_COUNT;i++) s->saved[i]=defaults(s->binding[i]);
    ESP_ERROR_CHECK(config_save(s) ? ESP_OK : ESP_FAIL);
}

/* 解绑保留电机记录，安装方向与机械零点必须随位置重新确定。 */
bool config_bind(Setup *s, UID uid, int old, int slot)
{
    Setup next=*s;
    struct { UID uid; Params p; } record={uid,defaults(uid)};
    char key[12];
    snprintf(key,sizeof key,"m1%06x",uid_address(uid));
    if (old) {
        record.p=s->saved[old-1];
        record.p.v[P_MECH_DIR]=record.p.v[P_MECH_ZERO]=0;
        if (nvs_set_blob(store,key,&record,sizeof record)!=ESP_OK) return false;
        next.binding[old-1]=(UID){0};
        next.saved[old-1]=defaults(next.binding[old-1]);
    } else {
        size_t n=sizeof record;
        if (nvs_get_blob(store,key,&record,&n)!=ESP_OK || !uid_equal(record.uid,uid))
            record.p=defaults(uid);
    }
    if (slot) {
        next.binding[slot-1]=uid;
        next.saved[slot-1]=record.p;
    }
    if (!config_save(&next)) return false;
    *s=next;
    return true;
}
