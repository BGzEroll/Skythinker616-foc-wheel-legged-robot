#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "lwip/sockets.h"
#include "esp_app_desc.h"
#include "hub.h"
#include "cJSON.h"

static Status s;

extern const char index_html[] asm("_binary_index_html_start");
extern const char style_css[] asm("_binary_style_css_start");
extern const char app_js[] asm("_binary_app_js_start");

typedef struct {
    const char *type;
    const char *body;
} Asset;

static esp_err_t page(httpd_req_t *r)
{
    auto *asset = static_cast<const Asset *>(r->user_ctx);
    httpd_resp_set_type(r, asset->type);
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, asset->body);
}

#define UID_FMT "%08lX%08lX%08lX"
#define WORDS(u) (u).word[0],(u).word[1],(u).word[2]

/* HTTP 和 WebSocket 共用 httpd 任务，文本字段全部由固件提供。 */
static esp_err_t status(httpd_req_t *r)
{
    static char json[8192];
    snapshot(&s);
    char *p = json;
    p += sprintf(p,"{\"firmware\":\"%s\",\"busy\":%d,\"message\":\"%s\",\"scans\":%u,\"devices\":[",
                 esp_app_get_description()->version,s.busy,s.message ? s.message : "启动中",s.scans);
    for (int i=0;i<s.count;i++) {
        Device *d = &s.devices[i];
        DeviceInfo v = d->info;
        p += sprintf(p,"%s{\"uid\":\"" UID_FMT "\",\"id\":\"%06lX\",\"app\":%u,"
                     "\"slot\":%u,\"version\":%u,\"boot\":%u,\"conflict\":%d}",
                     i ? "," : "",WORDS(d->uid),device_address(&d->uid),
                     v.app,v.slot,v.version,v.boot,d->conflict);
    }
    Balance *b=&s.balance;
    Attitude imu;
    balance_read(&imu);
    p += sprintf(p,"],\"balance\":{\"id\":%u,\"samples\":%u,\"evaluations\":%u,"
                 "\"pitch_deg\":%.3f,\"roll_deg\":%.3f,\"rate_dps\":%.3f,\"bias_dps\":%.3f,"
                 "\"accel_g\":%.4f,\"preview_rad_s\":%.3f,\"wheel_dirs\":%d,"
                 "\"imu_hz\":%d,\"seq\":%u,\"stamp_us\":%lu,\"q\":[%.7f,%.7f,%.7f,%.7f]},",
                 imu.samples?0x68u:0u,b->samples,b->evaluations,
                 imu.pitch*57.29578,imu.roll*57.29578,imu.rate*57.29578,imu.bias[1]*57.29578,
                 imu.accel_norm,b->reference,b->wheel_dirs,IMU_HZ,imu.samples,(unsigned long)imu.stamp,
                 imu.q[0],imu.q[1],imu.q[2],imu.q[3]);
    const DriveStatus *d=&s.drive;
    p += sprintf(p,"\"drive\":{\"phase\":%d,\"target\":%d,\"left_mm\":%.2f,\"right_mm\":%.2f,"
                 "\"level\":%s,\"weight\":%.3f,\"trim_deg\":%.3f,\"swing_deg\":%.3f,\"diff_mm\":%.3f,\"wheel\":%.2f,"
                 "\"peak_rad_s\":%.2f,\"peak_slot\":%d,\"mean_peak_rad_s\":%.3f,\"ticks\":%u,\"overruns\":%u,\"enabled\":%d,\"off\":%s,",
                 d->phase,d->target,d->mm[0],d->mm[1],drive_level()?"true":"false",d->weight,
                 d->trim_deg,d->swing_deg,d->diff_mm,d->wheel,d->peak_speed*.01,d->peak_slot,d->peak_mean*.002,
                 d->ticks,d->overruns,d->enabled,d->off?"true":"false");
    constexpr float deg=57.29578f;
    p += sprintf(p,"\"mobile\":%s,\"coupled\":%s,\"distance_mm\":%.2f,\"speed_mm_s\":%.2f,"
                 "\"yaw_deg\":%.3f,\"yaw_dps\":%.3f,\"turn\":%.2f,\"position_ref_mm\":%.2f,\"heading_ref_deg\":%.3f,"
                 "\"v_ref\":%.2f,\"yaw_ref_dps\":%.2f,\"age_ms\":%u,\"peak_compute_us\":%u,\"peak_can_us\":%u,"
                 "\"peak_tick_us\":%u,\"saturated\":%u,\"swing\":[%.3f,%.3f],\"swing_dps\":[%.2f,%.2f],\"extension_mm_s\":[%.2f,%.2f]},",
                 d->mobile?"true":"false",d->coupled?"true":"false",1000*d->distance,1000*d->speed,
                 deg*d->yaw,deg*d->yaw_rate,d->turn,1000*d->target_m,deg*d->target_yaw,
                 1000*d->demand,deg*d->demand_yaw,d->command_age,d->peak_compute_us,d->peak_can_us,d->peak_tick_us,d->saturated,
                 deg*d->leg_swing[0],deg*d->leg_swing[1],deg*d->leg_swing_rate[0],deg*d->leg_swing_rate[1],
                 1000*d->leg_rate[0],1000*d->leg_rate[1]);
    if(!r->user_ctx && httpd_req_get_url_query_len(r)){
        char query[24];
        if(httpd_req_get_url_query_str(r,query,sizeof query)==ESP_OK && !strcmp(query,"motion=1")){
            p+=sprintf(p,"\"motion\":[");
            int n=0;
            for(const auto &v:d->history)if(v.tick)
                p+=sprintf(p,"%s[%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d]",n++?",":"",
                    v.tick,v.v,v.w,v.ramp,v.shaped,v.speed,v.turn,v.yaw_rate,
                    v.pitch,v.roll,v.swing,v.trim,v.height,v.ff,v.gyro);
            p+=sprintf(p,"],");
        }
    }
    p += sprintf(p,"\"stop_check\":{\"reason\":\"%s\",\"invalid\":%u,\"valid\":%u,\"attempts\":%u,\"boards\":[",
                 d->reason?d->reason:"",d->invalid_mask,d->off_valid,d->off_attempts);
    for(int i=0;i<SLOT_COUNT;i++){
        const auto &m=d->motor[i];
        p += sprintf(p,"%s[%u,%u,%u,%u]",i?",":"",m.fault,m.missed,m.rejected,m.timeouts);
    }
    p += sprintf(p,"]},\"late\":%u,\"overrun\":%u,",s.late,s.overrun);
    p += sprintf(p,"\"cycles\":%u,\"us\":%u,\"slots\":[",s.cycles,s.elapsed_us);
    for (int i=0;i<SLOT_COUNT;i++)
        p += sprintf(p,"%s{\"uid\":\"" UID_FMT "\",\"count\":%u,\"angle\":%d,\"speed\":%d}",
                     i ? "," : "",WORDS(s.setup.binding[i]),s.samples[i],s.angle[i],s.speed[i]);
    p += sprintf(p,"],\"results\":[");
    for (int i=0;i<s.results;i++) {
        Result *v = &s.result[i];
        p += sprintf(p,"%s{\"uid\":\"" UID_FMT "\",\"phase\":\"%s\",\"progress\":%u,"
                     "\"error\":%d,\"offset\":%d,\"received\":%d}",
                     i ? "," : "",WORDS(v->uid),v->phase,v->progress,
                     v->error,v->offset,v->received);
    }
    p += sprintf(p,"],\"test\":{\"slot\":%d,\"profile\":%d,\"rows\":%d,\"dma\":%d,\"stopped\":%d,\"stats\":[",
                 s.test_slot,s.profile,s.rows,s.dma_rows,s.stopped);
    for (int j=0;j<2;j++) {
        p += sprintf(p,"%s[",j?",":"");
        for (int k=0;k<MOTOR_STATS;k++)
            p += sprintf(p,"%s[%lu,%lu]",k?",":"",s.stats[j][k][0],s.stats[j][k][1]);
        *p++=']';
    }
    p += sprintf(p,"]}}");
    if (r->user_ctx) {
        httpd_ws_frame_t frame = {.type=HTTPD_WS_TYPE_TEXT,.payload=(uint8_t*)json,.len=size_t(p-json)};
        return httpd_ws_send_frame(r,&frame);
    }
    httpd_resp_set_type(r,"application/json");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    return httpd_resp_send(r,json,p-json);
}

static esp_err_t websocket(httpd_req_t *r)
{
    uint8_t buf[8];
    httpd_ws_frame_t frame = {.payload=buf};
    if (httpd_ws_recv_frame(r,&frame,sizeof buf) != ESP_OK) return ESP_FAIL;
    return status(r);
}

static bool targets(Job *j, const char *query)
{
    char list[25*SLOT_COUNT];
    if (httpd_query_key_value(query,"uid",list,sizeof list) != ESP_OK) return false;
    char *p = list;
    for (;;) {
        UID u;
        if (strlen(p)<24 || strspn(p,"0123456789abcdefABCDEF")!=24 ||
            sscanf(p,"%8lx%8lx%8lx",&u.word[0],&u.word[1],&u.word[2])!=3 ||
            !(u.word[0]|u.word[1]|u.word[2])) return false;
        for (int i=0;i<j->count;i++)
            if (!memcmp(&j->target[i],&u,sizeof u)) return false;
        j->target[j->count++] = u;
        if (!p[24]) return true;
        if (p[24]!=',' || j->action!=UPDATE || j->count==SLOT_COUNT) return false;
        p += 25;
    }
}

#define NAME(id,name,lo,hi) #name,
static const char *fields[]={PARAM_FIELDS(NAME)};
#undef NAME

static cJSON *values(const Params *p)
{
    cJSON *obj=cJSON_CreateObject();
    for (int k=0;k<PARAM_COUNT;k++) cJSON_AddNumberToObject(obj,fields[k],p->v[k]);
    return obj;
}

static int slot_number(httpd_req_t *r)
{
    char query[80], num[2];
    if (!httpd_req_get_url_query_len(r)) return 0;
    if (httpd_req_get_url_query_str(r,query,sizeof query)!=ESP_OK ||
        httpd_query_key_value(query,"slot",num,sizeof num)!=ESP_OK ||
        num[0]<'1' || num[0]>'6') return -1;
    return num[0]-'0';
}

static esp_err_t params(httpd_req_t *r)
{
    int slot=slot_number(r);
    if (slot<0) return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"slot");
    snapshot(&s);
    cJSON *root=cJSON_CreateObject();
    cJSON_AddNumberToObject(root,"schema",PARAM_SCHEMA);
    cJSON_AddStringToObject(root,"lqr","v1.4.2");
    cJSON *list=cJSON_AddArrayToObject(root,"slots");
    for (int i=0;i<SLOT_COUNT;i++) {
        if (slot && i+1!=slot) continue;
        cJSON *item=cJSON_CreateObject();
        cJSON_AddItemToArray(list,item);
        UID uid=s.setup.binding[i];
        char u[25];
        sprintf(u,UID_FMT,WORDS(uid));
        cJSON_AddNumberToObject(item,"slot",i+1);
        cJSON_AddStringToObject(item,"uid",u);
        cJSON_AddBoolToObject(item,"synced",s.synced[i]);
        cJSON_AddBoolToObject(item,"lqrMatch",s.synced[i] && matches_lqr(i+1,uid,&s.active[i]));
        cJSON_AddItemToObject(item,"saved",values(&s.setup.saved[i]));
        cJSON_AddItemToObject(item,"active",s.synced[i]?values(&s.active[i]):cJSON_CreateNull());
    }
    cJSON *limits=cJSON_AddObjectToObject(root,"limits");
#define LIMIT(id,name,lo,hi) {const int bounds[]={lo,hi}; cJSON_AddItemToObject(limits,#name,cJSON_CreateIntArray(bounds,2));}
    PARAM_FIELDS(LIMIT)
#undef LIMIT
    char *data=cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!data) return httpd_resp_send_500(r);
    httpd_resp_set_type(r,"application/json");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    esp_err_t result=httpd_resp_sendstr(r,data);
    free(data);
    return result;
}

static bool decode(const cJSON *obj, Params *p, bool complete)
{
    if (!cJSON_IsObject(obj)) return false;
    unsigned seen=0;
    cJSON *v;
    cJSON_ArrayForEach(v,obj) {
        int k=0;
        while (k<PARAM_COUNT && strcmp(fields[k],v->string)) k++;
        if (!cJSON_IsNumber(v) || v->valuedouble!=v->valueint ||
            !param_valid(k,v->valueint) || (seen&(1u<<k))) return false;
        seen |= 1u<<k;
        p->v[k]=v->valueint;
    }
    return complete ? seen==(1u<<PARAM_COUNT)-1 : seen!=0;
}

#define FIELD(obj,name) cJSON_GetObjectItemCaseSensitive(obj,#name)
static bool parse_setup(cJSON *root, Setup *setup)
{
    cJSON *list=FIELD(root,slots);
    if (cJSON_GetNumberValue(FIELD(root,schema))!=int(PARAM_SCHEMA) ||
        !cJSON_IsArray(list) || cJSON_GetArraySize(list)!=SLOT_COUNT) return false;
    for (int i=0;i<SLOT_COUNT;i++) {
        cJSON *item=cJSON_GetArrayItem(list,i);
        const char *u=cJSON_GetStringValue(FIELD(item,uid));
        UID *uid=&setup->binding[i];
        if (cJSON_GetNumberValue(FIELD(item,slot))!=i+1 || !u || strlen(u)!=24 ||
            strspn(u,"0123456789abcdefABCDEF")!=24 ||
            sscanf(u,"%8lx%8lx%8lx",&uid->word[0],&uid->word[1],&uid->word[2])!=3 ||
            !decode(FIELD(item,saved),&setup->saved[i],true)) return false;
        if (uid_equal(*uid,UID{})) continue;
        for (int k=0;k<i;k++)
            if (uid_equal(*uid,setup->binding[k])) return false;
    }
    return true;
}

static bool config_job(httpd_req_t *r, Job *j)
{
    snapshot(&s);
    if (j->action!=IMPORT) {
        j->slot=slot_number(r);
        if (j->slot<=0) return false;
        int i=j->slot-1;
        j->target[0]=s.setup.binding[i];
        if (!s.synced[i] && j->action!=RESTORE && j->action!=READ_BACK) return false;
        if (j->action==EXPERIMENT) {
            char query[80], mode[16], header[12];
            if (!wheel_slot(j->slot) || !s.active[i].v[P_DIR] ||
                httpd_req_get_hdr_value_str(r,"X-Bench",header,sizeof header)!=ESP_OK ||
                strcmp(header,"lifted") || httpd_req_get_url_query_str(r,query,sizeof query)!=ESP_OK ||
                httpd_query_key_value(query,"mode",mode,sizeof mode)!=ESP_OK) return false;
            j->profile=!strcmp(mode,"cruise") ? 1 : !strcmp(mode,"bus") ? 2 : 0;
            return j->profile || !strcmp(mode,"sweep");
        }
        if (j->action!=APPLY) return true;
        j->setup.saved[i]=s.active[i];
    }
    if (!r->content_len || r->content_len>12000) return false;
    char *buf=static_cast<char *>(malloc(r->content_len+1));
    if (!buf) return false;
    for (unsigned n=0;n<r->content_len;) {
        int got=httpd_req_recv(r,buf+n,r->content_len-n);
        if (got<=0) { free(buf); return false; }
        n+=got;
    }
    buf[r->content_len]=0;
    cJSON *root=cJSON_ParseWithOpts(buf,NULL,true);
    free(buf);
    bool ok=j->action==IMPORT ? parse_setup(root,&j->setup) :
        decode(root,&j->setup.saved[j->slot-1],false);
    cJSON_Delete(root);
    return ok;
}

static esp_err_t drive_request(httpd_req_t *r)
{
    char header[8];
    if(httpd_req_get_hdr_value_str(r,"X-Robot",header,sizeof header)!=ESP_OK || strcmp(header,"drive"))
        return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"缺少整车指令标识");
    auto *op=static_cast<const char *>(r->user_ctx);
    char query[64]={};
    if(httpd_req_get_url_query_len(r) && httpd_req_get_url_query_str(r,query,sizeof query)!=ESP_OK)
        return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"参数过长");
    auto number=[&](const char *key,int lo,int hi,int &out,bool optional=false){
        char val[8],*end;
        auto result=httpd_query_key_value(query,key,val,sizeof val);
        if(result==ESP_ERR_NOT_FOUND && optional)return true;
        if(result!=ESP_OK)return false;
        long v=strtol(val,&end,10);
        if(end==val || *end || v<lo || v>hi)return false;
        out=v;
        return true;
    };
    bool ok;
    if(!strcmp(op,"start") || !strcmp(op,"align")){
        int mm=25,seconds=0;
        if(!number("mm",0,DRIVE_MAX_MM,mm,true) || !number("seconds",6,120,seconds,true))
            return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"请检查高度或试运行时间");
        Job job={.action=DRIVE,.profile=mm,.park_after_s=unsigned(seconds),.align_only=!strcmp(op,"align")};
        ok=submit(&job);
    }else if(!strcmp(op,"level_on") || !strcmp(op,"level_off")){
        set_level(!strcmp(op,"level_on"));
        ok=true;
    }else if(!strcmp(op,"hold")){
        ok=request_motion({MOTION_HOLD});
    }else if(!strcmp(op,"velocity") || !strcmp(op,"move")){
        bool velocity=!strcmp(op,"velocity");
        int v,w;
        if(!number(velocity?"v":"mm",velocity?-MAX_LINEAR:-300,velocity?MAX_LINEAR:300,v) ||
           !number(velocity?"w":"deg",velocity?-MAX_TURN:-90,velocity?MAX_TURN:90,w))
            return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"请检查运动指令");
        ok=request_motion({velocity?MOTION_VELOCITY:MOTION_DISTANCE,v*.001f,w*.017453293f});
    }else{
        int target=!strcmp(op,"park")?DRIVE_STOP:DRIVE_ESTOP;
        if(!strcmp(op,"height") && !number("mm",0,DRIVE_MAX_MM,target))
            return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"伸长量应为 0–75 mm 的整数");
        ok=drive_command(target);
    }
    httpd_resp_set_status(r,ok?"202 Accepted":"409 Conflict");
    return httpd_resp_sendstr(r,ok?"OK":"当前状态不接受该指令");
}

static esp_err_t signal_test(httpd_req_t *r)
{
    if (r->user_ctx) stop_test();
    else heartbeat();
    return httpd_resp_sendstr(r,"OK");
}

static esp_err_t download(httpd_req_t *r)
{
    snapshot(&s);
    bool dma=r->user_ctx;
    int n=dma ? s.dma_rows : s.rows;
    if (s.busy || !n) return httpd_resp_send_err(r,HTTPD_400_BAD_REQUEST,"暂无停机记录");
    httpd_resp_set_type(r,"text/csv");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    httpd_resp_set_hdr(r,"Content-Disposition",dma ? "attachment; filename=dma.csv" : "attachment; filename=wheel.csv");
    char buf[1400];
    int used=sprintf(buf,"%s",dma ? "dt_cycles,angle,rate_q11,mechanical_u16\n" :
        "us,ref_centi,angle,speed_centi,integral_centi,duty,status,reply_us\n");
    for (int i=0;i<n;i++) {
        used+=format_row(i,dma,buf+used);
        if (used>1300 || i==n-1) {
            if (httpd_resp_send_chunk(r,buf,used)!=ESP_OK) return ESP_FAIL;
            used=0;
        }
    }
    return httpd_resp_send_chunk(r,NULL,0);
}

static esp_err_t command(httpd_req_t *r)
{
    Job j = {.action=(Action)(uintptr_t)r->user_ctx};
    char query[192], arg[10];
    httpd_resp_set_type(r,"text/plain; charset=utf-8");
    if (j.action>=APPLY) {
        if (!config_job(r,&j)) goto bad;
    } else if (j.action!=SCAN && j.action!=SAMPLE &&
        (httpd_req_get_url_query_str(r,query,sizeof query)!=ESP_OK || !targets(&j,query))) goto bad;
    if (j.action==BIND) {
        if (httpd_query_key_value(query,"slot",arg,sizeof arg)!=ESP_OK ||
            strlen(arg)!=1 || arg[0]<'0' || arg[0]>'6') goto bad;
        j.slot = arg[0]-'0';
    }
    if (j.action==UPDATE) {
        j.length = r->content_len;
        if (j.length<36 || j.length>MAX_IMAGE ||
            httpd_query_key_value(query,"crc",arg,sizeof arg)!=ESP_OK ||
            strlen(arg)!=8 || strspn(arg,"0123456789abcdefABCDEF")!=8) goto bad;
        j.crc = strtoul(arg,NULL,16);
        j.image = static_cast<uint8_t *>(malloc(j.length));
        if (!j.image) return httpd_resp_send_500(r);
        for (unsigned got=0;got<j.length;) {
            int n = httpd_req_recv(r,(char *)j.image+got,j.length-got);
            if (n<=0) { free(j.image); return ESP_FAIL; }
            got += n;
        }
        if (!image_ok(&j)) goto bad;
    }
    if (!submit(&j)) {
        free(j.image);
        httpd_resp_set_status(r,"409 Conflict");
        return httpd_resp_sendstr(r,"总线忙，请稍后重试");
    }
    httpd_resp_set_status(r,"202 Accepted");
    return httpd_resp_sendstr(r,"已接收");
bad:
    free(j.image);
    httpd_resp_set_status(r,"400 Bad Request");
    return httpd_resp_sendstr(r,"目标、参数、实验确认或固件有误");
}

void web_init(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.open_fn=[](httpd_handle_t,int fd)->esp_err_t{
        int yes=1;
        setsockopt(fd,IPPROTO_TCP,TCP_NODELAY,&yes,sizeof yes);
        return ESP_OK;
    };
    cfg.stack_size = 8192;
    cfg.core_id = 0;
    cfg.lru_purge_enable = true;
    httpd_handle_t server;
    static Asset html = {"text/html; charset=utf-8", index_html};
    static Asset css = {"text/css; charset=utf-8", style_css};
    static Asset js = {"text/javascript; charset=utf-8", app_js};
    static const httpd_uri_t routes[] = {
        {.uri="/",.method=HTTP_GET,.handler=page,.user_ctx=&html},
        {.uri="/style.css",.method=HTTP_GET,.handler=page,.user_ctx=&css},
        {.uri="/app.js",.method=HTTP_GET,.handler=page,.user_ctx=&js},
        {.uri="/api/status",.method=HTTP_GET,.handler=status},
        {.uri="/ws",.method=HTTP_GET,.handler=websocket,.user_ctx=(void*)1,.is_websocket=true},
#define DRIVE_ROUTE(op) {.uri="/api/drive/" op,.method=HTTP_POST,.handler=drive_request,.user_ctx=const_cast<char *>(op)}
        DRIVE_ROUTE("level_on"), DRIVE_ROUTE("level_off"),
        DRIVE_ROUTE("velocity"), DRIVE_ROUTE("move"), DRIVE_ROUTE("hold"), DRIVE_ROUTE("align"),
        DRIVE_ROUTE("start"), DRIVE_ROUTE("park"), DRIVE_ROUTE("estop"), DRIVE_ROUTE("height"),
#define POST(path,act) {.uri="/api/" path,.method=HTTP_POST,.handler=command,.user_ctx=(void*)act}
        POST("scan",SCAN), POST("blink",BLINK), POST("bind",BIND),
        POST("update",UPDATE), POST("recover",RECOVER), POST("sample",SAMPLE),
        {.uri="/api/params",.method=HTTP_GET,.handler=params},
        POST("params/apply",APPLY), POST("params/save",SAVE), POST("params/read",READ_BACK),
        POST("params/restore",RESTORE), POST("params/import",IMPORT), POST("experiment",EXPERIMENT),
        {.uri="/api/stop",.method=HTTP_POST,.handler=signal_test,.user_ctx=(void*)1},
        {.uri="/api/experiment/heartbeat",.method=HTTP_POST,.handler=signal_test},
        {.uri="/api/experiment/data",.method=HTTP_GET,.handler=download},
        {.uri="/api/experiment/dma",.method=HTTP_GET,.handler=download,.user_ctx=(void*)1}
    };
    cfg.max_uri_handlers = sizeof routes / sizeof routes[0];
    ESP_ERROR_CHECK(httpd_start(&server,&cfg));
    for (int i=0;i<cfg.max_uri_handlers;i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(server,&routes[i]));
}
