#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "hub.h"

extern const char index_html[] asm("_binary_index_html_start");
extern const char style_css[] asm("_binary_style_css_start");
extern const char app_js[] asm("_binary_app_js_start");

typedef struct {
    const char *type;
    const char *body;
} Asset;

static esp_err_t page(httpd_req_t *r)
{
    const Asset *asset = r->user_ctx;
    httpd_resp_set_type(r, asset->type);
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, asset->body);
}

#define UID_FMT "%08lX%08lX%08lX"
#define WORDS(u) (u).word[0],(u).word[1],(u).word[2]

/* HTTP 和 WebSocket 共用 httpd 任务，文本字段全部由固件提供。 */
static esp_err_t status(httpd_req_t *r)
{
    static char json[4096];
    Status s;
    snapshot(&s);
    char *p = json;
    p += sprintf(p,"{\"busy\":%d,\"message\":\"%s\",\"scans\":%u,\"devices\":[",
                 s.busy,s.message ? s.message : "启动中",s.scans);
    for (int i=0;i<s.count;i++) {
        Device *d = &s.devices[i];
        DeviceInfo v = d->info;
        p += sprintf(p,"%s{\"uid\":\"" UID_FMT "\",\"id\":\"%06lX\",\"app\":%u,"
                     "\"slot\":%u,\"version\":%u,\"boot\":%u,\"hardware\":%u,\"conflict\":%d}",
                     i ? "," : "",WORDS(d->uid),device_address(&d->uid),
                     v.app,v.slot,v.version,v.boot,v.hardware,d->conflict);
    }
    p += sprintf(p,"],\"late\":%u,\"overrun\":%u,",s.late,s.overrun);
    p += sprintf(p,"\"cycles\":%u,\"us\":%u,\"slots\":[",s.cycles,s.elapsed_us);
    for (int i=0;i<SLOT_COUNT;i++)
        p += sprintf(p,"%s{\"uid\":\"" UID_FMT "\",\"count\":%u,\"angle\":%d,\"speed\":%d}",
                     i ? "," : "",WORDS(s.binding[i]),s.samples[i],s.angle[i],s.speed[i]);
    p += sprintf(p,"],\"results\":[");
    for (int i=0;i<s.results;i++) {
        Result *v = &s.result[i];
        p += sprintf(p,"%s{\"uid\":\"" UID_FMT "\",\"phase\":\"%s\",\"progress\":%u,"
                     "\"error\":%d,\"offset\":%d,\"received\":%d}",
                     i ? "," : "",WORDS(v->uid),v->phase,v->progress,
                     v->error,v->offset,v->received);
    }
    p += sprintf(p,"]}");
    if (r->user_ctx) {
        httpd_ws_frame_t frame = {.type=HTTPD_WS_TYPE_TEXT,.payload=(uint8_t*)json,.len=p-json};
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

static esp_err_t command(httpd_req_t *r)
{
    Job j = {.action=(Action)(uintptr_t)r->user_ctx};
    char query[192], arg[10];
    httpd_resp_set_type(r,"text/plain; charset=utf-8");
    if (j.action!=SCAN && j.action!=SAMPLE &&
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
        j.image = malloc(j.length);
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
    return httpd_resp_sendstr(r,"目标、固件格式或 CRC32 有误");
}

void web_init(void)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 8192;
    cfg.lru_purge_enable = true;
    httpd_handle_t server;
    static Asset html = {"text/html; charset=utf-8", index_html};
    static Asset css = {"text/css; charset=utf-8", style_css};
    static Asset js = {"text/javascript; charset=utf-8", app_js};
    const httpd_uri_t routes[] = {
        {.uri="/",.method=HTTP_GET,.handler=page,.user_ctx=&html},
        {.uri="/style.css",.method=HTTP_GET,.handler=page,.user_ctx=&css},
        {.uri="/app.js",.method=HTTP_GET,.handler=page,.user_ctx=&js},
        {.uri="/api/status",.method=HTTP_GET,.handler=status},
        {.uri="/ws",.method=HTTP_GET,.handler=websocket,.is_websocket=true,.user_ctx=(void*)1},
#define POST(path,act) {.uri="/api/" path,.method=HTTP_POST,.handler=command,.user_ctx=(void*)act}
        POST("scan",SCAN), POST("blink",BLINK), POST("bind",BIND),
        POST("update",UPDATE), POST("recover",RECOVER), POST("sample",SAMPLE)
    };
    cfg.max_uri_handlers = sizeof routes / sizeof routes[0];
    ESP_ERROR_CHECK(httpd_start(&server,&cfg));
    for (int i=0;i<cfg.max_uri_handlers;i++)
        ESP_ERROR_CHECK(httpd_register_uri_handler(server,&routes[i]));
}
