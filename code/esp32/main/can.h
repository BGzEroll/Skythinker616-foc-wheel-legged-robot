#pragma once
#include "hub.h"

typedef struct { unsigned id, len, stamp; uint8_t data[8]; } Frame;

#ifdef __cplusplus
extern "C" {
#endif
void can_init(void);
void can_flush(void);
bool can_receive(Frame *frame, int64_t timeout_us);
bool can_send(unsigned id, const void *bytes, int n);
bool can_request(unsigned id, unsigned cmd, const void *data, int n,
                 unsigned response, Frame *f);
bool can_identity(unsigned id, UID *uid);
bool can_describe(unsigned id, unsigned op, unsigned slot, DeviceInfo *out);
#ifdef __cplusplus
}
#endif
