#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "can_protocol.h"

typedef struct { uint32_t word[3]; } UID;
typedef struct {
    UID uid;
    DeviceInfo info;
    bool conflict;
} Device;

typedef enum { SCAN, BIND, BLINK, UPDATE, RECOVER, SAMPLE } Action;
typedef struct {
    Action action;
    int count, slot;
    UID target[SLOT_COUNT];
    uint8_t *image;
    unsigned length, crc, version;
} Job;

typedef struct {
    UID uid;
    unsigned progress;
    const char *phase;
    int error, offset, received;
} Result;
typedef struct {
    UID binding[SLOT_COUNT];
    Device devices[SLOT_COUNT];
    int count, results;
    Result result[SLOT_COUNT];
    unsigned scans, samples[SLOT_COUNT], cycles, elapsed_us, late, overrun;
    int angle[SLOT_COUNT], speed[SLOT_COUNT];
    const char *message;
    bool busy;
} Status;

static inline bool uid_equal(UID a, UID b) { return !memcmp(&a, &b, sizeof a); }
static inline unsigned uid_address(UID uid) { return device_address(&uid); }

void config_init(void);
void config_load(UID binding[SLOT_COUNT]);
bool config_save(const UID binding[SLOT_COUNT]);
void wifi_init(void);
void web_init(void);

void motor_init(void);
bool submit(const Job *job);
void snapshot(Status *out);
void motor_publish(void);
Device *motor_find(UID uid);

bool image_ok(Job *job);
void upgrade_batch(const Job *job, Status *status);
bool recover(UID uid);
