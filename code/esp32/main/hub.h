#pragma once
enum { MOTOR_STATS = 16 };
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "params.h"
#include "motors.h"
#include "balance.h"

typedef struct {
    UID uid;
    DeviceInfo info;
    bool conflict;
} Device;

typedef struct {
    UID binding[SLOT_COUNT];
    Params saved[SLOT_COUNT];
} Setup;
typedef enum { SCAN, DRIVE, BIND, BLINK, UPDATE, RECOVER, SAMPLE, APPLY, SAVE, RESTORE, READ_BACK, IMPORT, EXPERIMENT } Action;
typedef struct {
    Action action;
    Setup setup;
    int profile;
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
enum { DRIVE_IDLE, DRIVE_PREPARE, DRIVE_RISE, DRIVE_BALANCE, DRIVE_RETURN, DRIVE_PARK, DRIVE_FAULT };
enum { DRIVE_ESTOP=-2, DRIVE_STOP=-1, DRIVE_MAX_MM=75 };
typedef struct {
    int phase, target, enabled, peak_speed, peak_slot, peak_mean;
    float mm[2],trim_deg,swing_deg,diff_mm,weight,wheel;
    unsigned ticks, overruns;
    bool off;
} DriveStatus;

typedef struct {
    DriveStatus drive;
    Setup setup;
    Params active[SLOT_COUNT];
    bool synced[SLOT_COUNT];
    int rows, test_slot, profile, dma_rows;
    uint32_t stats[2][MOTOR_STATS][2];
    bool stopped;
    Device devices[SLOT_COUNT];
    int count, results;
    Result result[SLOT_COUNT];
    unsigned scans, samples[SLOT_COUNT], cycles, elapsed_us, late, overrun;
    int angle[SLOT_COUNT], speed[SLOT_COUNT];
    Balance balance;
    const char *message;
    bool busy;
} Status;

static inline bool uid_equal(UID a, UID b) { return !memcmp(&a, &b, sizeof a); }
static inline unsigned uid_address(UID uid) { return device_address(&uid); }

#ifdef __cplusplus
extern "C" {
#endif
void config_init(void);
void config_load(Setup *s);
bool config_save(const Setup *s);
bool config_bind(Setup *s, UID uid, int old, int slot);
bool matches_lqr(int slot, UID uid, const Params *p);
void sync_devices(Status *s);
bool configure(Status *s, const Job *j);
void experiment(Status *s, const Job *j);
void period_start(void);
bool period_wait(void);
void period_stop(void);
void prepare_test(void);
void heartbeat(void);
void stop_test(void);
int format_row(int i, bool dma, char *dst);
void wifi_init(void);
void web_init(void);

void motor_init(void);
bool drive_command(int target);
int drive_target(void);
bool drive_level(void);
void set_level(bool enabled);
void drive_run(Status *s);
bool transfer_params(Status *s,int i,const Params *write);
bool submit(const Job *job);
void snapshot(Status *out);
void motor_publish(void);
Device *motor_find(UID uid);

bool image_ok(Job *job);
void upgrade_batch(const Job *job, Status *status);
bool recover(UID uid);
#ifdef __cplusplus
}
#endif
