/* rocket_dev.h - the device interface of the simulated hardware: /dev/rocket/imu and /dev/rocket/gimbal.
 * Shared by the resource manager (rocket_rm.c) and its clients (rocket_ctl.c). Educational simulation only. */
#ifndef ROCKET_DEV_H
#define ROCKET_DEV_H
#include <stdint.h>
#include <string.h>
#include "booster.h"
#include "pkt.h"
#ifdef __QNX__
#include <devctl.h>
#endif

#define ROCKET_IMU_PATH    "/dev/rocket/imu"       /* read-only: each read() returns one imu_packet_t */
#define ROCKET_GIMBAL_PATH "/dev/rocket/gimbal"    /* write-only: write() one gimbal_packet_t, or the text "throttle gimbal" */

/* Every packet carries a sequence number, a monotonic timestamp and a CRC-32 over the struct (crc field = 0 while computing). */
typedef struct { uint32_t seq, crc; int64_t ts_ns; int32_t valid, pad; double z, vz, x, vx, theta, omega; } imu_packet_t;
typedef struct { uint32_t seq, crc; int64_t ts_ns; double throttle, gimbal; } gimbal_packet_t;

typedef struct {                       /* devctl(DCMD_ROCKET_GET_STATE): device counters plus ground truth for logging */
    uint64_t imu_reads, gimbal_writes, crc_rejects, stale_rejects, range_rejects, dropouts;
    int32_t landed, pad;               /* 0 flying, 1 landed, 2 crashed */
    double t, z, x, vz, vx, theta, fuel, throttle, gimbal;
} rocket_state_t;
typedef struct { double x0, z0, vz0; } rocket_reset_t;   /* devctl(DCMD_ROCKET_RESET): start a new descent */

#ifdef __QNX__
#define DCMD_ROCKET_GET_STATE __DIOF(_DCMD_MISC, 1, rocket_state_t)
#define DCMD_ROCKET_RESET     __DIOT(_DCMD_MISC, 2, rocket_reset_t)
#endif

static inline uint32_t imu_crc(const imu_packet_t *p) { imu_packet_t t = *p; t.crc = 0; return crc32_buf(&t, sizeof t); }
static inline uint32_t gimbal_crc(const gimbal_packet_t *p) { gimbal_packet_t t = *p; t.crc = 0; return crc32_buf(&t, sizeof t); }
#endif
