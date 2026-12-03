/* plant.h - the plant interface of the Touchdown fault-containment architecture.
 *
 * The supervisory architecture (roles, priorities, message passing, CRC, supervisor, monitor, backup, fault
 * injection, ablation harness) in touchdown.c is written against this interface. A plant supplies the physics,
 * the sensors, two separately written controllers, a safety envelope and its own definition of the safe response.
 * The plant is chosen at compile time:
 *     default            -> plant_booster.h     vertical-landing booster (the original plant)
 *     -DPLANT_INSTRUMENT -> instrument.h        single-axis instrument insertion into a viscoelastic tissue block
 *
 * What a plant header must provide (all static inline unless it is a macro):
 *   types      plant_t   cmd_t   meas_t   est_t   sensor_t
 *   fields     plant_t has  int landed (0 running, then an outcome code)  and  double t (sim time, s)
 *   physics    plant_init(p, scn[3])  plant_measure(p, &m)  plant_step(p, &cmd, dt)
 *   control    ctrl_primary(&m, &c)  ctrl_backup_reset()  ctrl_backup_step(&m, &c)
 *   sensors    sensor_init(&s, seed)  sensor_read(&s, &truth, dt, &out)   (returns 0 on a dropout)
 *   estimator  est_update(&e, &m_or_NULL, dt, &out)                        (NULL = coast)
 *   safety     plant_envelope(&m) -> 0 or a reason code   plant_env_text(code)
 *              plant_safe_action(reason, &m) -> PSA_BACKUP | PSA_HOLD | PSA_RETRACT
 *              plant_safe_cmd(&p, safe, &cmd)   the command that implements HOLD or RETRACT (only RETRACT is selected today)
 *              plant_backup_failed_action(reason, &m)   what to do when the backup in command is itself failing and no supervisor
 *                                                       can replace it: a safe action, or PSA_BACKUP meaning "no safe state"
 *   faults     plant_cmd_bug(&c)   a plausible silent software bug   plant_cmd_finite(&c)   plant_cmd_nan(&c)
 *   reporting  plant_sample(&p, float c[8])  plant_outcome(code)  plant_status(&p, buf, n)
 *              plant_result_text / plant_result_json / plant_final  and the PLANT_* macros below
 *
 * The monitor decides WHEN the system is unsafe. The plant decides WHAT the safe response is.
 * Educational simulation only. Not flight software, not a medical device. */
#ifndef PLANT_H
#define PLANT_H
#include <stddef.h>

/* what the monitor should do when it trips */
enum { PSA_BACKUP = 1, PSA_HOLD = 2, PSA_RETRACT = 3 };
/* reasons that come from the monitor itself (a plant's envelope codes are small positive integers) */
enum { REASON_HEARTBEAT = 100, REASON_NONFINITE = 101 };

/* one recorded telemetry row: time, eight plant-defined channels, and who was in command (0 primary, 1 backup, 2 safe action) */
typedef struct { float t; float c[8]; int act; } sample_t;

#ifdef PLANT_INSTRUMENT
#include "instrument.h"
#else
#include "plant_booster.h"
#endif
#endif
