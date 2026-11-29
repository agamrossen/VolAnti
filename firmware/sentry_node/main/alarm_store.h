/*
 * alarm_store.h - every alarm, and the hours it took to collect them, in flash.
 *
 * The RAM ring (event_log.c) dies with a reset and its RTC mirror (boot_rec.c)
 * dies with a power cut. That is enough for a field day and not enough for a
 * unit that is mounted for months: a false-alarm rate is alarms divided by
 * hours on watch, and neither of them keeps either number once the mains
 * goes off.
 *
 * So one record per alarm goes to NVS, with the unit's lifetime running time
 * stamped on it, and the running time itself is written once an hour. Nothing
 * here runs on the detector's path: evlog_close() hands the record to a queue
 * and a low-priority task does the flash write.
 *
 * What it keeps: the last ALARM_STORE_N alarms (tier, f0, score, duration,
 * tiers fired, release reason, lifetime seconds running when it closed), and
 * lifetime totals that never wrap in practice.
 * What it does not keep: audio, or civil time. The device has no clock.
 * What it costs: one 32-byte blob per alarm, which NVS keeps as one data
 * entry plus its index and chunk header, and one u32 per hour.
 *
 * "Running" means powered and out of deep sleep. On a mounted unit that is
 * time on watch. Time at the serial console is counted too.
 *
 * `idf.py erase-flash` clears it. A plain `idf.py flash` does not.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "event_log.h"

#define ALARM_STORE_N 64u   /* alarms kept, oldest overwritten */

typedef struct {
    uint32_t seq;        /* lifetime number of this alarm, from 1            */
    uint32_t n_local;    /* lifetime alarms this unit heard, this included   */
    uint32_t n_remote;   /* lifetime alarms relayed from peers               */
    uint32_t on_s;       /* lifetime seconds running when it closed          */
    uint32_t dur_ms;
    float    hz;         /* as evlog_rec_t: f0, or a peer id for RM rows     */
    int16_t  score_x100;
    uint8_t  tier;       /* ALERT_TIER_*                                     */
    uint8_t  fired_set;  /* EVLOG_FS_*                                       */
    uint8_t  release;    /* EVLOG_REL_*                                      */
    uint8_t  ver;
    uint16_t boots;      /* bootrec_boots() at the time                      */
} alarm_rec_t;           /* 32 bytes on purpose: one NVS data entry          */

/* Call once from app_main, after NVS is usable and before the guard starts.
 * Reads the stored alarms back (64 small reads) and starts the writer task.
 * If NVS is not available the store stays off and everything below is inert. */
void alarm_store_init(void);
bool alarm_store_ready(void);

/* Called from evlog_close() with the entry that just closed. Ignores rows that
 * are not alarms. Never blocks and never touches flash. */
void alarm_store_note(const evlog_rec_t *r);

/* Lifetime figures: what was in flash at boot plus what has happened since. */
uint32_t alarm_store_life_local(void);
uint32_t alarm_store_life_remote(void);
uint32_t alarm_store_life_on_s(void);

/* Text over the trace link, oldest first. Printed by `V` after the RAM ring. */
void alarm_store_dump(void);
