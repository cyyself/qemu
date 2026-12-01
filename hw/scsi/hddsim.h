/*
 * HGST Ultrastar DC HC620 ZBC Host-Managed SMR HDD Physics & Firmware Engine
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HDDSIM_H
#define HDDSIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef uint64_t hds_ns_t;
typedef uint32_t hds_turn_t; /* 2^32 == 1 full platter revolution (8,333,333 ns) */

#define HDS_NEVER UINT64_MAX
#define HDS_SECTOR_SIZE 512ULL
#define HDS_PHYS_BLOCK_SIZE 4096ULL
#define HDS_ZONE_SECTORS_DEFAULT 524288ULL /* 256 MiB in 512B sectors */
#define HDS_REF_TOTAL_ZONES 52156U
#define HDS_REF_PMR_ZONES 524U
#define HDS_REF_SMR_ZONES 51632U
#define HDS_MAX_NCQ_DEPTH 32U
#define HDS_MAX_HOST_QUEUE 256U
#define HDS_MAX_FLUSH_WAITERS 64U
#define HDS_MAX_FINISH_WAITERS 64U
#define HDS_MAX_OPEN_ZONES_DEFAULT 128U
#define HDS_MAX_XFER_SECTORS 32768U /* 16 MiB VPD B0 max transfer length */
#define HDS_T_REV_NS 8333333ULL     /* 7200 RPM */

/* ZBC Zone Types */
typedef enum {
    HDS_ZT_CONV = 0x01,
    HDS_ZT_SWR  = 0x02,
} hds_zone_type_t;

/* ZBC Zone Conditions (SBC/ZBC standard values) */
typedef enum {
    HDS_ZC_NOT_WP   = 0x00,
    HDS_ZC_EMPTY    = 0x01,
    HDS_ZC_IMP_OPEN = 0x02,
    HDS_ZC_EXP_OPEN = 0x03,
    HDS_ZC_CLOSED   = 0x04,
    HDS_ZC_RDONLY   = 0x0D,
    HDS_ZC_FULL     = 0x0E,
    HDS_ZC_OFFLINE  = 0x0F,
} hds_zone_cond_t;

/* Request Operation Codes */
typedef enum {
    HDS_OP_READ = 0,
    HDS_OP_WRITE,
    HDS_OP_FLUSH,
    HDS_OP_ZONE_OPEN,
    HDS_OP_ZONE_CLOSE,
    HDS_OP_ZONE_FINISH,
    HDS_OP_ZONE_RESET,
    HDS_OP_ZONE_RESET_ALL,
    HDS_OP_ZONE_REPORT,
} hds_opc_t;

/* Request Flags */
#define HDS_REQ_FUA           (1U << 0)
#define HDS_REQ_ZAPPEND       (1U << 1)
#define HDS_REQ_ALL           (1U << 2)
#define HDS_REQ_DEFER_PAYLOAD (1U << 3)

/* Status / ZBC Error Codes (distinct wire sense mappings) */
typedef enum {
    HDS_OK                   = 0,
    HDS_ERR_UNALIGNED_WP     = 1, /* ILLEGAL REQUEST 0x21/0x04 UNALIGNED WRITE COMMAND */
    HDS_ERR_WRITE_BOUNDARY   = 2, /* ILLEGAL REQUEST 0x21/0x05 WRITE BOUNDARY VIOLATION */
    HDS_ERR_INVALID_FIELD    = 3, /* ILLEGAL REQUEST 0x24/0x00 INVALID FIELD IN CDB */
    HDS_ERR_ZONE_FULL        = 4, /* ILLEGAL REQUEST 0x24/0x00 Write to FULL zone */
    HDS_ERR_ZONE_RESOURCES   = 5, /* DATA PROTECT    0x55/0x0E INSUFFICIENT ZONE RESOURCES (-ETOOMANYREFS) */
    HDS_ERR_QUEUE_FULL       = 6, /* SAM TASK_SET_FULL (no state mutated, no callback scheduled!) */
    HDS_ERR_LBA_RANGE        = 7, /* ILLEGAL REQUEST 0x21/0x00 LBA OUT OF RANGE */
    HDS_ERR_READ_UNWRITTEN   = 8, /* ILLEGAL REQUEST 0x21/0x06 ATTEMPT TO READ INVALID DATA */
    HDS_ERR_READ_BOUNDARY    = 9, /* ILLEGAL REQUEST 0x21/0x07 READ BOUNDARY VIOLATION */
} hds_status_t;

typedef void (*hds_done_cb)(void *user_ctx, uint64_t req_id, hds_status_t status,
                            hds_ns_t done_ns, uint64_t out_lba512);

typedef struct {
    uint64_t start_lba;
    uint64_t length_lba;
    uint64_t cap_lba;
    uint64_t wp_lba;
    uint8_t  type;
    uint8_t  cond;
    uint8_t  non_seq;
    uint8_t  reset;
} hds_zone_desc_t;

typedef struct {
    uint64_t lba512;
    uint32_t nr_sec512;
    bool     valid_media;
} hds_read_span_t;

/* Per-zone durable record for crash-consistent sidecar persistence */
typedef struct {
    uint64_t wp;
    uint64_t ve;
    uint8_t  type;
    uint8_t  cond;
    uint8_t  pad[6];
} hds_durable_zone_t;

typedef struct {
    uint32_t nr_zones;
    uint32_t nr_pmr_zones;
    bool     explicit_pmr_zones;
    uint64_t zone_sectors;
    uint32_t max_open_zones;
    uint32_t ncq_depth;
    bool     wce;
    bool     rcd;
    bool     urswrz;

    double   read_cmd_ovh_us;
    double   write_cmd_ovh_us;
    double   link_read_mib_s;
    double   link_write_mib_s;
    double   empty_flush_us;
    double   unwritten_read_us;

    double   seek_a_ms;
    double   seek_b_sqrt_ms;
    double   seek_c_lin_ms;
    double   head_switch_ms;
    double   write_settle_ms;
    double   rpo_guard_us;
    double   sync_wr_rearm_us;
    uint32_t sync_journal_gap_kib;

    double   sptf_aging_alpha;
    double   starve_cap_ms;
    uint32_t read_bridge_gap_kib;

    uint32_t read_cache_segs;
    uint32_t read_cache_seg_kib;
    double   wce_cap_mib;
    double   wce_hwm_mib;
    double   wce_lwm_mib;
    double   wce_idle_ms;
    double   destage_bias_max_ms;

    double   z_open_us;
    double   z_close_us;
    double   z_finish_us;
    double   z_reset_us;
    double   z_reset_all_us;

    /* Optional per-head adaptive BPI, serpentine shingle layout, & dirty-flush commit */
    bool     head_profile;
    bool     use_sdc_anchor_heads;
    double   head_bpi_scale[16];
    uint32_t serp_tracks_per_band;
    double   dirty_flush_ovh_us;
} hds_params_t;

typedef struct {
    uint64_t rd_cmds;
    uint64_t wr_cmds;
    uint64_t flush_cmds;
    uint64_t zone_cmds;
    uint64_t rd_sectors;
    uint64_t wr_sectors;

    /* Strictly Non-Overlapping Actuator / Media Busy Time Attribution */
    uint64_t media_busy_ns;
    uint64_t seek_ns;
    uint64_t rot_ns;
    uint64_t rearm_ns;
    uint64_t media_rd_ns;        /* Includes speculative read-ahead platter time */
    uint64_t media_wr_ns;
    uint64_t dst_seek_ns;
    uint64_t dst_rot_ns;
    uint64_t dst_xfer_ns;

    uint64_t link_ns;
    uint64_t zone_mgmt_ns;
    uint64_t flush_wait_ns;

    uint64_t rd_lat_sum_ns;
    uint64_t wr_lat_sum_ns;
    uint64_t rd_lat_max_ns;
    uint64_t wr_lat_max_ns;
    uint32_t rd_lat_log2[40];
    uint32_t wr_lat_log2[40];
} hds_tstats_t;

typedef struct {
    uint64_t media_ops;
    uint64_t combined_reads;
    uint64_t bridged_reads;
    uint64_t combined_writes;
    uint64_t read_cache_hits;
    uint64_t stream_ride_reads;
    uint64_t unwritten_fast_reads;
    uint64_t wce_writes_admitted;
    uint64_t destage_ops;
    uint64_t pingpong_flushes;
    uint64_t dirty_bytes_current;
    uint64_t dirty_bytes_peak;
} hds_stats_t;

/* Serializable Sidecar Snapshot */
typedef struct {
    uint32_t nr_zones;
    uint32_t nr_pmr_zones;
    uint64_t zone_sectors;
    uint8_t *blob;
    size_t   blob_len;
} hds_state_snapshot_t;

typedef struct hds_disk hds_disk_t;

void        hds_default_params(hds_params_t *p, uint32_t nr_zones, uint32_t nr_pmr_zones);
hds_disk_t *hds_create(const hds_params_t *p, hds_done_cb cb, void *cb_ctx);
void        hds_destroy(hds_disk_t *d);
void        hds_reset_controller(hds_disk_t *d, hds_ns_t now);

void hds_set_wce(hds_disk_t *d, bool wce, hds_ns_t now);
bool hds_get_wce(const hds_disk_t *d);
void hds_set_rcd(hds_disk_t *d, bool rcd);
bool hds_get_rcd(const hds_disk_t *d);
bool hds_get_urswrz(const hds_disk_t *d);

int          hds_submit(hds_disk_t *d, hds_ns_t now, uint64_t req_id, hds_opc_t op,
                        uint64_t lba512, uint32_t nr_sectors512, uint32_t flags);
hds_status_t hds_submit_ex(hds_disk_t *d, hds_ns_t now, uint64_t req_id, hds_opc_t op,
                           uint64_t lba512, uint32_t nr_sectors512, uint32_t flags);
void         hds_commit_write_payload(hds_disk_t *d, uint64_t lba512, uint32_t nr_sectors512,
                                      uint64_t req_id);
/* Terminally aborts an uncommitted HDS_REQ_DEFER_PAYLOAD write slot, rolling back its
 * SWR zone reservation and scheduling HDS_ERR_UNALIGNED_WP completions (~40 us simulated
 * protocol latency via the event heap) for invalidated younger SWR writes in that zone.
 * Does NOT invoke the completion callback for req_id itself. */
void         hds_abort_uncommitted_write(hds_disk_t *d, uint64_t req_id, hds_ns_t now);
uint64_t     hds_zone_reset_gen_at(const hds_disk_t *d, uint64_t lba512);
void         hds_query_zone_durable(const hds_disk_t *d, uint32_t z,
                                    uint64_t *out_wp_media, uint64_t *out_valid_end,
                                    bool *out_explicit_finish_durable, uint64_t *out_reset_gen);
void         hds_export_durable_zones(const hds_disk_t *d, hds_durable_zone_t *out_zones);

hds_ns_t     hds_next_event(const hds_disk_t *d);
void         hds_advance(hds_disk_t *d, hds_ns_t now);
void         hds_drain_cbs(hds_disk_t *d);
bool         hds_cancel(hds_disk_t *d, uint64_t req_id, hds_ns_t now);
hds_ns_t     hds_quiesce(hds_disk_t *d, hds_ns_t now);
hds_ns_t     hds_estimate_settle_ns(const hds_disk_t *d);

int      hds_report_zones_Validate_ro(uint8_t reporting_opt);
uint32_t hds_report_zones(const hds_disk_t *d, uint64_t start_lba512,
                          uint8_t reporting_opt, hds_zone_desc_t *out_zones,
                          uint32_t max_zones, uint64_t *total_matching);

uint32_t hds_read_spans(const hds_disk_t *d, uint64_t lba512, uint32_t nr_sectors512,
                        hds_read_span_t *out_spans, uint32_t max_spans);
uint32_t hds_read_valid_sectors(const hds_disk_t *d, uint64_t lba512, uint32_t nr_sectors512);

/* Dual-slot atomic little-endian persistence with const CRC32 table & mandatory dir fsync */
int  hds_build_snapshot_from_table(uint32_t nr_zones, uint32_t nr_pmr_zones,
                                   uint64_t zone_sectors,
                                   const hds_durable_zone_t *zones,
                                   hds_state_snapshot_t *out_snap);
int  hds_capture_snapshot(const hds_disk_t *d, bool include_reserved_durable,
                          hds_state_snapshot_t *out_snap);
int  hds_write_snapshot_slot(const hds_state_snapshot_t *snap, const char *path,
                             int *inout_fd, uint64_t seq_no, uint32_t slot_idx);
int  hds_write_snapshot(const hds_state_snapshot_t *snap, const char *path);
void hds_free_snapshot(hds_state_snapshot_t *snap);
void hds_cleanup_stale_tmp(const char *path);
int  hds_save_state(const hds_disk_t *d, const char *path);
int  hds_load_state_ex(hds_disk_t *d, const char *path,
                       uint64_t *out_seq_no, uint32_t *out_slot_idx);
int  hds_load_state(hds_disk_t *d, const char *path);

void     hds_get_stats(const hds_disk_t *d, hds_stats_t *out);
void     hds_get_tstats(const hds_disk_t *d, hds_tstats_t *out);
void     hds_get_tstats_at(const hds_disk_t *d, hds_ns_t query_now, hds_tstats_t *out);
uint64_t hds_get_busy_overlap_ns(const hds_disk_t *d);
void     hds_reset_stats(hds_disk_t *d);

#ifdef __cplusplus
}
#endif

#endif /* HDDSIM_H */
