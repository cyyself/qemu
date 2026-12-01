/*
 * Shared Core for QEMU HGST HC620 ZBC Host-Managed SMR HDD Emulators:
 *   1. scsi-hddsim      — Real-time hardware timing emulator
 *   2. scsi-hddsim-fast — Fast SSD/DRAM execution + async hardware busy-time collector
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_SCSI_HDDSIM_COMMON_H
#define HW_SCSI_HDDSIM_COMMON_H

#include "qemu/units.h"
#include "qemu/timer.h"
#include "qemu/thread.h"
#include "qemu/notify.h"
#include "hw/scsi/scsi.h"
#include "system/block-backend.h"
#include "system/dma.h"
#include "system/runstate.h"
#include "block/thread-pool.h"

#include "hddsim.h"

#define HDDSIM_MAX_ACTIVE_REQS  512U
#define HDDSIM_MAX_REPORT_ALLOC (4U * 1024U * 1024U)
#define HDDSIM_INLINE_SPANS     8U

typedef struct SCSIHddSimBase SCSIHddSimBase;

typedef struct HddSimBkExt {
    uint64_t lba512;
    uint32_t len512;
} HddSimBkExt;

typedef struct HddSimFlushZoneSnap {
    uint32_t zone_idx;
    uint64_t bk_wp;
    uint64_t rgen;
} HddSimFlushZoneSnap;

typedef struct HddSimZoneBk {
    uint64_t     reset_gen;
    uint64_t     dur_reset_gen;
    uint64_t     reset_zmeta_target_gen;
    uint64_t     ram_discard_cutoff_seq;
    uint64_t     contiguous_bk_wp;
    uint64_t     flushed_bk_wp;
    uint32_t     pending_reset_zmeta;
    bool         reset_zmeta_unpersisted;
    bool         ram_pending_discard;
    HddSimBkExt *ooo;
    uint32_t     nr_ooo;
    uint32_t     cap_ooo;
} HddSimZoneBk;

typedef struct SCSIHddSimReq {
    SCSIRequest          req;
    uint32_t             slot_id;
    uint64_t             sim_req_id;
    uint64_t             io_seq;
    uint64_t             flush_cutoff_seq;
    uint64_t             sector;
    uint32_t             sector_count;
    uint32_t             zone_idx;
    uint64_t             zone_reset_gen;
    hds_opc_t            zbc_op;
    bool                 zbc_all;
    bool                 is_swr_write;
    bool                 need_fua;
    bool                 is_data_cmd;
    bool                 is_write_cmd;
    bool                 is_read_cmd;
    bool                 is_flush_cmd;
    bool                 is_zbc_cmd;
    bool                 sim_read_deferred;
    bool                 sim_read_queue_full;
    bool                 emul_data_sent;
    bool                 emul_need_write;
    bool                 sim_submitted;
    bool                 sim_done;
    bool                 backend_done;
    bool                 completed;
    bool                 in_inflight_writes;
    bool                 in_inflight_reads;
    bool                 in_deferred_writes;
    bool                 in_deferred_reads;
    bool                 in_pending_flushes;
    bool                 in_host_io;
    bool                 owns_swr_reservation;
    bool                 bk_payload_committed;
    bool                 bk_invalidated;
    bool                 holds_reset_zmeta;
    bool                 zmeta_alloc_failed;
    bool                 holds_wce_drain;
    bool                 is_mode_select_wce_drain;
    bool                 pending_new_wce;
    bool                 pending_new_rcd;
    bool                 cancel_notifier_added;
    bool                 needs_zmeta_sync;
    int                  final_scsi_status;
    uint64_t             snap_gen;
    uint64_t             reserved_snap_gen;
    hds_durable_zone_t  *pending_dur_tbl;
    HddSimFlushZoneSnap *flush_snaps;
    uint32_t             nr_flush_snaps;
    Notifier             cancel_notifier;
    int                  backend_ret;
    hds_status_t         sim_status;
    hds_ns_t             backend_done_ns;
    hds_ns_t             sim_done_ns;

    /* Snapshot of read validity spans captured at unified ordered point */
    hds_read_span_t      inline_spans[HDDSIM_INLINE_SPANS];
    hds_read_span_t     *spans;
    uint32_t             nr_spans;

    uint8_t             *buf;
    uint32_t             buflen;
    uint32_t             data_len;
    struct iovec         iov;
    QEMUIOVector         qiov;
    BlockAcctCookie      acct;

    QTAILQ_ENTRY(SCSIHddSimReq) wr_next;
    QTAILQ_ENTRY(SCSIHddSimReq) rd_next;
    QTAILQ_ENTRY(SCSIHddSimReq) defer_next;
    QTAILQ_ENTRY(SCSIHddSimReq) fence_next;
} SCSIHddSimReq;

/* Virtual Clock State for scsi-hddsim-fast (Event-Jump + Busy-Time Collector) */
typedef struct HddSimVClock {
    hds_ns_t    v_now;
    hds_ns_t    v_epoch_start;
    hds_ns_t    v_last_done;
    hds_ns_t    v_settled_done;
    int64_t     g_anchor_ns;
    int64_t     burst_start_ns;
    int64_t     wall_epoch_start_ns;
    uint64_t    think_credit_ns;
    uint64_t    v_think_ns;
    uint64_t    v_skip_ns;
    uint64_t    n_skips;
    uint64_t    epoch;
    uint32_t    outstanding;
    QEMUTimer  *gate_timer;
    QEMUBH     *jump_bh;
    bool        jump_bh_scheduled;
} HddSimVClock;

typedef struct HddSimModeOps {
    hds_ns_t (*query_now_locked)(SCSIHddSimBase *s);
    void     (*after_submit_locked)(SCSIHddSimBase *s);
    void     (*on_backend_ready_locked)(SCSIHddSimBase *s, SCSIHddSimReq *r);
    void     (*attach_ctx)(SCSIHddSimBase *s, AioContext *ctx);
    void     (*detach_ctx)(SCSIHddSimBase *s);
} HddSimModeOps;

struct SCSIHddSimBase {
    SCSIDevice             qdev;
    const HddSimModeOps   *mode_ops;
    QemuMutex              lock;
    QemuMutex              zmeta_io_lock;
    hds_disk_t            *hds;
    AioContext            *cur_ctx;
    bool                   fast_mode;
    bool                   created_anon_blk;

    /* Real-time mode pacing timer */
    QEMUTimer             *sim_timer;

    /* Fast-mode virtual clock & busy-time collector */
    HddSimVClock           vc;
    uint32_t               guest_qd;
    uint32_t               gate_burst_us;
    uint32_t               gate_react_us;
    uint32_t               coalesce_us;
    uint32_t               think_cap_ms;

    /* Backing store: either BlockBackend (SSD/file) or anonymous mmap DRAM */
    bool                   use_ram;
    uint8_t               *ram_ptr;
    size_t                 ram_bytes;

    /* Configurable QOM properties */
    uint32_t               nr_zones;
    uint32_t               pmr_zones;
    uint32_t               zone_size_mb;
    uint32_t               max_open_zones;
    uint32_t               ncq_depth;
    bool                   wce;
    bool                   rcd;
    bool                   urswrz;
    bool                   head_profile;
    bool                   default_wce;
    bool                   default_rcd;
    char                  *vendor;
    char                  *product;
    char                  *version;
    char                  *serial;
    char                  *zmeta_path;
    char                  *telemetry_path;

    /* Per-Zone Backend-Durable State & Clean-Shutdown Handlers */
    uint32_t               instance_id;
    hds_durable_zone_t    *dur_zones;
    HddSimZoneBk          *bk_zones;
    int                    zmeta_fd;
    uint32_t               zmeta_slot_idx;
    uint64_t               zmeta_gen_ctr;
    uint64_t               zmeta_written_gen;
    uint32_t               host_io_inflight;
    uint32_t               wce_draining_count;
    VMChangeStateEntry    *vmstate_entry;
    Notifier               exit_notifier;
    bool                   exit_notifier_added;

    /* Unified Read/Write Overlap & Flush Ordering Queues */
    uint64_t               io_seq_gen;
    QTAILQ_HEAD(, SCSIHddSimReq) inflight_writes;
    QTAILQ_HEAD(, SCSIHddSimReq) inflight_reads;
    QTAILQ_HEAD(, SCSIHddSimReq) deferred_writes;
    QTAILQ_HEAD(, SCSIHddSimReq) deferred_reads;
    QTAILQ_HEAD(, SCSIHddSimReq) pending_flushes;

    /* Active request table: entry != NULL <=> 1 simulator reference is held! */
    SCSIHddSimReq         *active_reqs[HDDSIM_MAX_ACTIVE_REQS];
    uint64_t               req_gen_ctr;
    uint64_t               backend_late_count;
    uint64_t               total_completed_ios;
};

extern const SCSIReqOps hddsim_common_req_ops;

SCSIRequest *hddsim_common_alloc_req(SCSIDevice *d, uint32_t tag, uint32_t lun,
                                     uint8_t *buf, void *hba_private);
void hddsim_common_realize(SCSIHddSimBase *s, const HddSimModeOps *mode_ops,
                           bool fast_mode, Error **errp);
void hddsim_common_unrealize(SCSIHddSimBase *s);
void hddsim_common_reset(SCSIHddSimBase *s);
bool hddsim_common_try_complete_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                       int *out_status);
void hddsim_common_deliver_completion(SCSIRequest *req, int status);
void hddsim_common_flush_deferred_unlocked(void);
void hddsim_common_write_telemetry_locked(SCSIHddSimBase *s, const char *event_tag,
                                          bool settled);

#endif /* HW_SCSI_HDDSIM_COMMON_H */
