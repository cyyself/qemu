/*
 * Shared Core for QEMU HGST HC620 ZBC Host-Managed SMR HDD Emulators
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hddsim-common.h"

#include <sys/mman.h>
#include "qemu/bswap.h"
#include "qemu/memalign.h"
#include "qemu/error-report.h"
#include "qemu/madvise.h"
#include "qapi/error.h"
#include "scsi/constants.h"
#include "hw/block/block.h"
#include "system/system.h"

typedef struct HddSimCompleteBH {
    SCSIRequest *req;
    int          status;
    bool         do_complete;
    bool         drop_ref;
} HddSimCompleteBH;

typedef struct HddSimDeferredItem {
    SCSIRequest *req;
    int          status;
    bool         do_complete;
    bool         drop_ref;
} HddSimDeferredItem;

typedef struct HddSimDeferredVec {
    HddSimDeferredItem *items;
    uint32_t            nr;
    uint32_t            cap;
} HddSimDeferredVec;

static __thread HddSimDeferredVec tls_deferred;

static void deferred_push(SCSIRequest *req, bool do_complete, int status, bool drop_ref)
{
    if (tls_deferred.nr >= tls_deferred.cap) {
        uint32_t ncap = tls_deferred.cap ? tls_deferred.cap * 2U : 128U;
        tls_deferred.items = g_renew(HddSimDeferredItem, tls_deferred.items, ncap);
        tls_deferred.cap = ncap;
    }
    tls_deferred.items[tls_deferred.nr++] = (HddSimDeferredItem){
        .req = req,
        .status = status,
        .do_complete = do_complete,
        .drop_ref = drop_ref,
    };
}

typedef struct HddSimWakeBatch {
    SCSIHddSimReq **writes;
    uint32_t        nr_writes;
    SCSIHddSimReq **reads;
    uint32_t        nr_reads;
    SCSIHddSimReq **flushes;
    uint32_t        nr_flushes;
} HddSimWakeBatch;

static void release_reset_zmeta_hold_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                            HddSimWakeBatch *wb);
static void run_wake_batch_unlocked(SCSIHddSimBase *s, HddSimWakeBatch *wb);
static void hddsim_ram_discard_zones(SCSIHddSimBase *s, uint64_t start_lba512,
                                     uint64_t nr_sec512);

static uint32_t next_hddsim_instance;

static void host_io_begin_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (!r->in_host_io) {
        r->in_host_io = true;
        s->host_io_inflight++;
    }
}

static void host_io_end_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (r->in_host_io) {
        r->in_host_io = false;
        if (s->host_io_inflight > 0) {
            s->host_io_inflight--;
        }
        s->vc.g_anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
}

static inline bool alloc_zmeta_gen_locked(SCSIHddSimBase *s, uint64_t *out_gen)
{
    if (s->zmeta_gen_ctr == UINT64_MAX) {
        *out_gen = 0ULL;
        return false;
    }
    *out_gen = ++s->zmeta_gen_ctr;
    return true;
}

static void release_wce_drain_hold_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (r->holds_wce_drain) {
        r->holds_wce_drain = false;
        if (s->wce_draining_count > 0) {
            s->wce_draining_count--;
        }
    }
}

static void commit_mode_select_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (!r->is_mode_select_wce_drain) {
        return;
    }
    r->is_mode_select_wce_drain = false;
    hds_set_wce(s->hds, r->pending_new_wce, s->mode_ops->query_now_locked(s));
    hds_set_rcd(s->hds, r->pending_new_rcd);
    s->mode_ops->after_submit_locked(s);
    s->wce = r->pending_new_wce;
    s->rcd = r->pending_new_rcd;
    if (!s->use_ram && s->qdev.conf.blk) {
        blk_set_enable_write_cache(s->qdev.conf.blk, r->pending_new_wce);
    }
}

static int zmeta_worker_fn(void *opaque)
{
    SCSIHddSimReq *r = (SCSIHddSimReq *)opaque;
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;
    if (!r->pending_dur_tbl) {
        return 0;
    }

    int rc = 0;
    uint64_t zone_sectors = (uint64_t)s->zone_size_mb * 2048ULL;
    qemu_mutex_lock(&s->zmeta_io_lock);
    if (r->snap_gen == 0ULL) {
        qemu_mutex_unlock(&s->zmeta_io_lock);
        return -EOVERFLOW;
    }
    uint64_t cur_written = qatomic_load_acquire(&s->zmeta_written_gen);
    if (r->snap_gen > cur_written) {
        hds_state_snapshot_t snap = {0};
        if (hds_build_snapshot_from_table(s->nr_zones, s->pmr_zones, zone_sectors,
                                          r->pending_dur_tbl, &snap) < 0) {
            rc = -EIO;
        } else {
            uint32_t target_slot = (s->zmeta_slot_idx + 1U) & 1U;
            if (hds_write_snapshot_slot(&snap, s->zmeta_path, &s->zmeta_fd,
                                        r->snap_gen, target_slot) < 0) {
                rc = -EIO;
            } else {
                s->zmeta_slot_idx = target_slot;
                qatomic_store_release(&s->zmeta_written_gen, r->snap_gen);
            }
            hds_free_snapshot(&snap);
        }
    }
    qemu_mutex_unlock(&s->zmeta_io_lock);
    return rc;
}

static void zmeta_aio_cb(void *opaque, int ret)
{
    SCSIHddSimReq *r = (SCSIHddSimReq *)opaque;
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;
    HddSimWakeBatch wb = {0};

    r->req.aiocb = NULL;
    g_free(r->pending_dur_tbl);
    r->pending_dur_tbl = NULL;

    qemu_mutex_lock(&s->lock);
    host_io_end_locked(s, r);
    int64_t vt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    hds_ns_t persist_done_ns = (vt > 0) ? (hds_ns_t)vt : 1ULL;
    if (!s->fast_mode && r->sim_done_ns > 0 &&
        persist_done_ns > r->sim_done_ns + 50000ULL &&
        !(r->backend_done_ns > r->sim_done_ns + 50000ULL)) {
        /* Count post-sim .zmeta persistence overruns in backend_late_count too! */
        s->backend_late_count++;
    }
    if (r->holds_reset_zmeta) {
        release_reset_zmeta_hold_locked(s, r, &wb);
    }
    if (!r->req.io_canceled && ret == 0 && r->final_scsi_status == GOOD) {
        commit_mode_select_locked(s, r);
    }
    release_wce_drain_hold_locked(s, r);
    qemu_mutex_unlock(&s->lock);

    hddsim_common_flush_deferred_unlocked();
    run_wake_batch_unlocked(s, &wb);

    if (r->req.io_canceled) {
        scsi_req_cancel_complete(&r->req);
    } else {
        int st = r->final_scsi_status;
        if (ret < 0 && st == GOOD) {
            scsi_req_build_sense(&r->req, SENSE_CODE(IO_ERROR));
            st = CHECK_CONDITION;
        }
        scsi_req_complete(&r->req, st);
    }
    scsi_req_unref(&r->req);
}

static void complete_on_req_ctx_unlocked(SCSIRequest *req, bool do_complete,
                                         int status, bool drop_ref)
{
    SCSIHddSimReq *r = DO_UPCAST(SCSIHddSimReq, req, req);
    SCSIHddSimBase *s = (SCSIHddSimBase *)req->dev;
    assert(!req->ctx || qemu_get_current_aio_context() == req->ctx);

    if (do_complete && !req->io_canceled) {
        if (r->pending_dur_tbl) {
            r->final_scsi_status = status;
            qemu_mutex_lock(&s->lock);
            host_io_begin_locked(s, r);
            qemu_mutex_unlock(&s->lock);
            scsi_req_ref(req);
            req->aiocb = thread_pool_submit_aio(zmeta_worker_fn, r, zmeta_aio_cb, r);
            if (drop_ref) {
                scsi_req_unref(req);
            }
            return;
        }
        HddSimWakeBatch wb = {0};
        qemu_mutex_lock(&s->lock);
        s->vc.g_anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (r->holds_reset_zmeta) {
            release_reset_zmeta_hold_locked(s, r, &wb);
        }
        if (status == GOOD) {
            commit_mode_select_locked(s, r);
        }
        release_wce_drain_hold_locked(s, r);
        qemu_mutex_unlock(&s->lock);
        hddsim_common_flush_deferred_unlocked();
        run_wake_batch_unlocked(s, &wb);
        scsi_req_complete(req, status);
    } else if (do_complete && req->io_canceled) {
        HddSimWakeBatch wb = {0};
        g_free(r->pending_dur_tbl);
        r->pending_dur_tbl = NULL;
        if (r->holds_reset_zmeta || r->holds_wce_drain) {
            qemu_mutex_lock(&s->lock);
            release_reset_zmeta_hold_locked(s, r, &wb);
            release_wce_drain_hold_locked(s, r);
            qemu_mutex_unlock(&s->lock);
            run_wake_batch_unlocked(s, &wb);
        }
    }

    if (drop_ref) {
        scsi_req_unref(req);
    }
}

static void complete_bh_cb(void *opaque)
{
    HddSimCompleteBH *b = (HddSimCompleteBH *)opaque;
    complete_on_req_ctx_unlocked(b->req, b->do_complete, b->status, b->drop_ref);
    g_free(b);
}

static void finalize_req_action_unlocked(SCSIRequest *req, bool do_complete,
                                         int status, bool drop_ref)
{
    if (!do_complete && !drop_ref) {
        return;
    }
    if (!req->ctx || qemu_get_current_aio_context() == req->ctx) {
        complete_on_req_ctx_unlocked(req, do_complete, status, drop_ref);
    } else {
        /* Cross-context fallback ONLY allowed when transferring an owned simulator ref! */
        assert(drop_ref);
        HddSimCompleteBH *b = g_new0(HddSimCompleteBH, 1);
        b->req = req;
        b->status = status;
        b->do_complete = do_complete;
        b->drop_ref = true;
        aio_bh_schedule_oneshot(req->ctx, complete_bh_cb, b);
    }
}

void hddsim_common_deliver_completion(SCSIRequest *req, int status)
{
    assert(!req->ctx || qemu_get_current_aio_context() == req->ctx);
    complete_on_req_ctx_unlocked(req, true, status, false);
}

/* Re-entrant deferred completion & ref-drop drain: steals TLS vector BEFORE iterating! */
void hddsim_common_flush_deferred_unlocked(void)
{
    while (tls_deferred.nr > 0) {
        HddSimDeferredItem *stolen = tls_deferred.items;
        uint32_t count = tls_deferred.nr;
        tls_deferred.items = NULL;
        tls_deferred.nr = 0;
        tls_deferred.cap = 0;

        for (uint32_t i = 0; i < count; i++) {
            HddSimDeferredItem it = stolen[i];
            finalize_req_action_unlocked(it.req, it.do_complete, it.status, it.drop_ref);
        }
        g_free(stolen);
    }
}

static inline void deferred_flush_unlocked(void)
{
    hddsim_common_flush_deferred_unlocked();
}

static SCSISense hddsim_status_to_sense(hds_status_t st)
{
    switch (st) {
    case HDS_ERR_LBA_RANGE:
        return SENSE_CODE(LBA_OUT_OF_RANGE); /* 05 / 21 / 00 */
    case HDS_ERR_UNALIGNED_WP:
        return (SCSISense){ .key = ILLEGAL_REQUEST, .asc = 0x21, .ascq = 0x04 };
    case HDS_ERR_WRITE_BOUNDARY:
        return (SCSISense){ .key = ILLEGAL_REQUEST, .asc = 0x21, .ascq = 0x05 };
    case HDS_ERR_READ_UNWRITTEN:
        return (SCSISense){ .key = ILLEGAL_REQUEST, .asc = 0x21, .ascq = 0x06 };
    case HDS_ERR_READ_BOUNDARY:
        return (SCSISense){ .key = ILLEGAL_REQUEST, .asc = 0x21, .ascq = 0x07 };
    case HDS_ERR_ZONE_RESOURCES:
        return (SCSISense){ .key = DATA_PROTECT, .asc = 0x55, .ascq = 0x0e };
    case HDS_ERR_ZONE_FULL:
    case HDS_ERR_INVALID_FIELD:
    default:
        return SENSE_CODE(INVALID_FIELD); /* 05 / 24 / 00 */
    }
}

static void hddsim_check_condition_now(SCSIHddSimReq *r, SCSISense sense)
{
    scsi_req_build_sense(&r->req, sense);
    hddsim_common_deliver_completion(&r->req, CHECK_CONDITION);
}

/* Per-Zone Backend Write & Durability Tracking */
static void bk_zone_record_write_locked(HddSimZoneBk *bz, uint64_t lba512, uint32_t len512)
{
    if (len512 == 0) {
        return;
    }
    uint64_t end = lba512 + len512;
    if (end <= bz->contiguous_bk_wp) {
        return;
    }
    if (lba512 <= bz->contiguous_bk_wp) {
        bz->contiguous_bk_wp = end;
    } else {
        if (bz->nr_ooo >= bz->cap_ooo) {
            uint32_t ncap = bz->cap_ooo ? bz->cap_ooo * 2U : 16U;
            bz->ooo = g_renew(HddSimBkExt, bz->ooo, ncap);
            bz->cap_ooo = ncap;
        }
        uint32_t pos = bz->nr_ooo;
        while (pos > 0 && bz->ooo[pos - 1U].lba512 > lba512) {
            bz->ooo[pos] = bz->ooo[pos - 1U];
            pos--;
        }
        bz->ooo[pos] = (HddSimBkExt){ .lba512 = lba512, .len512 = len512 };
        bz->nr_ooo++;
        return;
    }

    uint32_t drop = 0;
    while (drop < bz->nr_ooo && bz->ooo[drop].lba512 <= bz->contiguous_bk_wp) {
        uint64_t ce = bz->ooo[drop].lba512 + bz->ooo[drop].len512;
        if (ce > bz->contiguous_bk_wp) {
            bz->contiguous_bk_wp = ce;
        }
        drop++;
    }
    if (drop > 0) {
    memmove(bz->ooo, bz->ooo + drop, (bz->nr_ooo - drop) * sizeof(HddSimBkExt));
    bz->nr_ooo -= drop;
    }
}

static void bk_zone_truncate_above_locked(HddSimZoneBk *bz, uint64_t cut_lba)
{
    if (bz->contiguous_bk_wp > cut_lba) {
        bz->contiguous_bk_wp = cut_lba;
    }
    if (bz->flushed_bk_wp > cut_lba) {
        bz->flushed_bk_wp = cut_lba;
    }
    uint32_t keep = 0;
    for (uint32_t i = 0; i < bz->nr_ooo; i++) {
        uint64_t es = bz->ooo[i].lba512;
        uint64_t ee = es + bz->ooo[i].len512;
        if (es >= cut_lba) {
            continue;
        }
        if (ee > cut_lba) {
            bz->ooo[i].len512 = (uint32_t)(cut_lba - es);
        }
        bz->ooo[keep++] = bz->ooo[i];
    }
    bz->nr_ooo = keep;
}

static void rollback_uncommitted_swr_write_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (!r->owns_swr_reservation || r->bk_payload_committed || r->bk_invalidated) {
        return;
    }
    r->owns_swr_reservation = false;
    if (r->zone_idx < s->nr_zones && s->bk_zones &&
        s->bk_zones[r->zone_idx].reset_gen == r->zone_reset_gen) {
        bk_zone_truncate_above_locked(&s->bk_zones[r->zone_idx], r->sector);
        SCSIHddSimReq *w;
        QTAILQ_FOREACH(w, &s->inflight_writes, wr_next) {
            if (w != r && w->owns_swr_reservation && !w->bk_payload_committed &&
                w->zone_idx == r->zone_idx &&
                w->zone_reset_gen == r->zone_reset_gen &&
                w->io_seq > r->io_seq && w->sector >= r->sector) {
                w->owns_swr_reservation = false;
                w->bk_invalidated = true;
                w->sim_status = HDS_ERR_UNALIGNED_WP;
            }
        }
    }
}

/* Sparse O(dirty_bk_zones) snapshot of backend-written SWR frontiers */
static void snapshot_flush_bk_frontiers_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    g_free(r->flush_snaps);
    r->flush_snaps = NULL;
    r->nr_flush_snaps = 0;

    uint32_t dirty_cnt = 0;
    for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
        if (s->bk_zones[z].contiguous_bk_wp > s->bk_zones[z].flushed_bk_wp) {
            dirty_cnt++;
        }
    }
    if (dirty_cnt == 0) {
        return;
    }
    r->flush_snaps = g_new0(HddSimFlushZoneSnap, dirty_cnt);
    uint32_t idx = 0;
    for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
        if (s->bk_zones[z].contiguous_bk_wp > s->bk_zones[z].flushed_bk_wp) {
            r->flush_snaps[idx++] = (HddSimFlushZoneSnap){
                .zone_idx = z,
                .bk_wp    = s->bk_zones[z].contiguous_bk_wp,
                .rgen     = s->bk_zones[z].reset_gen,
            };
        }
    }
    r->nr_flush_snaps = idx;
}

static void apply_flushed_bk_frontiers_locked(SCSIHddSimBase *s, const SCSIHddSimReq *r)
{
    if (!r->flush_snaps || r->nr_flush_snaps == 0) {
        return;
    }
    for (uint32_t i = 0; i < r->nr_flush_snaps; i++) {
        uint32_t z = r->flush_snaps[i].zone_idx;
        if (z >= s->pmr_zones && z < s->nr_zones &&
            s->bk_zones[z].reset_gen == r->flush_snaps[i].rgen &&
            r->flush_snaps[i].bk_wp > s->bk_zones[z].flushed_bk_wp) {
            s->bk_zones[z].flushed_bk_wp = r->flush_snaps[i].bk_wp;
        }
    }
}

/* Update s->dur_zones ONLY with frontiers provably durable on BOTH backend and simulator!
 * Returns < 0 if an FUA write's own sector range could not be proven durable. */
static int update_proven_durable_zones_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    uint64_t zsec = (uint64_t)s->zone_size_mb * 2048ULL;

    if (r->is_write_cmd && r->is_swr_write && r->need_fua) {
        uint32_t z = r->zone_idx;
        uint64_t z_start = (uint64_t)z * zsec;
        uint64_t z_end = z_start + zsec;
        uint64_t sim_wp = 0, sim_ve = 0, sim_rgen = 0;
        bool sim_fin = false;
        hds_query_zone_durable(s->hds, z, &sim_wp, &sim_ve, &sim_fin, &sim_rgen);
        if (sim_rgen == r->zone_reset_gen && s->bk_zones[z].reset_gen == r->zone_reset_gen) {
            if (s->bk_zones[z].dur_reset_gen != sim_rgen) {
                s->dur_zones[z] = (hds_durable_zone_t){
                    .wp = z_start, .ve = z_start, .type = HDS_ZT_SWR, .cond = HDS_ZC_EMPTY
                };
                s->bk_zones[z].dur_reset_gen = sim_rgen;
            }
            uint64_t req_end = r->sector + r->sector_count;
            uint64_t prov_ve = MIN(sim_wp, MIN(sim_ve, MIN(s->bk_zones[z].flushed_bk_wp, req_end)));
            if (prov_ve < req_end) {
                /* Refuse to acknowledge an FUA write whose prefix is not proven backend+sim durable! */
                return -EIO;
            }
            if (prov_ve > s->dur_zones[z].ve) {
                s->dur_zones[z].ve = prov_ve;
            }
            if (prov_ve > s->dur_zones[z].wp) {
                s->dur_zones[z].wp = prov_ve;
                s->dur_zones[z].cond = (prov_ve == z_end) ? HDS_ZC_FULL
                                       : ((prov_ve == z_start) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED);
            }
        }
        return 0;
    }

    if (r->is_zbc_cmd) {
        /* Note: ZONE_RESET & ZONE_RESET_ALL already installed EMPTY in s->dur_zones in
         * submission order under s->lock; do NOT replay EMPTY at completion so a newer
         * FINISH/FUA in that generation can never be overwritten! */
        if (r->zbc_op == HDS_OP_ZONE_FINISH) {
            uint32_t z_lo = r->zbc_all ? s->pmr_zones : r->zone_idx;
            uint32_t z_hi = r->zbc_all ? s->nr_zones : (r->zone_idx + 1U);
            for (uint32_t z = z_lo; z < z_hi && z < s->nr_zones; z++) {
                uint64_t z_end = (uint64_t)(z + 1U) * zsec;
                uint64_t sim_wp = 0, sim_ve = 0, sim_rgen = 0;
                bool sim_fin = false;
                hds_query_zone_durable(s->hds, z, &sim_wp, &sim_ve, &sim_fin, &sim_rgen);
                if (!r->zbc_all && sim_rgen != r->zone_reset_gen) {
                    continue;
                }
                if (sim_rgen == s->bk_zones[z].reset_gen && sim_fin &&
                    s->bk_zones[z].flushed_bk_wp >= sim_ve) {
                    s->dur_zones[z] = (hds_durable_zone_t){
                        .wp = z_end, .ve = sim_ve, .type = HDS_ZT_SWR, .cond = HDS_ZC_FULL
                    };
                    s->bk_zones[z].dur_reset_gen = sim_rgen;
                }
            }
        }
        return 0;
    }

    if (r->is_flush_cmd) {
        for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
            uint64_t z_start = (uint64_t)z * zsec;
            uint64_t z_end = z_start + zsec;
            uint64_t sim_wp = 0, sim_ve = 0, sim_rgen = 0;
            bool sim_fin = false;
            hds_query_zone_durable(s->hds, z, &sim_wp, &sim_ve, &sim_fin, &sim_rgen);
            if (sim_rgen != s->bk_zones[z].reset_gen) {
                continue;
            }
            if (s->bk_zones[z].dur_reset_gen != sim_rgen) {
                s->dur_zones[z] = (hds_durable_zone_t){
                    .wp = z_start, .ve = z_start, .type = HDS_ZT_SWR, .cond = HDS_ZC_EMPTY
                };
                s->bk_zones[z].dur_reset_gen = sim_rgen;
            }
            uint64_t bk_fl = s->bk_zones[z].flushed_bk_wp;
            uint64_t prov_ve = MIN(sim_wp, MIN(sim_ve, bk_fl));
            bool full_ok = (sim_fin && bk_fl >= sim_ve) || (prov_ve == z_end);
            uint64_t prov_wp = full_ok ? z_end : prov_ve;
            if (prov_wp >= s->dur_zones[z].wp || s->dur_zones[z].wp > z_end) {
                s->dur_zones[z] = (hds_durable_zone_t){
                    .wp = prov_wp,
                    .ve = prov_ve,
                    .type = HDS_ZT_SWR,
                    .cond = full_ok ? HDS_ZC_FULL
                            : ((prov_wp == z_start) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED),
                };
            }
        }
    }
    return 0;
}

bool hddsim_common_try_complete_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                       int *out_status)
{
    *out_status = GOOD;

    if (r->completed || r->req.io_canceled || !r->backend_done || !r->sim_done) {
        return false;
    }
    r->completed = true;

    if (!s->fast_mode && r->backend_done_ns > 0 && r->sim_done_ns > 0 &&
        r->backend_done_ns > r->sim_done_ns + 50000ULL) {
        s->backend_late_count++;
    }
    s->total_completed_ios++;

    if (r->backend_ret < 0) {
        SCSISense sense = SENSE_CODE(IO_ERROR);
        int status = scsi_sense_from_errno(-r->backend_ret, &sense);
        if (status == CHECK_CONDITION) {
            scsi_req_build_sense(&r->req, sense);
        }
        *out_status = status;
        return true;
    }

    if (r->sim_status != HDS_OK) {
        scsi_req_build_sense(&r->req, hddsim_status_to_sense(r->sim_status));
        *out_status = CHECK_CONDITION;
        return true;
    }

    if (r->zmeta_alloc_failed) {
        scsi_req_build_sense(&r->req, SENSE_CODE(IO_ERROR));
        *out_status = CHECK_CONDITION;
        return true;
    }

    /* Copy proven-durable zone table; dual-slot CRC+fdatasync run on worker thread! */
    if (!s->use_ram && s->dur_zones &&
        (r->needs_zmeta_sync || (r->is_write_cmd && r->is_swr_write && r->need_fua))) {
        bool want_sync = r->needs_zmeta_sync && s->zmeta_path && *s->zmeta_path;
        bool can_reuse_reserved = (r->reserved_snap_gen != 0ULL &&
                                   r->reserved_snap_gen == s->zmeta_gen_ctr);
        if (want_sync && !can_reuse_reserved && s->zmeta_gen_ctr == UINT64_MAX) {
            scsi_req_build_sense(&r->req, SENSE_CODE(IO_ERROR));
            *out_status = CHECK_CONDITION;
            return true;
        }
        if (update_proven_durable_zones_locked(s, r) < 0) {
            scsi_req_build_sense(&r->req, SENSE_CODE(IO_ERROR));
            *out_status = CHECK_CONDITION;
            return true;
        }
        if (want_sync) {
            uint64_t sgen = 0ULL;
            if (can_reuse_reserved) {
                sgen = r->reserved_snap_gen;
                r->reserved_snap_gen = 0ULL;
            } else if (!alloc_zmeta_gen_locked(s, &sgen)) {
                scsi_req_build_sense(&r->req, SENSE_CODE(IO_ERROR));
                *out_status = CHECK_CONDITION;
                return true;
            }
            size_t tbl_bytes = (size_t)s->nr_zones * sizeof(hds_durable_zone_t);
            r->pending_dur_tbl = g_memdup2(s->dur_zones, tbl_bytes);
            r->snap_gen = sgen;
        }
    }

    *out_status = GOOD;
    return true;
}

static void hddsim_on_sim_done_locked(void *user_ctx, uint64_t req_id,
                                      hds_status_t status, hds_ns_t done_ns,
                                      uint64_t out_lba512)
{
    (void)out_lba512;
    SCSIHddSimBase *s = (SCSIHddSimBase *)user_ctx;
    uint32_t slot = (uint32_t)(req_id & 0xFFFFU);
    if (slot >= HDDSIM_MAX_ACTIVE_REQS) {
        return;
    }
    SCSIHddSimReq *r = s->active_reqs[slot];
    if (!r || r->sim_req_id != req_id) {
        return;
    }

    s->active_reqs[slot] = NULL;
    r->sim_done = true;
    r->sim_status = status;
    r->sim_done_ns = done_ns;

    if (s->fast_mode && s->vc.outstanding > 0) {
        s->vc.outstanding--;
    }
    if (done_ns > s->vc.v_last_done) {
        s->vc.v_last_done = done_ns;
    }

    int cstatus = GOOD;
    bool should_complete = false;
    if (!r->req.io_canceled) {
        should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
    }
    deferred_push(&r->req, should_complete, cstatus, true);
}

static int hddsim_alloc_slot_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    for (uint32_t i = 0; i < HDDSIM_MAX_ACTIVE_REQS; i++) {
        if (!s->active_reqs[i]) {
            uint64_t gen = ++s->req_gen_ctr;
            r->slot_id = i;
            r->sim_req_id = (gen << 16) | (uint64_t)i;
            s->active_reqs[i] = r;
            return 0;
        }
    }
    return -1;
}

static hds_status_t hddsim_submit_engine_at_nodrain_locked(SCSIHddSimBase *s,
                                                           SCSIHddSimReq *r,
                                                           hds_ns_t sub_now,
                                                           hds_opc_t op,
                                                           uint64_t lba512,
                                                           uint32_t nr_sec512,
                                                           uint32_t flags)
{
    if (hddsim_alloc_slot_locked(s, r) < 0) {
        return HDS_ERR_QUEUE_FULL;
    }
    r->sim_submitted = true;
    scsi_req_ref(&r->req);

    hds_status_t st = hds_submit_ex(s->hds, sub_now, r->sim_req_id,
                                    op, lba512, nr_sec512, flags);
    if (st == HDS_ERR_QUEUE_FULL) {
        s->active_reqs[r->slot_id] = NULL;
        r->sim_submitted = false;
        scsi_req_unref(&r->req);
        return st;
    }
    if (s->fast_mode) {
        s->vc.outstanding++;
    }
    return st;
}

static void hddsim_finish_submit_drain_locked(SCSIHddSimBase *s)
{
    hds_drain_cbs(s->hds);
    s->mode_ops->after_submit_locked(s);
}

static hds_ns_t advance_and_drain_due_locked(SCSIHddSimBase *s)
{
    hds_ns_t sub_now = s->mode_ops->query_now_locked(s);
    if (s->hds) {
        hds_advance(s->hds, sub_now);
        hds_drain_cbs(s->hds);
    }
    return sub_now;
}

static hds_status_t hddsim_submit_engine_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                                hds_opc_t op, uint64_t lba512,
                                                uint32_t nr_sec512, uint32_t flags)
{
    hds_ns_t sub_now = s->mode_ops->query_now_locked(s);
    hds_status_t st = hddsim_submit_engine_at_nodrain_locked(s, r, sub_now, op,
                                                             lba512, nr_sec512, flags);
    hddsim_finish_submit_drain_locked(s);
    return st;
}

static void hddsim_commit_write_payload_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (!s->hds || !r->sim_submitted) {
        return;
    }
    hds_commit_write_payload(s->hds, r->sector, r->sector_count, r->sim_req_id);
    hds_drain_cbs(s->hds);
    s->mode_ops->after_submit_locked(s);
}

static void hddsim_cancel_sim_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (!r->sim_submitted || r->slot_id >= HDDSIM_MAX_ACTIVE_REQS || !s->hds) {
        return;
    }
    if (s->active_reqs[r->slot_id] == r) {
        if (hds_cancel(s->hds, r->sim_req_id, s->mode_ops->query_now_locked(s))) {
            s->active_reqs[r->slot_id] = NULL;
            if (s->fast_mode && s->vc.outstanding > 0) {
                s->vc.outstanding--;
            }
            deferred_push(&r->req, false, GOOD, true);
            hds_drain_cbs(s->hds);
            s->mode_ops->after_submit_locked(s);
        }
    }
}

static void hddsim_drop_all_sim_refs_locked(SCSIHddSimBase *s)
{
    for (uint32_t i = 0; i < HDDSIM_MAX_ACTIVE_REQS; i++) {
        if (s->active_reqs[i]) {
            SCSIHddSimReq *r = s->active_reqs[i];
            s->active_reqs[i] = NULL;
            deferred_push(&r->req, false, GOOD, true);
        }
    }
    s->vc.outstanding = 0;
}

static void hddsim_populate_read_spans_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (r->spans && r->spans != r->inline_spans) {
        g_free(r->spans);
    }
    r->spans = NULL;
    r->nr_spans = 0;
    uint32_t needed = hds_read_spans(s->hds, r->sector, r->sector_count,
                                     r->inline_spans, HDDSIM_INLINE_SPANS);
    if (needed <= HDDSIM_INLINE_SPANS) {
        r->spans = r->inline_spans;
        r->nr_spans = needed;
    } else {
        r->spans = g_new0(hds_read_span_t, needed);
        r->nr_spans = hds_read_spans(s->hds, r->sector, r->sector_count, r->spans, needed);
    }
}

/* Overlap, Reset-Persistence, & Flush Barrier Helpers */
static bool lba_ranges_overlap(uint64_t a_sec, uint32_t a_len, uint64_t b_sec, uint32_t b_len)
{
    uint64_t a_end = a_sec + a_len;
    uint64_t b_end = b_sec + b_len;
    return (a_sec < b_end) && (b_sec < a_end);
}

static bool has_overlapping_inflight_write_locked(const SCSIHddSimBase *s,
                                                  uint64_t sec, uint32_t len,
                                                  uint64_t max_io_seq_excl)
{
    SCSIHddSimReq *w;
    QTAILQ_FOREACH(w, &s->inflight_writes, wr_next) {
        if (w->io_seq < max_io_seq_excl &&
            lba_ranges_overlap(sec, len, w->sector, w->sector_count)) {
            return true;
        }
    }
    return false;
}

static bool has_overlapping_inflight_read_locked(const SCSIHddSimBase *s,
                                                 uint64_t sec, uint32_t len,
                                                 uint64_t max_io_seq_excl)
{
    SCSIHddSimReq *rd;
    QTAILQ_FOREACH(rd, &s->inflight_reads, rd_next) {
        if (rd->io_seq < max_io_seq_excl &&
            lba_ranges_overlap(sec, len, rd->sector, rd->sector_count)) {
            return true;
        }
    }
    return false;
}

static bool write_blocked_by_pending_locked(const SCSIHddSimBase *s, const SCSIHddSimReq *r)
{
    /* Stale pre-reset SWR writes never touch RAM or BlockBackend in hddsim_do_write_backend(),
     * so they must NEVER wait on post-reset discard/zmeta holds or form wait cycles! */
    if (r->is_swr_write && s->hds &&
        hds_zone_reset_gen_at(s->hds, r->sector) != r->zone_reset_gen) {
        return false;
    }
    if (has_overlapping_inflight_write_locked(s, r->sector, r->sector_count, r->io_seq)) {
        return true;
    }
    if (has_overlapping_inflight_read_locked(s, r->sector, r->sector_count, r->io_seq)) {
        return true;
    }
    if (s->use_ram && r->is_swr_write && r->zone_idx < s->nr_zones &&
        s->bk_zones[r->zone_idx].ram_pending_discard &&
        r->io_seq > s->bk_zones[r->zone_idx].ram_discard_cutoff_seq) {
        return true;
    }
    if (!s->use_ram && r->is_swr_write && r->zone_idx < s->nr_zones &&
        s->bk_zones[r->zone_idx].pending_reset_zmeta > 0) {
        return true;
    }
    return false;
}

static bool has_inflight_writes_up_to_locked(const SCSIHddSimBase *s, uint64_t cutoff_seq)
{
    SCSIHddSimReq *w;
    QTAILQ_FOREACH(w, &s->inflight_writes, wr_next) {
        if (w->io_seq <= cutoff_seq) {
            return true;
        }
    }
    return false;
}

static void unlink_inflight_read_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    if (!r->in_inflight_reads) {
        return;
    }
    QTAILQ_REMOVE(&s->inflight_reads, r, rd_next);
    r->in_inflight_reads = false;
    if (s->use_ram && s->bk_zones) {
        uint64_t zsec = (uint64_t)s->zone_size_mb * 2048ULL;
        uint32_t z0 = (uint32_t)(r->sector / zsec);
        uint32_t z1 = (uint32_t)((r->sector + r->sector_count - 1U) / zsec);
        for (uint32_t z = z0; z <= z1 && z < s->nr_zones; z++) {
            uint64_t zlba = (uint64_t)z * zsec;
            if (s->bk_zones[z].ram_pending_discard &&
                !has_overlapping_inflight_read_locked(
                    s, zlba, (uint32_t)zsec, s->bk_zones[z].ram_discard_cutoff_seq)) {
                s->bk_zones[z].ram_pending_discard = false;
                s->bk_zones[z].ram_discard_cutoff_seq = 0ULL;
                hddsim_ram_discard_zones(s, zlba, zsec);
            }
        }
    }
}

static void collect_unblocked_waiters_locked(SCSIHddSimBase *s, HddSimWakeBatch *wb)
{
    memset(wb, 0, sizeof(*wb));
    bool progressed;
    do {
        progressed = false;
        SCSIHddSimReq *it, *next;

        QTAILQ_FOREACH_SAFE(it, &s->deferred_writes, defer_next, next) {
            if (!write_blocked_by_pending_locked(s, it)) {
                QTAILQ_REMOVE(&s->deferred_writes, it, defer_next);
                it->in_deferred_writes = false;
                wb->writes = g_renew(SCSIHddSimReq *, wb->writes, wb->nr_writes + 1U);
                wb->writes[wb->nr_writes++] = it;
                progressed = true;
            }
        }

        QTAILQ_FOREACH_SAFE(it, &s->deferred_reads, defer_next, next) {
            if (!has_overlapping_inflight_write_locked(s, it->sector, it->sector_count,
                                                       it->io_seq)) {
                QTAILQ_REMOVE(&s->deferred_reads, it, defer_next);
                it->in_deferred_reads = false;
                progressed = true;
                if (!it->req.io_canceled && s->hds) {
                    if (it->sim_read_deferred) {
                        it->sim_read_deferred = false;
                        hds_status_t st = hddsim_submit_engine_locked(
                            s, it, HDS_OP_READ, it->sector, it->sector_count,
                            it->need_fua ? HDS_REQ_FUA : 0U);
                        if (st == HDS_ERR_QUEUE_FULL) {
                            it->sim_read_queue_full = true;
                            unlink_inflight_read_locked(s, it);
                        } else if (st == HDS_OK) {
                            hddsim_populate_read_spans_locked(s, it);
                        } else {
                            unlink_inflight_read_locked(s, it);
                            it->backend_done = true;
                            it->backend_done_ns = 1ULL;
                            s->mode_ops->on_backend_ready_locked(s, it);
                        }
                    } else {
                        hddsim_populate_read_spans_locked(s, it);
                    }
                } else {
                    unlink_inflight_read_locked(s, it);
                }
                wb->reads = g_renew(SCSIHddSimReq *, wb->reads, wb->nr_reads + 1U);
                wb->reads[wb->nr_reads++] = it;
            }
        }

        QTAILQ_FOREACH_SAFE(it, &s->pending_flushes, fence_next, next) {
            if (!has_inflight_writes_up_to_locked(s, it->flush_cutoff_seq)) {
                QTAILQ_REMOVE(&s->pending_flushes, it, fence_next);
                it->in_pending_flushes = false;
                if (!it->req.io_canceled) {
                    snapshot_flush_bk_frontiers_locked(s, it);
                }
                wb->flushes = g_renew(SCSIHddSimReq *, wb->flushes, wb->nr_flushes + 1U);
                wb->flushes[wb->nr_flushes++] = it;
                progressed = true;
            }
        }
    } while (progressed);
}

static void release_reset_zmeta_hold_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                            HddSimWakeBatch *wb)
{
    memset(wb, 0, sizeof(*wb));
    if (!r->holds_reset_zmeta) {
        return;
    }
    r->holds_reset_zmeta = false;
    if (r->zbc_op == HDS_OP_ZONE_RESET && r->zone_idx < s->nr_zones) {
        if (s->bk_zones[r->zone_idx].pending_reset_zmeta > 0) {
            s->bk_zones[r->zone_idx].pending_reset_zmeta--;
        }
    } else if (r->zbc_op == HDS_OP_ZONE_RESET_ALL) {
        for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
            if (s->bk_zones[z].pending_reset_zmeta > 0) {
                s->bk_zones[z].pending_reset_zmeta--;
            }
        }
    }
    collect_unblocked_waiters_locked(s, wb);
}

static void retire_inflight_read_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                        HddSimWakeBatch *wb)
{
    memset(wb, 0, sizeof(*wb));
    if (r->in_inflight_reads) {
        unlink_inflight_read_locked(s, r);
        collect_unblocked_waiters_locked(s, wb);
    }
}

static void retire_inflight_write_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                         HddSimWakeBatch *wb)
{
    memset(wb, 0, sizeof(*wb));
    if (r->in_inflight_writes) {
        QTAILQ_REMOVE(&s->inflight_writes, r, wr_next);
        r->in_inflight_writes = false;
        s->mode_ops->after_submit_locked(s);
        collect_unblocked_waiters_locked(s, wb);
    }
}

static void hddsim_do_read_backend(SCSIHddSimBase *s, SCSIHddSimReq *r);
static void hddsim_do_write_backend(SCSIHddSimBase *s, SCSIHddSimReq *r);
static void hddsim_aio_flush_cb(void *opaque, int ret);

typedef enum {
    WAKE_KIND_WRITE = 1,
    WAKE_KIND_READ  = 2,
    WAKE_KIND_FLUSH = 3,
} HddSimWakeKind;

typedef struct HddSimWakeBH {
    SCSIHddSimBase *s;
    SCSIHddSimReq  *r;
    HddSimWakeKind  kind;
} HddSimWakeBH;

static void execute_wake_item_on_ctx(SCSIHddSimBase *s, SCSIHddSimReq *r, HddSimWakeKind kind)
{
    assert(!r->req.ctx || qemu_get_current_aio_context() == r->req.ctx);
    if (kind == WAKE_KIND_WRITE) {
        if (!r->req.io_canceled) {
            hddsim_do_write_backend(s, r);
        }
        scsi_req_unref(&r->req);
    } else if (kind == WAKE_KIND_READ) {
        if (!r->req.io_canceled) {
            if (r->sim_read_queue_full) {
                hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
            } else if (!r->backend_done) {
                hddsim_do_read_backend(s, r);
            }
        }
        scsi_req_unref(&r->req);
    } else if (kind == WAKE_KIND_FLUSH) {
        if (r->req.io_canceled) {
            qemu_mutex_lock(&s->lock);
            host_io_end_locked(s, r);
            qemu_mutex_unlock(&s->lock);
            block_acct_done(blk_get_stats(s->qdev.conf.blk), &r->acct);
            scsi_req_unref(&r->req);
        } else {
            qemu_mutex_lock(&s->lock);
            host_io_begin_locked(s, r);
            qemu_mutex_unlock(&s->lock);
            r->req.aiocb = blk_aio_flush(s->qdev.conf.blk, hddsim_aio_flush_cb, r);
        }
    }
}

static void wake_item_bh_cb(void *opaque)
{
    HddSimWakeBH *b = (HddSimWakeBH *)opaque;
    execute_wake_item_on_ctx(b->s, b->r, b->kind);
    g_free(b);
}

static void dispatch_wake_item(SCSIHddSimBase *s, SCSIHddSimReq *r, HddSimWakeKind kind)
{
    if (!r->req.ctx || qemu_get_current_aio_context() == r->req.ctx) {
        execute_wake_item_on_ctx(s, r, kind);
    } else {
        HddSimWakeBH *b = g_new0(HddSimWakeBH, 1);
        b->s = s;
        b->r = r;
        b->kind = kind;
        aio_bh_schedule_oneshot(r->req.ctx, wake_item_bh_cb, b);
    }
}

static void run_wake_batch_unlocked(SCSIHddSimBase *s, HddSimWakeBatch *wb)
{
    for (uint32_t i = 0; i < wb->nr_writes; i++) {
        dispatch_wake_item(s, wb->writes[i], WAKE_KIND_WRITE);
    }
    g_free(wb->writes);

    for (uint32_t i = 0; i < wb->nr_reads; i++) {
        dispatch_wake_item(s, wb->reads[i], WAKE_KIND_READ);
    }
    g_free(wb->reads);

    for (uint32_t i = 0; i < wb->nr_flushes; i++) {
        dispatch_wake_item(s, wb->flushes[i], WAKE_KIND_FLUSH);
    }
    g_free(wb->flushes);
}

static void hddsim_req_cancel_notify(Notifier *n, void *data)
{
    (void)data;
    SCSIHddSimReq *r = container_of(n, SCSIHddSimReq, cancel_notifier);
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;
    bool drop_defer_ref = false;
    bool drop_fence_ref = false;
    HddSimWakeBatch wb1 = {0}, wb2 = {0}, wb3 = {0};

    qemu_mutex_lock(&s->lock);
    host_io_end_locked(s, r);
    if (r->in_deferred_writes) {
        QTAILQ_REMOVE(&s->deferred_writes, r, defer_next);
        r->in_deferred_writes = false;
        drop_defer_ref = true;
    }
    if (r->in_deferred_reads) {
        QTAILQ_REMOVE(&s->deferred_reads, r, defer_next);
        r->in_deferred_reads = false;
        drop_defer_ref = true;
    }
    if (r->in_pending_flushes) {
        QTAILQ_REMOVE(&s->pending_flushes, r, fence_next);
        r->in_pending_flushes = false;
        drop_fence_ref = true;
    }
    rollback_uncommitted_swr_write_locked(s, r);
    hddsim_cancel_sim_locked(s, r);
    release_reset_zmeta_hold_locked(s, r, &wb1);
    release_wce_drain_hold_locked(s, r);
    retire_inflight_write_locked(s, r, &wb2);
    retire_inflight_read_locked(s, r, &wb3);
    qemu_mutex_unlock(&s->lock);

    deferred_flush_unlocked();
    run_wake_batch_unlocked(s, &wb1);
    run_wake_batch_unlocked(s, &wb2);
    run_wake_batch_unlocked(s, &wb3);

    if (drop_defer_ref) {
        scsi_req_unref(&r->req);
    }
    if (drop_fence_ref) {
        if (!s->use_ram && s->qdev.conf.blk) {
            block_acct_done(blk_get_stats(s->qdev.conf.blk), &r->acct);
        }
        scsi_req_unref(&r->req);
    }
}

static void arm_cancel_notifier(SCSIHddSimReq *r)
{
    if (!r->cancel_notifier_added) {
        r->cancel_notifier.notify = hddsim_req_cancel_notify;
        notifier_list_add(&r->req.cancel_notifiers, &r->cancel_notifier);
        r->cancel_notifier_added = true;
    }
}

static void hddsim_free_req(SCSIRequest *req)
{
    SCSIHddSimReq *r = DO_UPCAST(SCSIHddSimReq, req, req);
    SCSIHddSimBase *s = (SCSIHddSimBase *)req->dev;
    if ((r->in_host_io || r->holds_wce_drain) && s) {
        qemu_mutex_lock(&s->lock);
        host_io_end_locked(s, r);
        release_wce_drain_hold_locked(s, r);
        qemu_mutex_unlock(&s->lock);
    }
    if (r->cancel_notifier_added) {
        notifier_remove(&r->cancel_notifier);
        r->cancel_notifier_added = false;
    }
    g_free(r->pending_dur_tbl);
    r->pending_dur_tbl = NULL;
    g_free(r->flush_snaps);
    r->flush_snaps = NULL;
    r->nr_flush_snaps = 0;
    if (r->buf) {
        qemu_vfree(r->buf);
        r->buf = NULL;
    }
    if (r->spans && r->spans != r->inline_spans) {
        g_free(r->spans);
        r->spans = NULL;
    }
}

static uint8_t *hddsim_get_buf(SCSIRequest *req)
{
    SCSIHddSimReq *r = DO_UPCAST(SCSIHddSimReq, req, req);
    return r->buf;
}

static void *hddsim_alloc_aligned_buf(SCSIHddSimBase *s, size_t size)
{
    if (!s->use_ram && s->qdev.conf.blk) {
        return blk_blockalign(s->qdev.conf.blk, size);
    }
    return qemu_memalign(4096, size);
}

static void pad_ascii(uint8_t *dst, size_t dst_len, const char *src)
{
    size_t slen = src ? strlen(src) : 0;
    size_t copy = MIN(slen, dst_len);
    if (copy > 0) {
        memcpy(dst, src, copy);
    }
    if (copy < dst_len) {
        memset(dst + copy, ' ', dst_len - copy);
    }
}

static int hddsim_emulate_inquiry(SCSIHddSimBase *s, SCSIRequest *req,
                                  uint8_t *outbuf, uint32_t max_buf)
{
    const uint8_t *cdb = req->cmd.buf;
    bool evpd = (cdb[1] & 0x01) != 0;
    uint8_t page = cdb[2];

    if (!evpd) {
        if (page != 0) {
            return -1;
        }
        int len = 36;
        memset(outbuf, 0, len);
        outbuf[0] = TYPE_ZBC; /* 0x14 */
        outbuf[1] = 0x00;
        outbuf[2] = 0x06;     /* SPC-4 */
        outbuf[3] = 0x12;     /* HiSup + Format 2 */
        outbuf[4] = 31;
        outbuf[7] = 0x02;     /* CmdQue = 1 */
        pad_ascii(&outbuf[8], 8, s->vendor);
        pad_ascii(&outbuf[16], 16, s->product);
        pad_ascii(&outbuf[32], 4, s->version);
        return len;
    }

    outbuf[0] = TYPE_ZBC;
    outbuf[1] = page;
    switch (page) {
    case 0x00: {
        static const uint8_t pages[] = { 0x00, 0x80, 0x83, 0xb0, 0xb1, 0xb6 };
        stw_be_p(&outbuf[2], sizeof(pages));
        memcpy(&outbuf[4], pages, sizeof(pages));
        return 4 + (int)sizeof(pages);
    }
    case 0x80: {
        size_t slen = MIN(strlen(s->serial), (size_t)32);
        stw_be_p(&outbuf[2], (uint16_t)slen);
        memcpy(&outbuf[4], s->serial, slen);
        return 4 + (int)slen;
    }
    case 0x83: {
        int pos = 4;
        size_t slen = MIN(strlen(s->serial), (size_t)20);
        int id_len = 8 + 16 + (int)slen;
        outbuf[pos + 0] = 0x02;
        outbuf[pos + 1] = 0x01;
        outbuf[pos + 2] = 0x00;
        outbuf[pos + 3] = (uint8_t)id_len;
        pad_ascii(&outbuf[pos + 4], 8, s->vendor);
        pad_ascii(&outbuf[pos + 12], 16, s->product);
        memcpy(&outbuf[pos + 28], s->serial, slen);
        pos += 4 + id_len;

        uint64_t wwn = s->qdev.wwn ? s->qdev.wwn
                       : (0x5000cca26c620000ULL + (uint64_t)s->instance_id);
        outbuf[pos + 0] = 0x01;
        outbuf[pos + 1] = 0x03;
        outbuf[pos + 2] = 0x00;
        outbuf[pos + 3] = 0x08;
        stq_be_p(&outbuf[pos + 4], wwn);
        pos += 12;

        stw_be_p(&outbuf[2], (uint16_t)(pos - 4));
        return pos;
    }
    case 0xb0: {
        if (max_buf < 64) return -1;
        stw_be_p(&outbuf[2], 0x3c);
        stw_be_p(&outbuf[6], 8);
        stl_be_p(&outbuf[8], HDS_MAX_XFER_SECTORS);
        stl_be_p(&outbuf[12], 2048);
        return 64;
    }
    case 0xb1: {
        if (max_buf < 64) return -1;
        stw_be_p(&outbuf[2], 0x3c);
        stw_be_p(&outbuf[4], 7200);
        outbuf[7] = 0x02;
        return 64;
    }
    case 0xb6: {
        if (max_buf < 64) return -1;
        stw_be_p(&outbuf[2], 0x3c);
        outbuf[4] = hds_get_urswrz(s->hds) ? 0x01 : 0x00;
        stl_be_p(&outbuf[16], s->max_open_zones);
        return 64;
    }
    default:
        return -1;
    }
}

static int hddsim_append_mode_page_locked(SCSIHddSimBase *s, uint8_t *p,
                                          uint8_t page_code, uint8_t page_control)
{
    if (page_control == 3) {
        return -1;
    }
    switch (page_code) {
    case MODE_PAGE_R_W_ERROR:
        memset(p, 0, 12);
        p[0] = 0x01;
        p[1] = 0x0a;
        if (page_control != 1) {
            p[2] = 0x80;
        }
        return 12;
    case MODE_PAGE_CACHING:
        memset(p, 0, 20);
        p[0] = 0x08;
        p[1] = 0x12;
        if (page_control == 1) {
            p[2] = 0x05; /* Changeable: WCE (0x04) | RCD (0x01) */
        } else if (page_control == 2) {
            p[2] = (s->default_wce ? 0x04 : 0x00) | (s->default_rcd ? 0x01 : 0x00);
        } else {
            p[2] = (hds_get_wce(s->hds) ? 0x04 : 0x00) |
                   (hds_get_rcd(s->hds) ? 0x01 : 0x00);
        }
        return 20;
    case MODE_PAGE_CONTROL:
        memset(p, 0, 12);
        p[0] = 0x0a;
        p[1] = 0x0a;
        if (page_control != 1) {
            p[3] = 0x10;
        }
        return 12;
    default:
        return -1;
    }
}

static int hddsim_emulate_mode_sense_locked(SCSIHddSimBase *s, SCSIRequest *req,
                                            uint8_t *outbuf)
{
    const uint8_t *cdb = req->cmd.buf;
    bool mode10 = (cdb[0] == MODE_SENSE_10);
    bool dbd = (cdb[1] & 0x08) != 0;
    bool llbaa = mode10 && ((cdb[1] & 0x10) != 0);
    uint8_t page_control = (cdb[2] >> 6) & 0x03;
    uint8_t page_code = cdb[2] & 0x3f;
    uint8_t subpage = cdb[3];

    if (subpage != 0) {
        return -1;
    }

    int pos = mode10 ? 8 : 4;
    memset(outbuf, 0, 256);
    bool writable = s->use_ram || blk_is_writable(s->qdev.conf.blk);
    uint8_t dev_spec = writable ? 0x10 : 0x90; /* DPOFUA = 1 */
    if (mode10) {
        outbuf[3] = dev_spec;
    } else {
        outbuf[2] = dev_spec;
    }

    if (!dbd) {
        uint64_t total_sec = s->qdev.max_lba + 1ULL;
        if (mode10 && llbaa) {
            outbuf[4] = 0x01;
            stw_be_p(&outbuf[6], 16);
            stq_be_p(&outbuf[pos + 0], total_sec);
            stl_be_p(&outbuf[pos + 12], 512);
            pos += 16;
        } else {
            uint32_t blocks32 = (total_sec > 0xffffffULL && !mode10)
                                ? 0xffffffU
                                : ((total_sec > 0xffffffffULL) ? 0xffffffffU : (uint32_t)total_sec);
            if (mode10) {
                stw_be_p(&outbuf[6], 8);
                stl_be_p(&outbuf[pos + 0], (total_sec > 0xffffffffULL) ? 0xffffffffU : (uint32_t)total_sec);
            } else {
                outbuf[3] = 8;
                outbuf[pos + 1] = (blocks32 >> 16) & 0xff;
                outbuf[pos + 2] = (blocks32 >> 8) & 0xff;
                outbuf[pos + 3] = blocks32 & 0xff;
            }
            outbuf[pos + 5] = 0x00;
            outbuf[pos + 6] = 0x02;
            outbuf[pos + 7] = 0x00;
            pos += 8;
        }
    }

    if (page_code == MODE_PAGE_ALLS) {
        static const uint8_t all_pages[] = {
            MODE_PAGE_R_W_ERROR, MODE_PAGE_CACHING, MODE_PAGE_CONTROL
        };
        for (size_t i = 0; i < ARRAY_SIZE(all_pages); i++) {
            int n = hddsim_append_mode_page_locked(s, outbuf + pos, all_pages[i], page_control);
            if (n < 0) return n;
            pos += n;
        }
    } else {
        int n = hddsim_append_mode_page_locked(s, outbuf + pos, page_code, page_control);
        if (n < 0) return n;
        pos += n;
    }

    if (mode10) {
        stw_be_p(&outbuf[0], (uint16_t)(pos - 2));
    } else {
        outbuf[0] = (uint8_t)(pos - 1);
    }
    return pos;
}

/* Validate parameter header, block descriptor, page header (PS/SPF), and all page body bytes! */
static int hddsim_validate_mode_select_locked(SCSIHddSimBase *s, const uint8_t *cdb,
                                              const uint8_t *inbuf, uint32_t len,
                                              bool mode10, bool *out_new_wce,
                                              bool *out_new_rcd, SCSISense *out_err)
{
    if (cdb[1] & 0x01) {
        *out_err = SENSE_CODE(SAVING_PARAMS_NOT_SUPPORTED);
        return -1;
    }
    if ((cdb[1] & 0x10) == 0) {
        *out_err = SENSE_CODE(INVALID_FIELD);
        return -1;
    }

    uint32_t hdr_len = mode10 ? 8U : 4U;
    if (len < hdr_len) {
        *out_err = SENSE_CODE(INVALID_PARAM_LEN);
        return -1;
    }

    uint32_t bd_len;
    bool longlba = false;
    if (mode10) {
        /* SPC-4 7.5.5: Mode Data Length (bytes 0..1), Medium Type (byte 2), reserved byte 5 must be 0 */
        if (lduw_be_p(&inbuf[0]) != 0 || inbuf[2] != 0 || (inbuf[3] & ~0x10U) != 0 ||
            (inbuf[4] & ~0x01U) != 0 || inbuf[5] != 0) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
        longlba = (inbuf[4] & 0x01) != 0;
        bd_len = lduw_be_p(&inbuf[6]);
        if (bd_len != 0 && ((longlba && bd_len != 16U) || (!longlba && bd_len != 8U))) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
    } else {
        if (inbuf[0] != 0 || inbuf[1] != 0 || (inbuf[2] & ~0x10U) != 0) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
        bd_len = inbuf[3];
        if (bd_len != 0 && bd_len != 8U) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
    }

    if (hdr_len + bd_len > len) {
        *out_err = SENSE_CODE(INVALID_PARAM_LEN);
        return -1;
    }
    if (bd_len == 8U) {
        if (inbuf[hdr_len + 4] != 0) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
        uint32_t blen = ((uint32_t)inbuf[hdr_len + 5] << 16) |
                        ((uint32_t)inbuf[hdr_len + 6] << 8) |
                        (uint32_t)inbuf[hdr_len + 7];
        if (blen != 0 && blen != 512U) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
    } else if (bd_len == 16U) {
        if (inbuf[hdr_len + 8] != 0 || inbuf[hdr_len + 9] != 0 ||
            inbuf[hdr_len + 10] != 0 || inbuf[hdr_len + 11] != 0) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
        uint32_t blen = ldl_be_p(&inbuf[hdr_len + 12]);
        if (blen != 0 && blen != 512U) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
    }

    uint32_t pos = hdr_len + bd_len;
    bool cand_wce = hds_get_wce(s->hds);
    bool cand_rcd = hds_get_rcd(s->hds);

    while (pos < len) {
        if (pos + 2U > len) {
            *out_err = SENSE_CODE(INVALID_PARAM_LEN);
            return -1;
        }
        /* SPC-4 7.5.7: PS (bit 7) and SPF (bit 6) in MODE SELECT page header must be 0 */
        if ((inbuf[pos] & 0xc0U) != 0) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
        uint8_t pcode = inbuf[pos] & 0x3f;
        uint8_t plen = inbuf[pos + 1];
        if (pos + 2U + plen > len) {
            *out_err = SENSE_CODE(INVALID_PARAM_LEN);
            return -1;
        }

        uint8_t cur_tmpl[32] = {0};
        uint8_t chg_mask[32] = {0};
        int exp_total = hddsim_append_mode_page_locked(s, cur_tmpl, pcode, 0);
        int chg_total = hddsim_append_mode_page_locked(s, chg_mask, pcode, 1);
        if (exp_total < 0 || chg_total != exp_total || (int)(2U + plen) != exp_total) {
            *out_err = SENSE_CODE(INVALID_PARAM);
            return -1;
        }
        for (int b = 2; b < exp_total; b++) {
            if (((inbuf[pos + b] ^ cur_tmpl[b]) & (uint8_t)~chg_mask[b]) != 0) {
                *out_err = SENSE_CODE(INVALID_PARAM);
                return -1;
            }
        }
        if (pcode == MODE_PAGE_CACHING) {
            cand_wce = (inbuf[pos + 2] & 0x04) != 0;
            cand_rcd = (inbuf[pos + 2] & 0x01) != 0;
        }
        pos += 2U + plen;
    }

    *out_new_wce = cand_wce;
    *out_new_rcd = cand_rcd;
    return 0;
}

/* Telemetry JSONL + LOG SENSE (0x00 / 0x30 / 0x31) Builder */
static void put_log_param64(uint8_t *buf, int *pos, uint16_t code, uint64_t val)
{
    uint8_t *p = buf + *pos;
    stw_be_p(&p[0], code);
    p[2] = 0x03;
    p[3] = 8;
    stq_be_p(&p[4], val);
    *pos += 12;
}

void hddsim_common_write_telemetry_locked(SCSIHddSimBase *s, const char *event_tag,
                                          bool settled)
{
    if (!s->telemetry_path || !*s->telemetry_path) {
        return;
    }
    hds_stats_t st;
    hds_tstats_t ts;
    hds_ns_t qnow = s->fast_mode ? s->vc.v_now : s->mode_ops->query_now_locked(s);
    hds_get_stats(s->hds, &st);
    hds_get_tstats_at(s->hds, qnow, &ts);

    int64_t now_wall = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
    uint64_t wall_el = (now_wall > s->vc.wall_epoch_start_ns)
                       ? (uint64_t)(now_wall - s->vc.wall_epoch_start_ns) : 0ULL;
    uint64_t hw_el = (s->vc.v_last_done > s->vc.v_epoch_start)
                     ? (s->vc.v_last_done - s->vc.v_epoch_start) : 0ULL;
    uint64_t hw_set = hw_el;
    if (settled) {
        if (s->fast_mode && s->vc.v_settled_done > s->vc.v_epoch_start) {
            hw_set = s->vc.v_settled_done - s->vc.v_epoch_start;
        } else {
            hw_set = hw_el + hds_estimate_settle_ns(s->hds);
        }
    }

    FILE *f = fopen(s->telemetry_path, "a");
    if (!f) {
        return;
    }
    fprintf(f,
            "{\"event\":\"%s\",\"mode\":\"%s\",\"store\":\"%s\",\"epoch\":%llu,"
            "\"wall_elapsed_ns\":%llu,\"hw_elapsed_ns\":%llu,\"hw_settled_ns\":%llu,"
            "\"media_busy_ns\":%llu,\"fg_seek_ns\":%llu,\"fg_rot_ns\":%llu,"
            "\"fg_rearm_ns\":%llu,\"fg_media_rd_ns\":%llu,\"fg_media_wr_ns\":%llu,"
            "\"dst_seek_ns\":%llu,\"dst_rot_ns\":%llu,\"dst_xfer_ns\":%llu,"
            "\"flush_wait_ns\":%llu,\"zone_mgmt_ns\":%llu,\"backend_late\":%llu,"
            "\"rd_cmds\":%llu,\"wr_cmds\":%llu,\"flush_cmds\":%llu,\"zone_cmds\":%llu,"
            "\"rd_sectors\":%llu,\"wr_sectors\":%llu,"
            "\"combined_reads\":%llu,\"bridged_reads\":%llu,\"read_cache_hits\":%llu,"
            "\"stream_ride_reads\":%llu,\"destage_ops\":%llu,\"pingpong_flushes\":%llu,"
            "\"dirty_bytes\":%llu,\"dirty_peak_bytes\":%llu}\n",
            event_tag, s->fast_mode ? "fast" : "realtime", s->use_ram ? "ram" : "blk",
            (unsigned long long)s->vc.epoch,
            (unsigned long long)wall_el, (unsigned long long)hw_el, (unsigned long long)hw_set,
            (unsigned long long)ts.media_busy_ns,
            (unsigned long long)ts.seek_ns, (unsigned long long)ts.rot_ns,
            (unsigned long long)ts.rearm_ns, (unsigned long long)ts.media_rd_ns,
            (unsigned long long)ts.media_wr_ns, (unsigned long long)ts.dst_seek_ns,
            (unsigned long long)ts.dst_rot_ns, (unsigned long long)ts.dst_xfer_ns,
            (unsigned long long)ts.flush_wait_ns, (unsigned long long)ts.zone_mgmt_ns,
            (unsigned long long)s->backend_late_count,
            (unsigned long long)ts.rd_cmds, (unsigned long long)ts.wr_cmds,
            (unsigned long long)ts.flush_cmds, (unsigned long long)ts.zone_cmds,
            (unsigned long long)ts.rd_sectors, (unsigned long long)ts.wr_sectors,
            (unsigned long long)st.combined_reads, (unsigned long long)st.bridged_reads,
            (unsigned long long)st.read_cache_hits, (unsigned long long)st.stream_ride_reads,
            (unsigned long long)st.destage_ops, (unsigned long long)st.pingpong_flushes,
            (unsigned long long)st.dirty_bytes_current, (unsigned long long)st.dirty_bytes_peak);
    fclose(f);
}

static int hddsim_emulate_log_sense_locked(SCSIHddSimBase *s, const uint8_t *cdb,
                                           uint8_t *outbuf, uint32_t max_len,
                                           SCSISense *out_err)
{
    if (cdb[1] & 0x01) {
        *out_err = SENSE_CODE(SAVING_PARAMS_NOT_SUPPORTED);
        return -1;
    }
    uint8_t pc = (cdb[2] >> 6) & 0x03;
    uint8_t page = cdb[2] & 0x3f;
    uint8_t subpage = cdb[3];
    if (pc == 3) {
        *out_err = SENSE_CODE(SAVING_PARAMS_NOT_SUPPORTED);
        return -1;
    }
    if (subpage != 0) {
        *out_err = SENSE_CODE(INVALID_FIELD);
        return -1;
    }

    if (page == 0x00) {
        outbuf[0] = 0x00;
        outbuf[1] = 0x00;
        stw_be_p(&outbuf[2], 3);
        outbuf[4] = 0x00;
        outbuf[5] = 0x30;
        outbuf[6] = 0x31;
        return 7;
    }

    if (page != 0x30 && page != 0x31) {
        *out_err = SENSE_CODE(INVALID_FIELD);
        return -1;
    }

    bool settle = (page == 0x31);
    if (settle && s->fast_mode && s->vc.outstanding == 0 && QTAILQ_EMPTY(&s->inflight_writes)) {
        hds_ns_t settled_t = hds_quiesce(s->hds, s->vc.v_now);
        if (settled_t > s->vc.v_now) {
            s->vc.v_skip_ns += (settled_t - s->vc.v_now);
            s->vc.v_now = settled_t;
        }
        s->vc.v_settled_done = settled_t;
    }

    hds_stats_t st;
    hds_tstats_t ts;
    hds_ns_t qnow = s->fast_mode ? s->vc.v_now : s->mode_ops->query_now_locked(s);
    hds_get_stats(s->hds, &st);
    hds_get_tstats_at(s->hds, qnow, &ts);

    int64_t now_wall = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
    uint64_t wall_el = (now_wall > s->vc.wall_epoch_start_ns)
                       ? (uint64_t)(now_wall - s->vc.wall_epoch_start_ns) : 0ULL;
    uint64_t hw_el = (s->vc.v_last_done > s->vc.v_epoch_start)
                     ? (s->vc.v_last_done - s->vc.v_epoch_start) : 0ULL;
    uint64_t hw_set = hw_el;
    if (settle) {
        if (s->fast_mode && s->vc.outstanding == 0 && QTAILQ_EMPTY(&s->inflight_writes) &&
            s->vc.v_settled_done > s->vc.v_epoch_start) {
            hw_set = s->vc.v_settled_done - s->vc.v_epoch_start;
        } else {
            hw_set = hw_el + hds_estimate_settle_ns(s->hds);
        }
        hddsim_common_write_telemetry_locked(s, "snapshot_settled", true);
    }

    assert(max_len >= 1024U);
    int pos = 4;
    put_log_param64(outbuf, &pos, 0x0001, s->vc.epoch);
    put_log_param64(outbuf, &pos, 0x0002, hw_el);
    put_log_param64(outbuf, &pos, 0x0003, hw_set);
    put_log_param64(outbuf, &pos, 0x0004, wall_el);
    put_log_param64(outbuf, &pos, 0x0005, s->vc.v_think_ns);
    put_log_param64(outbuf, &pos, 0x0006, s->vc.v_skip_ns);
    put_log_param64(outbuf, &pos, 0x0007, s->backend_late_count);

    put_log_param64(outbuf, &pos, 0x0010, ts.media_busy_ns);
    put_log_param64(outbuf, &pos, 0x0011, ts.seek_ns);
    put_log_param64(outbuf, &pos, 0x0012, ts.rot_ns);
    put_log_param64(outbuf, &pos, 0x0013, ts.rearm_ns);
    put_log_param64(outbuf, &pos, 0x0014, ts.media_rd_ns);
    put_log_param64(outbuf, &pos, 0x0015, ts.media_wr_ns);
    put_log_param64(outbuf, &pos, 0x0016, ts.dst_seek_ns);
    put_log_param64(outbuf, &pos, 0x0017, ts.dst_rot_ns);
    put_log_param64(outbuf, &pos, 0x0018, ts.dst_xfer_ns);
    put_log_param64(outbuf, &pos, 0x0019, ts.link_ns);
    put_log_param64(outbuf, &pos, 0x001a, ts.zone_mgmt_ns);
    put_log_param64(outbuf, &pos, 0x001b, ts.flush_wait_ns);

    put_log_param64(outbuf, &pos, 0x0020, ts.rd_cmds);
    put_log_param64(outbuf, &pos, 0x0021, ts.wr_cmds);
    put_log_param64(outbuf, &pos, 0x0022, ts.flush_cmds);
    put_log_param64(outbuf, &pos, 0x0023, ts.zone_cmds);
    put_log_param64(outbuf, &pos, 0x0024, ts.rd_sectors);
    put_log_param64(outbuf, &pos, 0x0025, ts.wr_sectors);
    put_log_param64(outbuf, &pos, 0x0026, ts.rd_lat_sum_ns);
    put_log_param64(outbuf, &pos, 0x0027, ts.wr_lat_sum_ns);
    put_log_param64(outbuf, &pos, 0x0028, ts.rd_lat_max_ns);
    put_log_param64(outbuf, &pos, 0x0029, ts.wr_lat_max_ns);

    put_log_param64(outbuf, &pos, 0x0030, st.media_ops);
    put_log_param64(outbuf, &pos, 0x0031, st.combined_reads);
    put_log_param64(outbuf, &pos, 0x0032, st.bridged_reads);
    put_log_param64(outbuf, &pos, 0x0033, st.combined_writes);
    put_log_param64(outbuf, &pos, 0x0034, st.read_cache_hits);
    put_log_param64(outbuf, &pos, 0x0035, st.stream_ride_reads);
    put_log_param64(outbuf, &pos, 0x0036, st.unwritten_fast_reads);
    put_log_param64(outbuf, &pos, 0x0037, st.wce_writes_admitted);
    put_log_param64(outbuf, &pos, 0x0038, st.destage_ops);
    put_log_param64(outbuf, &pos, 0x0039, st.pingpong_flushes);
    put_log_param64(outbuf, &pos, 0x003a, st.dirty_bytes_current);
    put_log_param64(outbuf, &pos, 0x003b, st.dirty_bytes_peak);

    outbuf[0] = page;
    outbuf[1] = 0x00;
    stw_be_p(&outbuf[2], (uint16_t)(pos - 4));
    return pos;
}

static void hddsim_aio_flush_cb(void *opaque, int ret)
{
    SCSIHddSimReq *r = (SCSIHddSimReq *)opaque;
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;

    r->req.aiocb = NULL;
    if (ret < 0) {
        block_acct_failed(blk_get_stats(s->qdev.conf.blk), &r->acct);
    } else {
        block_acct_done(blk_get_stats(s->qdev.conf.blk), &r->acct);
    }

    int cstatus = GOOD;
    bool should_complete = false;
    bool canceled = false;

    qemu_mutex_lock(&s->lock);
    host_io_end_locked(s, r);
    if (ret == 0) {
        apply_flushed_bk_frontiers_locked(s, r);
    }
    r->backend_done = true;
    r->backend_ret = ret;
    int64_t vt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    r->backend_done_ns = (vt > 0) ? (hds_ns_t)vt : 1ULL;

    if (r->req.io_canceled) {
        canceled = true;
        hddsim_cancel_sim_locked(s, r);
    } else {
        s->mode_ops->on_backend_ready_locked(s, r);
        should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
    }
    qemu_mutex_unlock(&s->lock);

    deferred_flush_unlocked();
    if (canceled) {
        scsi_req_cancel_complete(&r->req);
    } else if (should_complete) {
        hddsim_common_deliver_completion(&r->req, cstatus);
    }
    scsi_req_unref(&r->req);
}

static BlockAIOCB *hddsim_dma_readv(int64_t offset, QEMUIOVector *iov,
                                    BlockCompletionFunc *cb, void *cb_opaque,
                                    void *opaque)
{
    SCSIHddSimReq *r = (SCSIHddSimReq *)opaque;
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;
    return blk_aio_preadv(s->qdev.conf.blk, offset, iov, 0, cb, cb_opaque);
}

static BlockAIOCB *hddsim_dma_writev(int64_t offset, QEMUIOVector *iov,
                                     BlockCompletionFunc *cb, void *cb_opaque,
                                     void *opaque)
{
    SCSIHddSimReq *r = (SCSIHddSimReq *)opaque;
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;
    int flags = r->need_fua ? BDRV_REQ_FUA : 0;
    return blk_aio_pwritev(s->qdev.conf.blk, offset, iov, flags, cb, cb_opaque);
}

static void hddsim_dma_cb(void *opaque, int ret)
{
    SCSIHddSimReq *r = (SCSIHddSimReq *)opaque;
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;

    r->req.aiocb = NULL;
    if (ret < 0) {
        block_acct_failed(blk_get_stats(s->qdev.conf.blk), &r->acct);
    } else {
        block_acct_done(blk_get_stats(s->qdev.conf.blk), &r->acct);
    }

    if (!r->req.io_canceled && ret == 0 && r->buf && r->req.cmd.mode == SCSI_XFER_FROM_DEV) {
        for (uint32_t i = 0; i < r->nr_spans; i++) {
            if (!r->spans[i].valid_media) {
                size_t rel_off = (size_t)((r->spans[i].lba512 - r->sector) * BDRV_SECTOR_SIZE);
                size_t sp_bytes = (size_t)r->spans[i].nr_sec512 * BDRV_SECTOR_SIZE;
                if (rel_off + sp_bytes <= r->buflen) {
                    memset(r->buf + rel_off, 0, sp_bytes);
                }
            }
        }
        if (r->req.sg) {
            MemTxResult mres = dma_buf_read(r->buf, r->data_len, &r->req.residual,
                                            r->req.sg, MEMTXATTRS_UNSPECIFIED);
            if (mres != MEMTX_OK) {
                ret = -EIO;
            }
        } else if (!r->emul_data_sent) {
            qemu_mutex_lock(&s->lock);
            host_io_end_locked(s, r);
            qemu_mutex_unlock(&s->lock);
            r->emul_data_sent = true;
            scsi_req_data(&r->req, (int)r->data_len);
            scsi_req_unref(&r->req);
            return;
        }
    }

    int cstatus = GOOD;
    bool should_complete = false;
    bool canceled = false;
    bool launch_fua_flush_now = false;
    bool queued_fua_flush = false;
    HddSimWakeBatch wb = {0};

    qemu_mutex_lock(&s->lock);
    host_io_end_locked(s, r);
    if (r->is_write_cmd) {
        bool sim_rejected = (r->sim_done && r->sim_status != HDS_OK) || r->bk_invalidated;
        if (!r->req.io_canceled && ret == 0 && !sim_rejected) {
            r->owns_swr_reservation = false;
            r->bk_payload_committed = true;
            hddsim_commit_write_payload_locked(s, r);
            /* Record backend write frontier BEFORE retiring from inflight_writes so any
             * pending_flushes waiter awakened by retire_inflight_write_locked snapshots
             * the updated contiguous_bk_wp! */
            bool valid_swr_gen = r->is_swr_write && r->zone_idx < s->nr_zones &&
                                 s->bk_zones[r->zone_idx].reset_gen == r->zone_reset_gen;
            if (valid_swr_gen) {
                bk_zone_record_write_locked(&s->bk_zones[r->zone_idx],
                                            r->sector, r->sector_count);
            }
            retire_inflight_write_locked(s, r, &wb);
            if (valid_swr_gen && r->need_fua) {
                HddSimZoneBk *bz = &s->bk_zones[r->zone_idx];
                uint64_t end = r->sector + r->sector_count;
                if (bz->flushed_bk_wp >= r->sector && bz->contiguous_bk_wp >= end) {
                    if (end > bz->flushed_bk_wp) {
                        bz->flushed_bk_wp = end;
                    }
                } else {
                    /* Wait for any older in-flight prefix writes (<= r->io_seq) BEFORE
                     * snapshotting contiguous_bk_wp and flushing BlockBackend! */
                    r->flush_cutoff_seq = r->io_seq;
                    block_acct_start(blk_get_stats(s->qdev.conf.blk), &r->acct,
                                     0, BLOCK_ACCT_FLUSH);
                    if (has_inflight_writes_up_to_locked(s, r->flush_cutoff_seq)) {
                        r->in_pending_flushes = true;
                        QTAILQ_INSERT_TAIL(&s->pending_flushes, r, fence_next);
                        queued_fua_flush = true;
                    } else {
                        snapshot_flush_bk_frontiers_locked(s, r);
                        host_io_begin_locked(s, r);
                        launch_fua_flush_now = true;
                    }
                }
            }
        } else {
            rollback_uncommitted_swr_write_locked(s, r);
            if (r->bk_invalidated && r->sim_status == HDS_OK) {
                r->sim_status = HDS_ERR_UNALIGNED_WP;
            }
            hddsim_cancel_sim_locked(s, r);
            if (!r->req.io_canceled) {
                r->sim_done = true;
            }
            retire_inflight_write_locked(s, r, &wb);
        }
    } else if (r->is_read_cmd) {
        retire_inflight_read_locked(s, r, &wb);
    }

    if (queued_fua_flush || launch_fua_flush_now) {
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();
        run_wake_batch_unlocked(s, &wb);
        if (launch_fua_flush_now) {
            /* Transfer existing DMA ref directly to blk_aio_flush! */
            r->req.aiocb = blk_aio_flush(s->qdev.conf.blk, hddsim_aio_flush_cb, r);
        }
        return;
    }

    r->backend_done = true;
    r->backend_ret = ret;
    int64_t vt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    r->backend_done_ns = (vt > 0) ? (hds_ns_t)vt : 1ULL;

    if (r->req.io_canceled) {
        canceled = true;
        hddsim_cancel_sim_locked(s, r);
    } else {
        s->mode_ops->on_backend_ready_locked(s, r);
        should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
    }
    qemu_mutex_unlock(&s->lock);

    deferred_flush_unlocked();
    run_wake_batch_unlocked(s, &wb);

    if (canceled) {
        scsi_req_cancel_complete(&r->req);
    } else if (should_complete) {
        hddsim_common_deliver_completion(&r->req, cstatus);
    }
    scsi_req_unref(&r->req);
}

static int zero_fill_sg_range(QEMUSGList *sg, size_t byte_off, size_t byte_len)
{
    size_t cur_pos = 0;
    size_t rem = byte_len;
    for (int i = 0; i < sg->nsg && rem > 0; i++) {
        size_t slen = (size_t)sg->sg[i].len;
        if (cur_pos + slen <= byte_off) {
            cur_pos += slen;
            continue;
        }
        size_t in_off = (byte_off > cur_pos) ? (byte_off - cur_pos) : 0;
        size_t avail = slen - in_off;
        size_t chunk = MIN(avail, rem);
        if (dma_memory_set(sg->as, sg->sg[i].base + in_off, 0, chunk,
                           MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return -EIO;
        }
        byte_off += chunk;
        rem -= chunk;
        cur_pos += slen;
    }
    return 0;
}

static int copy_ram_to_sg_range(QEMUSGList *sg, const uint8_t *src,
                                size_t byte_off, size_t byte_len)
{
    size_t cur_pos = 0;
    size_t src_pos = 0;
    size_t rem = byte_len;
    for (int i = 0; i < sg->nsg && rem > 0; i++) {
        size_t slen = (size_t)sg->sg[i].len;
        if (cur_pos + slen <= byte_off) {
            cur_pos += slen;
            continue;
        }
        size_t in_off = (byte_off > cur_pos) ? (byte_off - cur_pos) : 0;
        size_t avail = slen - in_off;
        size_t chunk = MIN(avail, rem);
        if (dma_memory_write(sg->as, sg->sg[i].base + in_off, src + src_pos,
                             chunk, MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return -EIO;
        }
        byte_off += chunk;
        src_pos += chunk;
        rem -= chunk;
        cur_pos += slen;
    }
    return 0;
}

static void finish_sync_backend_leg(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                    int ret, bool commit_payload)
{
    int cstatus = GOOD;
    bool should_complete = false;
    HddSimWakeBatch wb = {0};

    qemu_mutex_lock(&s->lock);
    host_io_end_locked(s, r);
    if (r->is_write_cmd) {
        bool sim_rejected = (r->sim_done && r->sim_status != HDS_OK) || r->bk_invalidated;
        if (!r->req.io_canceled && ret == 0 && commit_payload && !sim_rejected) {
            r->owns_swr_reservation = false;
            r->bk_payload_committed = true;
            hddsim_commit_write_payload_locked(s, r);
        } else {
            rollback_uncommitted_swr_write_locked(s, r);
            if (r->bk_invalidated && r->sim_status == HDS_OK) {
                r->sim_status = HDS_ERR_UNALIGNED_WP;
            }
            hddsim_cancel_sim_locked(s, r);
            if (!r->req.io_canceled) {
                r->sim_done = true;
            }
        }
        retire_inflight_write_locked(s, r, &wb);
    } else if (r->is_read_cmd) {
        retire_inflight_read_locked(s, r, &wb);
    }
    r->backend_done = true;
    r->backend_ret = ret;
    int64_t vt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    r->backend_done_ns = (vt > 0) ? (hds_ns_t)vt : 1ULL;
    if (!r->req.io_canceled) {
        s->mode_ops->on_backend_ready_locked(s, r);
        should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
    }
    qemu_mutex_unlock(&s->lock);

    deferred_flush_unlocked();
    run_wake_batch_unlocked(s, &wb);

    if (should_complete) {
        hddsim_common_deliver_completion(&r->req, cstatus);
    }
}

static void hddsim_do_read_backend(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    SCSIRequest *req = &r->req;
    size_t total_bytes = (size_t)r->sector_count * BDRV_SECTOR_SIZE;

    if (r->nr_spans == 1U && !r->spans[0].valid_media) {
        if (req->sg) {
            size_t xfer = MIN((size_t)req->sg->size, total_bytes);
            int rc = zero_fill_sg_range(req->sg, 0, xfer);
            if (rc == 0) {
                req->residual -= xfer;
            }
            finish_sync_backend_leg(s, r, rc, false);
            return;
        }
        r->buflen = (uint32_t)total_bytes;
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        memset(r->buf, 0, r->buflen);
        r->data_len = r->buflen;
        r->emul_data_sent = true;
        scsi_req_data(&r->req, (int)r->data_len);
        return;
    }

    if (s->use_ram) {
        if (req->sg) {
            size_t max_sg = MIN((size_t)req->sg->size, total_bytes);
            int rc = 0;
            size_t cur_rel = 0;
            for (uint32_t i = 0; i < r->nr_spans && cur_rel < max_sg; i++) {
                size_t sp_bytes = MIN((size_t)r->spans[i].nr_sec512 * BDRV_SECTOR_SIZE,
                                      max_sg - cur_rel);
                if (r->spans[i].valid_media) {
                    size_t disk_off = (size_t)r->spans[i].lba512 * BDRV_SECTOR_SIZE;
                    rc = copy_ram_to_sg_range(req->sg, s->ram_ptr + disk_off, cur_rel, sp_bytes);
                } else {
                    rc = zero_fill_sg_range(req->sg, cur_rel, sp_bytes);
                }
                if (rc < 0) break;
                cur_rel += sp_bytes;
            }
            if (rc == 0) {
                req->residual -= cur_rel;
            }
            finish_sync_backend_leg(s, r, rc, false);
            return;
        }
        r->buflen = (uint32_t)total_bytes;
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        for (uint32_t i = 0; i < r->nr_spans; i++) {
            size_t rel_off = (size_t)(r->spans[i].lba512 - r->sector) * BDRV_SECTOR_SIZE;
            size_t sp_bytes = (size_t)r->spans[i].nr_sec512 * BDRV_SECTOR_SIZE;
            if (r->spans[i].valid_media) {
                memcpy(r->buf + rel_off, s->ram_ptr + (size_t)r->spans[i].lba512 * BDRV_SECTOR_SIZE, sp_bytes);
            } else {
                memset(r->buf + rel_off, 0, sp_bytes);
            }
        }
        r->data_len = r->buflen;
        r->emul_data_sent = true;
        scsi_req_data(&r->req, (int)r->data_len);
        return;
    }

    if (r->nr_spans == 1U && r->spans[0].valid_media && req->sg &&
        req->sg->size <= total_bytes) {
        qemu_mutex_lock(&s->lock);
        host_io_begin_locked(s, r);
        qemu_mutex_unlock(&s->lock);
        scsi_req_ref(&r->req);
        dma_acct_start(s->qdev.conf.blk, &r->acct, req->sg, BLOCK_ACCT_READ);
        req->residual -= req->sg->size;
        req->aiocb = dma_blk_io(req->sg, r->sector << BDRV_SECTOR_BITS,
                                BDRV_SECTOR_SIZE, hddsim_dma_readv, r,
                                hddsim_dma_cb, r, DMA_DIRECTION_FROM_DEVICE);
        return;
    }

    r->buflen = (uint32_t)total_bytes;
    r->data_len = req->sg ? (uint32_t)MIN((size_t)req->sg->size, total_bytes) : (uint32_t)total_bytes;
    r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
    r->iov.iov_base = r->buf;
    r->iov.iov_len = r->buflen;
    qemu_iovec_init_external(&r->qiov, &r->iov, 1);

    qemu_mutex_lock(&s->lock);
    host_io_begin_locked(s, r);
    qemu_mutex_unlock(&s->lock);
    scsi_req_ref(&r->req);
    block_acct_start(blk_get_stats(s->qdev.conf.blk), &r->acct,
                     r->buflen, BLOCK_ACCT_READ);
    r->req.aiocb = blk_aio_preadv(s->qdev.conf.blk, r->sector << BDRV_SECTOR_BITS,
                                  &r->qiov, 0, hddsim_dma_cb, r);
}

static void hddsim_read_data(SCSIRequest *req)
{
    SCSIHddSimReq *r = DO_UPCAST(SCSIHddSimReq, req, req);
    SCSIHddSimBase *s = (SCSIHddSimBase *)req->dev;

    if (!r->is_data_cmd) {
        if (!r->emul_data_sent && r->data_len > 0) {
            r->emul_data_sent = true;
            scsi_req_data(&r->req, (int)r->data_len);
            return;
        }
        finish_sync_backend_leg(s, r, 0, false);
        return;
    }

    if (r->emul_data_sent) {
        finish_sync_backend_leg(s, r, r->backend_ret, false);
        return;
    }

    /* Order dependent reads behind older overlapping writes (< r->io_seq) ONLY! */
    bool deferred = false;
    bool qfull = false;
    bool sim_failed = false;
    int cstatus = GOOD;
    bool should_complete = false;
    HddSimWakeBatch wb = {0};

    qemu_mutex_lock(&s->lock);
    if (has_overlapping_inflight_write_locked(s, r->sector, r->sector_count, r->io_seq)) {
        r->in_deferred_reads = true;
        scsi_req_ref(&r->req);
        QTAILQ_INSERT_TAIL(&s->deferred_reads, r, defer_next);
        deferred = true;
    } else if (r->sim_read_deferred && s->hds) {
        r->sim_read_deferred = false;
        hds_status_t st = hddsim_submit_engine_locked(
            s, r, HDS_OP_READ, r->sector, r->sector_count,
            r->need_fua ? HDS_REQ_FUA : 0U);
        if (st == HDS_ERR_QUEUE_FULL) {
            qfull = true;
            retire_inflight_read_locked(s, r, &wb);
        } else if (st == HDS_OK) {
            hddsim_populate_read_spans_locked(s, r);
        } else {
            sim_failed = true;
            retire_inflight_read_locked(s, r, &wb);
            r->backend_done = true;
            r->backend_done_ns = 1ULL;
            s->mode_ops->on_backend_ready_locked(s, r);
            should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
        }
    }
    qemu_mutex_unlock(&s->lock);
    deferred_flush_unlocked();
    run_wake_batch_unlocked(s, &wb);

    if (deferred) {
        return;
    }
    if (qfull) {
        hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
        return;
    }
    if (sim_failed) {
        if (should_complete) {
            hddsim_common_deliver_completion(&r->req, cstatus);
        }
        return;
    }
    hddsim_do_read_backend(s, r);
}

static void prewrite_reset_zmeta_cb(void *opaque, int ret)
{
    SCSIHddSimReq *r = (SCSIHddSimReq *)opaque;
    SCSIHddSimBase *s = (SCSIHddSimBase *)r->req.dev;

    r->req.aiocb = NULL;
    g_free(r->pending_dur_tbl);
    r->pending_dur_tbl = NULL;

    qemu_mutex_lock(&s->lock);
    host_io_end_locked(s, r);
    qemu_mutex_unlock(&s->lock);

    if (r->req.io_canceled) {
        scsi_req_cancel_complete(&r->req);
        scsi_req_unref(&r->req);
        return;
    }
    if (ret < 0) {
        finish_sync_backend_leg(s, r, ret, false);
        scsi_req_unref(&r->req);
        return;
    }
    hddsim_do_write_backend(s, r);
    scsi_req_unref(&r->req);
}

static void hddsim_do_write_backend(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    SCSIRequest *req = &r->req;
    size_t total_bytes = (size_t)r->sector_count * BDRV_SECTOR_SIZE;

    bool stale_after_reset = false;
    bool need_prewrite_zmeta = false;
    bool prewrite_gen_exhausted = false;
    qemu_mutex_lock(&s->lock);
    if (r->is_swr_write && s->hds &&
        hds_zone_reset_gen_at(s->hds, r->sector) != r->zone_reset_gen) {
        stale_after_reset = true;
    } else if (!s->use_ram && r->is_swr_write && r->zone_idx < s->nr_zones &&
               s->zmeta_path && *s->zmeta_path && s->dur_zones &&
               (s->bk_zones[r->zone_idx].reset_zmeta_unpersisted ||
                qatomic_load_acquire(&s->zmeta_written_gen) <
                    s->bk_zones[r->zone_idx].reset_zmeta_target_gen)) {
        uint64_t pgen = 0ULL;
        if (!alloc_zmeta_gen_locked(s, &pgen)) {
            prewrite_gen_exhausted = true;
        } else {
            size_t tbl_bytes = (size_t)s->nr_zones * sizeof(hds_durable_zone_t);
            g_free(r->pending_dur_tbl);
            r->pending_dur_tbl = g_memdup2(s->dur_zones, tbl_bytes);
            r->snap_gen = pgen;
            host_io_begin_locked(s, r);
            need_prewrite_zmeta = true;
        }
    }
    qemu_mutex_unlock(&s->lock);

    if (stale_after_reset) {
        /* Skip touching post-reset media AND commit_payload=true so libhddsim retires stale slot cleanly! */
        if (req->sg) {
            req->residual = 0;
        }
        finish_sync_backend_leg(s, r, 0, true);
        return;
    }

    if (prewrite_gen_exhausted) {
        finish_sync_backend_leg(s, r, -EIO, false);
        return;
    }

    if (need_prewrite_zmeta) {
        scsi_req_ref(req);
        req->aiocb = thread_pool_submit_aio(zmeta_worker_fn, r, prewrite_reset_zmeta_cb, r);
        return;
    }

    if (s->use_ram) {
        if (req->sg) {
            MemTxResult mres = dma_buf_write(s->ram_ptr + (size_t)r->sector * BDRV_SECTOR_SIZE,
                                             total_bytes, &req->residual, req->sg,
                                             MEMTXATTRS_UNSPECIFIED);
            finish_sync_backend_leg(s, r, (mres == MEMTX_OK) ? 0 : -EIO, mres == MEMTX_OK);
            return;
        }
        memcpy(s->ram_ptr + (size_t)r->sector * BDRV_SECTOR_SIZE, r->buf, total_bytes);
        finish_sync_backend_leg(s, r, 0, true);
        return;
    }

    if (req->sg && req->sg->size == total_bytes) {
        qemu_mutex_lock(&s->lock);
        host_io_begin_locked(s, r);
        qemu_mutex_unlock(&s->lock);
        scsi_req_ref(&r->req);
        dma_acct_start(s->qdev.conf.blk, &r->acct, req->sg, BLOCK_ACCT_WRITE);
        req->residual = 0;
        req->aiocb = dma_blk_io(req->sg, r->sector << BDRV_SECTOR_BITS,
                                BDRV_SECTOR_SIZE, hddsim_dma_writev, r,
                                hddsim_dma_cb, r, DMA_DIRECTION_TO_DEVICE);
        return;
    }

    if (req->sg) {
        if (!r->buf) {
            r->buflen = (uint32_t)total_bytes;
            r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        }
        MemTxResult mres = dma_buf_write(r->buf, total_bytes, &req->residual,
                                         req->sg, MEMTXATTRS_UNSPECIFIED);
        if (mres != MEMTX_OK) {
            finish_sync_backend_leg(s, r, -EIO, false);
            return;
        }
    }

    r->iov.iov_base = r->buf;
    r->iov.iov_len = total_bytes;
    qemu_iovec_init_external(&r->qiov, &r->iov, 1);
    qemu_mutex_lock(&s->lock);
    host_io_begin_locked(s, r);
    qemu_mutex_unlock(&s->lock);
    scsi_req_ref(&r->req);
    block_acct_start(blk_get_stats(s->qdev.conf.blk), &r->acct,
                     r->iov.iov_len, BLOCK_ACCT_WRITE);
    r->req.aiocb = blk_aio_pwritev(s->qdev.conf.blk, r->sector << BDRV_SECTOR_BITS,
                                   &r->qiov, r->need_fua ? BDRV_REQ_FUA : 0,
                                   hddsim_dma_cb, r);
}

static void enqueue_flush_barrier_locked(SCSIHddSimBase *s, SCSIHddSimReq *r,
                                         bool *out_launch_now,
                                         bool *out_complete_now,
                                         int *out_cstatus)
{
    *out_launch_now = false;
    *out_complete_now = false;
    *out_cstatus = GOOD;

    if (!r->is_zbc_cmd) {
        r->is_flush_cmd = true;
    }
    r->flush_cutoff_seq = s->io_seq_gen;
    r->needs_zmeta_sync = !s->use_ram && s->zmeta_path && *s->zmeta_path;

    if (s->use_ram) {
        r->backend_done = true;
        r->backend_done_ns = 1ULL;
        s->mode_ops->on_backend_ready_locked(s, r);
        *out_complete_now = hddsim_common_try_complete_locked(s, r, out_cstatus);
    } else {
        scsi_req_ref(&r->req);
        block_acct_start(blk_get_stats(s->qdev.conf.blk), &r->acct, 0, BLOCK_ACCT_FLUSH);
        if (has_inflight_writes_up_to_locked(s, r->flush_cutoff_seq)) {
            r->in_pending_flushes = true;
            QTAILQ_INSERT_TAIL(&s->pending_flushes, r, fence_next);
        } else {
            snapshot_flush_bk_frontiers_locked(s, r);
            host_io_begin_locked(s, r);
            *out_launch_now = true;
        }
    }
}

static void hddsim_write_data(SCSIRequest *req)
{
    SCSIHddSimReq *r = DO_UPCAST(SCSIHddSimReq, req, req);
    SCSIHddSimBase *s = (SCSIHddSimBase *)req->dev;

    /* 1. Non-media parameter list write (MODE SELECT) */
    if (!r->is_data_cmd) {
        if (r->emul_need_write) {
            r->emul_need_write = false;
            scsi_req_data(&r->req, (int)r->data_len);
            return;
        }
        uint8_t op = req->cmd.buf[0];
        if (op == MODE_SELECT || op == MODE_SELECT_10) {
            bool mode10 = (op == MODE_SELECT_10);
            bool new_wce = false, new_rcd = false;
            SCSISense err_sense = SENSE_CODE(INVALID_PARAM);
            bool need_wce_drain = false;
            bool launch_flush_now = false;
            bool complete_now = false;
            int cstatus = GOOD;
            hds_status_t sim_st = HDS_OK;

            qemu_mutex_lock(&s->lock);
            int vrc = hddsim_validate_mode_select_locked(s, req->cmd.buf, r->buf,
                                                         r->data_len, mode10,
                                                         &new_wce, &new_rcd, &err_sense);
            if (vrc == 0) {
                /* Advance simulator & drain due completions BEFORE checking exhaustion! */
                hds_ns_t sub_now = advance_and_drain_due_locked(s);
                bool old_wce = hds_get_wce(s->hds);
                need_wce_drain = (old_wce && !new_wce);
                if (need_wce_drain && !s->use_ram && s->zmeta_path && *s->zmeta_path &&
                    s->zmeta_gen_ctr == UINT64_MAX) {
                    vrc = -1;
                    err_sense = SENSE_CODE(IO_ERROR);
                } else if (need_wce_drain) {
                    arm_cancel_notifier(r);
                    sim_st = hddsim_submit_engine_at_nodrain_locked(s, r, sub_now,
                                                                    HDS_OP_FLUSH, 0, 0, 0);
                    hddsim_finish_submit_drain_locked(s);
                    if (sim_st != HDS_ERR_QUEUE_FULL) {
                        /* Defer publishing new_wce/new_rcd until drain + .zmeta succeed! */
                        r->holds_wce_drain = true;
                        s->wce_draining_count++;
                        r->is_mode_select_wce_drain = true;
                        r->pending_new_wce = new_wce;
                        r->pending_new_rcd = new_rcd;
                        enqueue_flush_barrier_locked(s, r, &launch_flush_now,
                                                     &complete_now, &cstatus);
                    }
                } else {
                    hds_set_wce(s->hds, new_wce, sub_now);
                    hds_set_rcd(s->hds, new_rcd);
                    s->mode_ops->after_submit_locked(s);
                    s->wce = new_wce;
                    s->rcd = new_rcd;
                    if (!s->use_ram) {
                        blk_set_enable_write_cache(s->qdev.conf.blk, new_wce);
                    }
                }
            }
            qemu_mutex_unlock(&s->lock);
            deferred_flush_unlocked();

            if (vrc < 0) {
                hddsim_check_condition_now(r, err_sense);
                return;
            }
            if (sim_st == HDS_ERR_QUEUE_FULL) {
                hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
                return;
            }
            if (need_wce_drain) {
                if (launch_flush_now) {
                    r->req.aiocb = blk_aio_flush(s->qdev.conf.blk, hddsim_aio_flush_cb, r);
                } else if (complete_now) {
                    hddsim_common_deliver_completion(&r->req, cstatus);
                }
                return;
            }
            hddsim_common_deliver_completion(&r->req, GOOD);
            return;
        }
        hddsim_common_deliver_completion(&r->req, GOOD);
        return;
    }

    if (!req->sg && r->emul_need_write) {
        r->emul_need_write = false;
        scsi_req_data(&r->req, (int)r->data_len);
        return;
    }

    if (req->sg && req->sg->size < r->data_len) {
        HddSimWakeBatch wb = {0};
        qemu_mutex_lock(&s->lock);
        rollback_uncommitted_swr_write_locked(s, r);
        hddsim_cancel_sim_locked(s, r);
        retire_inflight_write_locked(s, r, &wb);
        r->completed = true;
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();
        run_wake_batch_unlocked(s, &wb);
        hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
        return;
    }

    /* Serialize overlapping writes/reads AND hold post-reset writes until RESET .zmeta lands! */
    bool deferred = false;
    qemu_mutex_lock(&s->lock);
    if (write_blocked_by_pending_locked(s, r)) {
        r->in_deferred_writes = true;
        scsi_req_ref(&r->req);
        QTAILQ_INSERT_TAIL(&s->deferred_writes, r, defer_next);
        deferred = true;
        /* Re-evaluate fast-mode jump now that this write is parked in deferred_writes! */
        s->mode_ops->after_submit_locked(s);
    }
    qemu_mutex_unlock(&s->lock);

    if (deferred) {
        return;
    }
    hddsim_do_write_backend(s, r);
}

static void hddsim_ram_discard_zones(SCSIHddSimBase *s, uint64_t start_lba512,
                                     uint64_t nr_sec512)
{
    if (!s->use_ram || !s->ram_ptr || nr_sec512 == 0) {
        return;
    }
    size_t page_sz = (size_t)qemu_real_host_page_size();
    size_t byte_off = (size_t)start_lba512 * BDRV_SECTOR_SIZE;
    size_t byte_end = byte_off + (size_t)nr_sec512 * BDRV_SECTOR_SIZE;
    if (byte_end > s->ram_bytes) {
        byte_end = s->ram_bytes;
    }
    size_t aligned_s = QEMU_ALIGN_UP(byte_off, page_sz);
    size_t aligned_e = QEMU_ALIGN_DOWN(byte_end, page_sz);
    if (aligned_s > byte_off) {
        memset(s->ram_ptr + byte_off, 0, MIN(aligned_s, byte_end) - byte_off);
    }
    if (aligned_e > aligned_s) {
        if (qemu_madvise(s->ram_ptr + aligned_s, aligned_e - aligned_s,
                         QEMU_MADV_DONTNEED) != 0) {
            memset(s->ram_ptr + aligned_s, 0, aligned_e - aligned_s);
        }
    }
    if (byte_end > aligned_e && aligned_e >= aligned_s) {
        memset(s->ram_ptr + aligned_e, 0, byte_end - aligned_e);
    }
    if (s->host_io_inflight == 0) {
        s->vc.g_anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    }
}

static int32_t hddsim_send_command(SCSIRequest *req, uint8_t *buf)
{
    SCSIHddSimReq *r = DO_UPCAST(SCSIHddSimReq, req, req);
    SCSIHddSimBase *s = (SCSIHddSimBase *)req->dev;
    uint8_t opcode = buf[0];
    uint64_t total_sectors = s->qdev.max_lba + 1ULL;
    uint64_t zone_sectors = (uint64_t)s->zone_size_mb * 2048ULL;

    r->slot_id = UINT32_MAX;
    r->sim_status = HDS_OK;
    r->backend_ret = 0;

    switch (opcode) {
    case TEST_UNIT_READY:
    case START_STOP:
    case ALLOW_MEDIUM_REMOVAL:
        hddsim_common_deliver_completion(&r->req, GOOD);
        return 0;

    case SEEK_10:
        if (req->cmd.lba > s->qdev.max_lba) {
            hddsim_check_condition_now(r, SENSE_CODE(LBA_OUT_OF_RANGE));
            return 0;
        }
        hddsim_common_deliver_completion(&r->req, GOOD);
        return 0;

    case REQUEST_SENSE: {
        uint32_t alloc = MIN((uint32_t)req->cmd.xfer, 252U);
        if (alloc == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }
        r->buflen = 256U;
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        memset(r->buf, 0, r->buflen);
        int slen = scsi_device_get_sense(&s->qdev, r->buf, (int)alloc,
                                         (buf[1] & 1) == 0);
        if (slen == 0) {
            slen = scsi_build_sense_buf(r->buf, alloc, SENSE_CODE(NO_SENSE),
                                        (buf[1] & 1) == 0);
        }
        r->data_len = MIN(alloc, (uint32_t)slen);
        r->sim_done = true;
        return (int32_t)r->data_len;
    }

    case INQUIRY: {
        r->buflen = 512U;
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        memset(r->buf, 0, r->buflen);
        int len = hddsim_emulate_inquiry(s, req, r->buf, r->buflen);
        if (len < 0) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        r->data_len = MIN((uint32_t)req->cmd.xfer, (uint32_t)len);
        if (r->data_len == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }
        r->sim_done = true;
        return (int32_t)r->data_len;
    }

    case READ_CAPACITY_10: {
        r->buflen = 64U;
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        memset(r->buf, 0, r->buflen);
        uint32_t max32 = (s->qdev.max_lba > 0xffffffffULL)
                         ? 0xffffffffU : (uint32_t)s->qdev.max_lba;
        stl_be_p(&r->buf[0], max32);
        stl_be_p(&r->buf[4], 512U);
        r->data_len = MIN((uint32_t)req->cmd.xfer, 8U);
        if (r->data_len == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }
        r->sim_done = true;
        return (int32_t)r->data_len;
    }

    case SERVICE_ACTION_IN_16: {
        uint8_t sa = buf[1] & 0x1f;
        if (sa == SAI_READ_CAPACITY_16) {
            r->buflen = 64U;
            r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
            memset(r->buf, 0, r->buflen);
            stq_be_p(&r->buf[0], s->qdev.max_lba);
            stl_be_p(&r->buf[8], 512U);
            r->buf[12] = 0x10;
            r->buf[13] = 0x03;
            r->data_len = MIN((uint32_t)req->cmd.xfer, 32U);
            if (r->data_len == 0) {
                hddsim_common_deliver_completion(&r->req, GOOD);
                return 0;
            }
            r->sim_done = true;
            return (int32_t)r->data_len;
        }
        hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
        return 0;
    }

    case MODE_SENSE:
    case MODE_SENSE_10: {
        r->buflen = 512U;
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        qemu_mutex_lock(&s->lock);
        int len = hddsim_emulate_mode_sense_locked(s, req, r->buf);
        qemu_mutex_unlock(&s->lock);
        if (len < 0) {
            uint8_t pc = (buf[2] >> 6) & 0x03;
            hddsim_check_condition_now(r, pc == 3 ? SENSE_CODE(SAVING_PARAMS_NOT_SUPPORTED)
                                                  : SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        r->data_len = MIN((uint32_t)req->cmd.xfer, (uint32_t)len);
        if (r->data_len == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }
        r->sim_done = true;
        return (int32_t)r->data_len;
    }

    case MODE_SELECT:
    case MODE_SELECT_10: {
        if (buf[1] & 0x01) {
            hddsim_check_condition_now(r, SENSE_CODE(SAVING_PARAMS_NOT_SUPPORTED));
            return 0;
        }
        if (req->cmd.xfer == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }
        if (req->cmd.xfer > 4096) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_PARAM_LEN));
            return 0;
        }
        if (req->sg && req->sg->size < (size_t)req->cmd.xfer) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_PARAM_LEN));
            return 0;
        }
        r->buflen = MAX(512U, (uint32_t)req->cmd.xfer);
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        memset(r->buf, 0, r->buflen);
        r->data_len = (uint32_t)req->cmd.xfer;
        if (req->sg) {
            MemTxResult mres = dma_buf_write(r->buf, r->data_len, &req->residual,
                                             req->sg, MEMTXATTRS_UNSPECIFIED);
            if (mres != MEMTX_OK) {
                hddsim_check_condition_now(r, SENSE_CODE(IO_ERROR));
                return 0;
            }
            r->emul_need_write = false;
            hddsim_write_data(req);
            return 0;
        }
        r->emul_need_write = true;
        return -(int32_t)r->data_len;
    }

    case LOG_SELECT: {
        if (buf[1] & 0x01) {
            hddsim_check_condition_now(r, SENSE_CODE(SAVING_PARAMS_NOT_SUPPORTED));
            return 0;
        }
        if (req->cmd.xfer > 0) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        if (buf[1] & 0x02) {
            qemu_mutex_lock(&s->lock);
            hds_ns_t qt;
            if (s->fast_mode && s->vc.outstanding == 0 && QTAILQ_EMPTY(&s->inflight_writes)) {
                qt = hds_quiesce(s->hds, s->vc.v_now);
                if (qt > s->vc.v_now) {
                    s->vc.v_now = qt;
                }
            } else {
                qt = s->mode_ops->query_now_locked(s);
                hds_advance(s->hds, qt);
                s->mode_ops->after_submit_locked(s);
            }
            hds_reset_stats(s->hds);
            s->backend_late_count = 0;
            s->vc.epoch++;
            s->vc.v_epoch_start = qt;
            s->vc.v_last_done = qt;
            s->vc.v_settled_done = qt;
            s->vc.v_think_ns = 0;
            s->vc.v_skip_ns = 0;
            s->vc.n_skips = 0;
            s->vc.think_credit_ns = 0;
            s->vc.g_anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            s->vc.wall_epoch_start_ns = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
            hddsim_common_write_telemetry_locked(s, "epoch_reset", true);
            qemu_mutex_unlock(&s->lock);
            deferred_flush_unlocked();
        }
        hddsim_common_deliver_completion(&r->req, GOOD);
        return 0;
    }

    case LOG_SENSE: {
        r->buflen = 2048U;
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        memset(r->buf, 0, r->buflen);
        SCSISense err = SENSE_CODE(INVALID_FIELD);
        qemu_mutex_lock(&s->lock);
        int len = hddsim_emulate_log_sense_locked(s, buf, r->buf, r->buflen, &err);
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();
        if (len < 0) {
            hddsim_check_condition_now(r, err);
            return 0;
        }
        r->data_len = MIN((uint32_t)req->cmd.xfer, (uint32_t)len);
        if (r->data_len == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }
        r->sim_done = true;
        return (int32_t)r->data_len;
    }

    case ZBC_IN: {
        uint8_t sa = buf[1] & 0x1f;
        if (sa != 0x00 || (buf[14] & 0x40) != 0) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        uint64_t start_lba = ldq_be_p(&buf[2]);
        uint32_t alloc_len = ldl_be_p(&buf[10]);
        uint8_t ro = buf[14] & 0x3f;
        bool partial = (buf[14] & 0x80) != 0;

        if (hds_report_zones_Validate_ro(ro) < 0) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        if (start_lba >= total_sectors) {
            hddsim_check_condition_now(r, SENSE_CODE(LBA_OUT_OF_RANGE));
            return 0;
        }
        if (alloc_len == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }

        uint32_t capped_alloc = MIN(alloc_len, HDDSIM_MAX_REPORT_ALLOC);
        uint32_t max_descs = (capped_alloc > 64U) ? ((capped_alloc - 64U) / 64U) : 0U;
        hds_zone_desc_t *zlist = max_descs ? g_new0(hds_zone_desc_t, max_descs) : NULL;
        uint64_t total_matching = 0;

        arm_cancel_notifier(r);
        qemu_mutex_lock(&s->lock);
        hds_status_t st = hddsim_submit_engine_locked(s, r, HDS_OP_ZONE_REPORT,
                                                      start_lba, 0, 0);
        uint32_t nr_written = 0;
        if (st != HDS_ERR_QUEUE_FULL) {
            nr_written = hds_report_zones(s->hds, start_lba, ro, zlist,
                                          max_descs, &total_matching);
        }
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();

        if (st == HDS_ERR_QUEUE_FULL) {
            g_free(zlist);
            hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
            return 0;
        }

        uint32_t payload_bytes = 64U + nr_written * 64U;
        r->buflen = MAX(4096U, QEMU_ALIGN_UP(payload_bytes, 4096U));
        r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
        memset(r->buf, 0, r->buflen);

        uint64_t reported_zones = partial ? (uint64_t)nr_written : total_matching;
        uint64_t list_bytes64 = reported_zones * 64ULL;
        stl_be_p(&r->buf[0], (list_bytes64 > 0xffffffffULL) ? 0xffffffffU : (uint32_t)list_bytes64);
        r->buf[4] = 0x03;
        stq_be_p(&r->buf[8], s->qdev.max_lba);

        for (uint32_t i = 0; i < nr_written; i++) {
            uint8_t *d = r->buf + 64U + i * 64U;
            d[0] = zlist[i].type & 0x0f;
            d[1] = (uint8_t)((zlist[i].cond << 4) |
                             ((zlist[i].non_seq & 1U) << 1) |
                             (zlist[i].reset & 1U));
            stq_be_p(&d[8], zlist[i].length_lba);
            stq_be_p(&d[16], zlist[i].start_lba);
            stq_be_p(&d[24], zlist[i].wp_lba);
        }
        g_free(zlist);

        r->data_len = MIN(capped_alloc, payload_bytes);
        return (int32_t)r->data_len;
    }

    case ZBC_OUT: {
        if (!s->use_ram && !blk_is_writable(s->qdev.conf.blk)) {
            hddsim_check_condition_now(r, SENSE_CODE(WRITE_PROTECTED));
            return 0;
        }
        uint8_t sa = buf[1] & 0x1f;
        uint64_t zone_lba = ldq_be_p(&buf[2]);
        bool all = (buf[14] & 0x01) != 0;
        if ((buf[14] & 0xfe) != 0 || ldl_be_p(&buf[10]) != 0) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        hds_opc_t op;
        uint32_t flags = all ? HDS_REQ_ALL : 0U;

        switch (sa) {
        case 0x01: op = HDS_OP_ZONE_CLOSE; break;
        case 0x02: op = HDS_OP_ZONE_FINISH; break;
        case 0x03: op = HDS_OP_ZONE_OPEN; break;
        case 0x04: op = all ? HDS_OP_ZONE_RESET_ALL : HDS_OP_ZONE_RESET; break;
        default:
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }

        r->is_zbc_cmd = true;
        r->zbc_op = op;
        r->zbc_all = all;
        r->zone_idx = (uint32_t)(zone_lba / zone_sectors);

        int cstatus = GOOD;
        bool should_complete = false;
        bool launch_flush_now = false;
        HddSimWakeBatch wb_zbc = {0};
        arm_cancel_notifier(r);

        qemu_mutex_lock(&s->lock);
        /* Advance simulator & drain already-due callbacks FIRST before checking exhaustion! */
        hds_ns_t sub_now = advance_and_drain_due_locked(s);
        bool zbc_needs_zmeta = !s->use_ram && s->zmeta_path && *s->zmeta_path &&
                               (op == HDS_OP_ZONE_RESET || op == HDS_OP_ZONE_RESET_ALL ||
                                op == HDS_OP_ZONE_FINISH);
        if (zbc_needs_zmeta && s->zmeta_gen_ctr == UINT64_MAX) {
            qemu_mutex_unlock(&s->lock);
            deferred_flush_unlocked();
            hddsim_check_condition_now(r, SENSE_CODE(IO_ERROR));
            return 0;
        }
        /* Submit WITHOUT draining callbacks yet so EMPTY publication + generation reservation
         * form one atomic ordered critical section before any unblocked callback runs! */
        hds_status_t st = hddsim_submit_engine_at_nodrain_locked(s, r, sub_now,
                                                                 op, zone_lba, 0, flags);
        if (st == HDS_OK) {
            if (op == HDS_OP_ZONE_RESET && r->zone_idx < s->nr_zones) {
                r->zone_reset_gen = hds_zone_reset_gen_at(s->hds, zone_lba);
                HddSimZoneBk *bz = &s->bk_zones[r->zone_idx];
                bz->reset_gen = r->zone_reset_gen;
                bz->contiguous_bk_wp = zone_lba;
                bz->flushed_bk_wp = zone_lba;
                bz->nr_ooo = 0;
                if (s->use_ram) {
                    uint64_t rst_seq = ++s->io_seq_gen;
                    if (has_overlapping_inflight_read_locked(s, zone_lba, (uint32_t)zone_sectors, rst_seq)) {
                        bz->ram_pending_discard = true;
                        bz->ram_discard_cutoff_seq = rst_seq;
                    } else {
                        bz->ram_pending_discard = false;
                        bz->ram_discard_cutoff_seq = 0ULL;
                        hddsim_ram_discard_zones(s, zone_lba, zone_sectors);
                    }
                } else {
                    bz->dur_reset_gen = r->zone_reset_gen;
                    if (s->dur_zones && r->zone_idx >= s->pmr_zones) {
                        s->dur_zones[r->zone_idx] = (hds_durable_zone_t){
                            .wp = zone_lba, .ve = zone_lba,
                            .type = HDS_ZT_SWR, .cond = HDS_ZC_EMPTY
                        };
                    }
                    if (s->zmeta_path && *s->zmeta_path) {
                        uint64_t tgt_gen = 0ULL;
                        if (alloc_zmeta_gen_locked(s, &tgt_gen)) {
                            bz->reset_zmeta_unpersisted = false;
                            r->reserved_snap_gen = tgt_gen;
                            bz->reset_zmeta_target_gen = tgt_gen;
                            r->needs_zmeta_sync = true;
                            r->holds_reset_zmeta = true;
                            bz->pending_reset_zmeta++;
                        } else {
                            bz->reset_zmeta_unpersisted = true;
                            r->zmeta_alloc_failed = true;
                        }
                    }
                }
                /* Wake any parked pre-reset SWR writes so they retire immediately via stale_after_reset! */
                collect_unblocked_waiters_locked(s, &wb_zbc);
            } else if (op == HDS_OP_ZONE_RESET_ALL) {
                if (s->use_ram) {
                    uint64_t rst_seq = ++s->io_seq_gen;
                    uint64_t run_start = 0ULL;
                    uint64_t run_len = 0ULL;
                    for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
                        uint64_t zs_lba = (uint64_t)z * zone_sectors;
                        HddSimZoneBk *bz = &s->bk_zones[z];
                        bz->reset_gen = hds_zone_reset_gen_at(s->hds, zs_lba);
                        bz->contiguous_bk_wp = zs_lba;
                        bz->flushed_bk_wp = zs_lba;
                        bz->nr_ooo = 0;
                        if (has_overlapping_inflight_read_locked(s, zs_lba, (uint32_t)zone_sectors, rst_seq)) {
                            if (run_len > 0ULL) {
                                hddsim_ram_discard_zones(s, run_start, run_len);
                                run_len = 0ULL;
                            }
                            bz->ram_pending_discard = true;
                            bz->ram_discard_cutoff_seq = rst_seq;
                        } else {
                            bz->ram_pending_discard = false;
                            bz->ram_discard_cutoff_seq = 0ULL;
                            if (run_len == 0ULL) {
                                run_start = zs_lba;
                            }
                            run_len += zone_sectors;
                        }
                    }
                    if (run_len > 0ULL) {
                        hddsim_ram_discard_zones(s, run_start, run_len);
                    }
                } else {
                    bool hold = (s->zmeta_path && *s->zmeta_path);
                    uint64_t tgt_gen = 0ULL;
                    bool ok_gen = !hold || alloc_zmeta_gen_locked(s, &tgt_gen);
                    if (hold && ok_gen) {
                        r->reserved_snap_gen = tgt_gen;
                        r->needs_zmeta_sync = true;
                        r->holds_reset_zmeta = true;
                    } else if (hold && !ok_gen) {
                        r->zmeta_alloc_failed = true;
                    }
                    for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
                        uint64_t zs_lba = (uint64_t)z * zone_sectors;
                        HddSimZoneBk *bz = &s->bk_zones[z];
                        bz->reset_gen = hds_zone_reset_gen_at(s->hds, zs_lba);
                        bz->dur_reset_gen = bz->reset_gen;
                        bz->contiguous_bk_wp = zs_lba;
                        bz->flushed_bk_wp = zs_lba;
                        bz->nr_ooo = 0;
                        if (s->dur_zones) {
                            s->dur_zones[z] = (hds_durable_zone_t){
                                .wp = zs_lba, .ve = zs_lba,
                                .type = HDS_ZT_SWR, .cond = HDS_ZC_EMPTY
                            };
                        }
                        if (hold && ok_gen) {
                            bz->reset_zmeta_unpersisted = false;
                            bz->reset_zmeta_target_gen = tgt_gen;
                            bz->pending_reset_zmeta++;
                        } else if (hold && !ok_gen) {
                            bz->reset_zmeta_unpersisted = true;
                        }
                    }
                }
                collect_unblocked_waiters_locked(s, &wb_zbc);
            } else if (op == HDS_OP_ZONE_FINISH && !all && r->zone_idx < s->nr_zones) {
                r->zone_reset_gen = hds_zone_reset_gen_at(s->hds, zone_lba);
            }
        }
        hddsim_finish_submit_drain_locked(s);

        if (st == HDS_OK && op == HDS_OP_ZONE_FINISH && !s->use_ram) {
            /* FINISH on BlockBackend MUST flush host storage before persisting FULL! */
            enqueue_flush_barrier_locked(s, r, &launch_flush_now, &should_complete, &cstatus);
        } else if (st != HDS_ERR_QUEUE_FULL) {
            r->backend_done = true;
            int64_t vt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            r->backend_done_ns = (vt > 0) ? (hds_ns_t)vt : 1ULL;
            s->mode_ops->on_backend_ready_locked(s, r);
            should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
        }
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();
        run_wake_batch_unlocked(s, &wb_zbc);

        if (st == HDS_ERR_QUEUE_FULL) {
            hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
            return 0;
        }
        if (launch_flush_now) {
            r->req.aiocb = blk_aio_flush(s->qdev.conf.blk, hddsim_aio_flush_cb, r);
        } else if (should_complete) {
            hddsim_common_deliver_completion(&r->req, cstatus);
        }
        return 0;
    }

    case SYNCHRONIZE_CACHE:
    case SYNCHRONIZE_CACHE_16: {
        int cstatus = GOOD;
        bool complete_now = false;
        bool launch_blk_flush_now = false;
        arm_cancel_notifier(r);

        qemu_mutex_lock(&s->lock);
        hds_ns_t sub_now = advance_and_drain_due_locked(s);
        if (!s->use_ram && s->zmeta_path && *s->zmeta_path &&
            s->zmeta_gen_ctr == UINT64_MAX) {
            qemu_mutex_unlock(&s->lock);
            deferred_flush_unlocked();
            hddsim_check_condition_now(r, SENSE_CODE(IO_ERROR));
            return 0;
        }
        hds_status_t st = hddsim_submit_engine_at_nodrain_locked(s, r, sub_now,
                                                                 HDS_OP_FLUSH, 0, 0, 0);
        hddsim_finish_submit_drain_locked(s);
        if (st != HDS_ERR_QUEUE_FULL) {
            enqueue_flush_barrier_locked(s, r, &launch_blk_flush_now,
                                         &complete_now, &cstatus);
        }
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();

        if (st == HDS_ERR_QUEUE_FULL) {
            hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
            return 0;
        }
        if (launch_blk_flush_now) {
            r->req.aiocb = blk_aio_flush(s->qdev.conf.blk, hddsim_aio_flush_cb, r);
        } else if (complete_now) {
            hddsim_common_deliver_completion(&r->req, cstatus);
        }
        return 0;
    }

    case VERIFY_10:
    case VERIFY_12:
    case VERIFY_16: {
        if (buf[1] & 0xe6) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        uint64_t lba = req->cmd.lba;
        uint32_t len = scsi_data_cdb_xfer(req->cmd.buf);
        if (lba >= total_sectors || len > total_sectors - lba) {
            hddsim_check_condition_now(r, SENSE_CODE(LBA_OUT_OF_RANGE));
            return 0;
        }
        hddsim_common_deliver_completion(&r->req, GOOD);
        return 0;
    }

    case READ_6:
    case READ_10:
    case READ_12:
    case READ_16: {
        uint64_t lba = req->cmd.lba;
        uint32_t len = scsi_data_cdb_xfer(req->cmd.buf);
        if (opcode != READ_6 && s->qdev.scsi_version > 2 && (buf[1] & 0xe0)) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        if (len > HDS_MAX_XFER_SECTORS) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        if (lba >= total_sectors || len > total_sectors - lba) {
            hddsim_check_condition_now(r, SENSE_CODE(LBA_OUT_OF_RANGE));
            return 0;
        }
        if (len == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }

        r->is_data_cmd = true;
        r->is_read_cmd = true;
        r->sector = lba;
        r->sector_count = len;
        r->need_fua = (opcode != READ_6) && ((buf[1] & 0x08) != 0);
        arm_cancel_notifier(r);

        int cstatus = GOOD;
        bool should_complete = false;
        hds_status_t st = HDS_OK;

        qemu_mutex_lock(&s->lock);
        uint64_t cur_seq = ++s->io_seq_gen;
        r->io_seq = cur_seq;
        if (has_overlapping_inflight_write_locked(s, lba, len, cur_seq)) {
            /* Defer simulator READ + span snapshot until older overlapping writes commit! */
            r->sim_read_deferred = true;
            r->in_inflight_reads = true;
            QTAILQ_INSERT_TAIL(&s->inflight_reads, r, rd_next);
        } else {
            st = hddsim_submit_engine_locked(s, r, HDS_OP_READ, lba, len,
                                             r->need_fua ? HDS_REQ_FUA : 0U);
            if (st == HDS_OK) {
                hddsim_populate_read_spans_locked(s, r);
                r->in_inflight_reads = true;
                QTAILQ_INSERT_TAIL(&s->inflight_reads, r, rd_next);
            } else if (st != HDS_ERR_QUEUE_FULL) {
                r->backend_done = true;
                r->backend_done_ns = 1ULL;
                s->mode_ops->on_backend_ready_locked(s, r);
                should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
            }
        }
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();

        if (st == HDS_ERR_QUEUE_FULL) {
            hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
            return 0;
        }
        if (st != HDS_OK) {
            if (should_complete) {
                hddsim_common_deliver_completion(&r->req, cstatus);
            }
            return 0;
        }
        return (int32_t)(len * BDRV_SECTOR_SIZE);
    }

    case WRITE_6:
    case WRITE_10:
    case WRITE_12:
    case WRITE_16: {
        if (!s->use_ram && !blk_is_writable(s->qdev.conf.blk)) {
            hddsim_check_condition_now(r, SENSE_CODE(WRITE_PROTECTED));
            return 0;
        }
        uint64_t lba = req->cmd.lba;
        uint32_t len = scsi_data_cdb_xfer(req->cmd.buf);
        if (opcode != WRITE_6 && s->qdev.scsi_version > 2 && (buf[1] & 0xe0)) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        if (len > HDS_MAX_XFER_SECTORS) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }
        if (lba >= total_sectors || len > total_sectors - lba) {
            hddsim_check_condition_now(r, SENSE_CODE(LBA_OUT_OF_RANGE));
            return 0;
        }
        if (len == 0) {
            hddsim_common_deliver_completion(&r->req, GOOD);
            return 0;
        }
        uint32_t byte_len = len * BDRV_SECTOR_SIZE;
        if (req->sg && req->sg->size < byte_len) {
            hddsim_check_condition_now(r, SENSE_CODE(INVALID_FIELD));
            return 0;
        }

        r->is_data_cmd = true;
        r->is_write_cmd = true;
        r->sector = lba;
        r->sector_count = len;
        r->data_len = byte_len;
        r->zone_idx = (uint32_t)(lba / zone_sectors);
        r->is_swr_write = (r->zone_idx >= s->pmr_zones);
        bool cdb_fua = (opcode != WRITE_6) && ((buf[1] & 0x08) != 0);
        arm_cancel_notifier(r);

        int cstatus = GOOD;
        bool should_complete = false;
        qemu_mutex_lock(&s->lock);
        hds_ns_t sub_now = advance_and_drain_due_locked(s);
        bool cur_wce = hds_get_wce(s->hds) && (s->wce_draining_count == 0);
        r->need_fua = cdb_fua || !cur_wce;
        /* Only SWR FUA/WCE=0 writes mutate .zmeta write pointers */
        r->needs_zmeta_sync = !s->use_ram && r->is_swr_write &&
                              s->zmeta_path && *s->zmeta_path && r->need_fua;
        if (r->needs_zmeta_sync && s->zmeta_gen_ctr == UINT64_MAX) {
            qemu_mutex_unlock(&s->lock);
            deferred_flush_unlocked();
            hddsim_check_condition_now(r, SENSE_CODE(IO_ERROR));
            return 0;
        }
        uint32_t sim_flags = HDS_REQ_DEFER_PAYLOAD | (r->need_fua ? HDS_REQ_FUA : 0U);
        hds_status_t st = hddsim_submit_engine_at_nodrain_locked(s, r, sub_now,
                                                                 HDS_OP_WRITE, lba, len, sim_flags);
        hddsim_finish_submit_drain_locked(s);
        if (st == HDS_OK) {
            r->zone_reset_gen = hds_zone_reset_gen_at(s->hds, lba);
            r->owns_swr_reservation = r->is_swr_write;
            r->io_seq = ++s->io_seq_gen;
            r->in_inflight_writes = true;
            QTAILQ_INSERT_TAIL(&s->inflight_writes, r, wr_next);
        } else if (st != HDS_ERR_QUEUE_FULL) {
            r->backend_done = true;
            r->backend_done_ns = 1ULL;
            s->mode_ops->on_backend_ready_locked(s, r);
            should_complete = hddsim_common_try_complete_locked(s, r, &cstatus);
        }
        qemu_mutex_unlock(&s->lock);
        deferred_flush_unlocked();

        if (st == HDS_ERR_QUEUE_FULL) {
            hddsim_common_deliver_completion(&r->req, TASK_SET_FULL);
            return 0;
        }
        if (st != HDS_OK) {
            if (should_complete) {
                hddsim_common_deliver_completion(&r->req, cstatus);
            }
            return 0;
        }

        if (!req->sg) {
            r->buflen = r->data_len;
            r->buf = hddsim_alloc_aligned_buf(s, r->buflen);
            r->emul_need_write = true;
        }
        return -(int32_t)r->data_len;
    }

    default:
        hddsim_check_condition_now(r, SENSE_CODE(INVALID_OPCODE));
        return 0;
    }
}

const SCSIReqOps hddsim_common_req_ops = {
    .size         = sizeof(SCSIHddSimReq),
    .free_req     = hddsim_free_req,
    .send_command = hddsim_send_command,
    .read_data    = hddsim_read_data,
    .write_data   = hddsim_write_data,
    .get_buf      = hddsim_get_buf,
};

SCSIRequest *hddsim_common_alloc_req(SCSIDevice *d, uint32_t tag, uint32_t lun,
                                     uint8_t *buf, void *hba_private)
{
    (void)buf;
    return scsi_req_alloc(&hddsim_common_req_ops, d, tag, lun, hba_private);
}

static void hddsim_attached_aio_context(AioContext *new_ctx, void *opaque)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    qemu_mutex_lock(&s->lock);
    s->cur_ctx = new_ctx;
    s->mode_ops->attach_ctx(s, new_ctx);
    qemu_mutex_unlock(&s->lock);
}

static void hddsim_detach_aio_context(void *opaque)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    qemu_mutex_lock(&s->lock);
    s->mode_ops->detach_ctx(s);
    s->cur_ctx = NULL;
    qemu_mutex_unlock(&s->lock);
}

static void hddsim_drained_begin(void *opaque)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    scsi_device_drained_begin(&s->qdev);
}

static void hddsim_drained_end(void *opaque)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    scsi_device_drained_end(&s->qdev);
}

static const BlockDevOps hddsim_block_ops = {
    .drained_begin = hddsim_drained_begin,
    .drained_end   = hddsim_drained_end,
};

static void persist_clean_shutdown_zmeta(SCSIHddSimBase *s, const char *tag, bool quiesce_sim)
{
    bool want_zmeta = !s->use_ram && s->qdev.conf.blk && s->zmeta_path && *s->zmeta_path;
    bool blk_live = want_zmeta && blk_is_inserted(s->qdev.conf.blk);
    bool flush_ok = false;

    if (blk_live) {
        blk_drain(s->qdev.conf.blk);
        if (blk_flush(s->qdev.conf.blk) == 0) {
            flush_ok = true;
        } else {
            error_report("hddsim: blk_flush failed on %s; preserving last proven-safe zmeta", tag);
        }
    }

    hds_durable_zone_t *tbl_copy = NULL;
    uint64_t sgen = 0;

    qemu_mutex_lock(&s->lock);
    if (s->hds) {
        if (quiesce_sim && flush_ok && QTAILQ_EMPTY(&s->inflight_writes)) {
            hds_ns_t qt = s->fast_mode ? s->vc.v_now : s->mode_ops->query_now_locked(s);
            hds_ns_t st_t = hds_quiesce(s->hds, qt);
            if (s->fast_mode && st_t > s->vc.v_now) {
                s->vc.v_now = st_t;
            }
        }
        /* ONLY advance persisted .zmeta if blk_flush succeeded on a live BlockBackend! */
        if (want_zmeta && flush_ok && s->dur_zones) {
            if (!alloc_zmeta_gen_locked(s, &sgen)) {
                error_report("hddsim: zmeta generation counter exhausted on '%s' during %s",
                             s->zmeta_path, tag);
            } else {
                uint64_t zsec = (uint64_t)s->zone_size_mb * 2048ULL;
                for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
                    uint64_t z_start = (uint64_t)z * zsec;
                    uint64_t z_end = z_start + zsec;
                    uint64_t sim_wp = 0, sim_ve = 0, sim_rgen = 0;
                    bool sim_fin = false;
                    hds_query_zone_durable(s->hds, z, &sim_wp, &sim_ve, &sim_fin, &sim_rgen);
                    if (sim_rgen == s->bk_zones[z].reset_gen) {
                        s->bk_zones[z].flushed_bk_wp = s->bk_zones[z].contiguous_bk_wp;
                        uint64_t prov_ve = MIN(sim_wp, MIN(sim_ve, s->bk_zones[z].flushed_bk_wp));
                        bool full_ok = (sim_fin && s->bk_zones[z].flushed_bk_wp >= sim_ve) ||
                                       (prov_ve == z_end);
                        uint64_t prov_wp = full_ok ? z_end : prov_ve;
                        s->dur_zones[z] = (hds_durable_zone_t){
                            .wp = prov_wp, .ve = prov_ve, .type = HDS_ZT_SWR,
                            .cond = full_ok ? HDS_ZC_FULL
                                    : ((prov_wp == z_start) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED),
                        };
                        s->bk_zones[z].dur_reset_gen = sim_rgen;
                    }
                }
                tbl_copy = g_memdup2(s->dur_zones, (size_t)s->nr_zones * sizeof(hds_durable_zone_t));
            }
        }
        hddsim_common_write_telemetry_locked(s, tag, false);
    }
    qemu_mutex_unlock(&s->lock);
    deferred_flush_unlocked();

    if (tbl_copy) {
        uint64_t zsec = (uint64_t)s->zone_size_mb * 2048ULL;
        qemu_mutex_lock(&s->zmeta_io_lock);
        uint64_t cur_written = qatomic_load_acquire(&s->zmeta_written_gen);
        if (sgen > cur_written) {
            hds_state_snapshot_t snap = {0};
            if (hds_build_snapshot_from_table(s->nr_zones, s->pmr_zones, zsec, tbl_copy, &snap) == 0) {
                uint32_t target_slot = (s->zmeta_slot_idx + 1U) & 1U;
                if (hds_write_snapshot_slot(&snap, s->zmeta_path, &s->zmeta_fd,
                                            sgen, target_slot) == 0) {
                    s->zmeta_slot_idx = target_slot;
                    qatomic_store_release(&s->zmeta_written_gen, sgen);
                } else {
                    error_report("hddsim: failed to write zmeta '%s' on %s", s->zmeta_path, tag);
                }
                hds_free_snapshot(&snap);
            }
        }
        qemu_mutex_unlock(&s->zmeta_io_lock);
        g_free(tbl_copy);
    }
}

static void hddsim_vm_state_change(void *opaque, bool running, RunState state)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    if (!running && state == RUN_STATE_SHUTDOWN) {
        /* Runs inside vm_shutdown() BEFORE bdrv_close_all() while BlockBackend is open! */
        persist_clean_shutdown_zmeta(s, "vm_shutdown", true);
    }
}

static void hddsim_exit_notify(Notifier *n, void *data)
{
    (void)data;
    SCSIHddSimBase *s = container_of(n, SCSIHddSimBase, exit_notifier);
    persist_clean_shutdown_zmeta(s, "qemu_exit", false);
}

static void drain_backend_queues_locked(SCSIHddSimBase *s)
{
    while (!QTAILQ_EMPTY(&s->deferred_writes)) {
        SCSIHddSimReq *wr = QTAILQ_FIRST(&s->deferred_writes);
        QTAILQ_REMOVE(&s->deferred_writes, wr, defer_next);
        wr->in_deferred_writes = false;
        deferred_push(&wr->req, false, GOOD, true);
    }
    while (!QTAILQ_EMPTY(&s->deferred_reads)) {
        SCSIHddSimReq *rr = QTAILQ_FIRST(&s->deferred_reads);
        QTAILQ_REMOVE(&s->deferred_reads, rr, defer_next);
        rr->in_deferred_reads = false;
        deferred_push(&rr->req, false, GOOD, true);
    }
    while (!QTAILQ_EMPTY(&s->pending_flushes)) {
        SCSIHddSimReq *fr = QTAILQ_FIRST(&s->pending_flushes);
        QTAILQ_REMOVE(&s->pending_flushes, fr, fence_next);
        fr->in_pending_flushes = false;
        if (!s->use_ram && s->qdev.conf.blk) {
            block_acct_done(blk_get_stats(s->qdev.conf.blk), &fr->acct);
        }
        deferred_push(&fr->req, false, GOOD, true);
    }
    while (!QTAILQ_EMPTY(&s->inflight_writes)) {
        SCSIHddSimReq *iw = QTAILQ_FIRST(&s->inflight_writes);
        QTAILQ_REMOVE(&s->inflight_writes, iw, wr_next);
        iw->in_inflight_writes = false;
    }
    while (!QTAILQ_EMPTY(&s->inflight_reads)) {
        SCSIHddSimReq *ir = QTAILQ_FIRST(&s->inflight_reads);
        QTAILQ_REMOVE(&s->inflight_reads, ir, rd_next);
        ir->in_inflight_reads = false;
    }
    s->host_io_inflight = 0;
    s->wce_draining_count = 0;
    if (s->bk_zones) {
        for (uint32_t z = 0; z < s->nr_zones; z++) {
            s->bk_zones[z].pending_reset_zmeta = 0;
            /* Preserve reset_zmeta_unpersisted across resets so an unpersisted
             * reset stays fenced against media writes until a valid reset lands! */
            s->bk_zones[z].ram_pending_discard = false;
            s->bk_zones[z].ram_discard_cutoff_seq = 0ULL;
        }
    }
}

void hddsim_common_reset(SCSIHddSimBase *s)
{
    scsi_device_purge_requests(&s->qdev, SENSE_CODE(RESET));

    qemu_mutex_lock(&s->lock);
    drain_backend_queues_locked(s);
    if (s->sim_timer) {
        timer_del(s->sim_timer);
    }
    if (s->vc.gate_timer) {
        timer_del(s->vc.gate_timer);
    }
    hddsim_drop_all_sim_refs_locked(s);
    if (s->hds) {
        hds_reset_controller(s->hds, s->mode_ops->query_now_locked(s));
        if (s->bk_zones) {
            for (uint32_t z = s->pmr_zones; z < s->nr_zones; z++) {
                uint64_t sim_wp = 0, sim_ve = 0, sim_rgen = 0;
                bool sim_fin = false;
                hds_query_zone_durable(s->hds, z, &sim_wp, &sim_ve, &sim_fin, &sim_rgen);
                if (s->bk_zones[z].contiguous_bk_wp > sim_ve) {
                    s->bk_zones[z].contiguous_bk_wp = sim_ve;
                }
                if (s->bk_zones[z].flushed_bk_wp > sim_ve) {
                    s->bk_zones[z].flushed_bk_wp = sim_ve;
                }
                s->bk_zones[z].nr_ooo = 0;
            }
        }
        hds_drain_cbs(s->hds);
        s->mode_ops->after_submit_locked(s);
    }
    qemu_mutex_unlock(&s->lock);
    deferred_flush_unlocked();

    s->qdev.scsi_version = s->qdev.default_scsi_version;
}

void hddsim_common_realize(SCSIHddSimBase *s, const HddSimModeOps *mode_ops,
                           bool fast_mode, Error **errp)
{
    s->mode_ops = mode_ops;
    s->fast_mode = fast_mode;
    s->instance_id = qatomic_fetch_inc(&next_hddsim_instance) + 1U;
    s->zmeta_fd = -1;
    s->zmeta_slot_idx = 1U;
    qemu_mutex_init(&s->lock);
    qemu_mutex_init(&s->zmeta_io_lock);
    QTAILQ_INIT(&s->inflight_writes);
    QTAILQ_INIT(&s->inflight_reads);
    QTAILQ_INIT(&s->deferred_writes);
    QTAILQ_INIT(&s->deferred_reads);
    QTAILQ_INIT(&s->pending_flushes);

    if (s->zone_size_mb != 256U) {
        error_setg(errp, "hddsim: zone_size_mb must be 256 (calibrated HC620 zone geometry)");
        goto fail_early;
    }
    if (s->ncq_depth == 0 || s->ncq_depth > HDS_MAX_NCQ_DEPTH) {
        error_setg(errp, "hddsim: ncq_depth must be between 1 and %u", HDS_MAX_NCQ_DEPTH);
        goto fail_early;
    }
    if (s->max_open_zones == 0 || s->max_open_zones > 4096U) {
        error_setg(errp, "hddsim: max_open_zones (%u) out of range [1..4096]", s->max_open_zones);
        goto fail_early;
    }

    uint64_t zone_sectors = (uint64_t)s->zone_size_mb * 2048ULL;

    if (s->use_ram) {
        if (!s->qdev.conf.blk) {
            s->qdev.conf.blk = blk_new(qemu_get_aio_context(), 0, BLK_PERM_ALL);
            int rc = blk_attach_dev(s->qdev.conf.blk, &s->qdev.qdev);
            if (rc < 0) {
                blk_unref(s->qdev.conf.blk);
                s->qdev.conf.blk = NULL;
                error_setg_errno(errp, -rc, "hddsim: failed to attach anonymous BlockBackend");
                goto fail_early;
            }
            s->created_anon_blk = true;
        }
        if (blk_get_aio_context(s->qdev.conf.blk) != qemu_get_aio_context() &&
            !s->qdev.hba_supports_iothread) {
            error_setg(errp, "HBA does not support iothreads");
            goto fail_blk;
        }
        if (s->nr_zones == 0) {
            s->nr_zones = 256U;
        }
    } else {
        if (!s->qdev.conf.blk) {
            error_setg(errp, "hddsim: drive property must be set when ram=off");
            goto fail_early;
        }
        if (!blk_is_inserted(s->qdev.conf.blk)) {
            error_setg(errp, "hddsim: drive is empty");
            goto fail_early;
        }
        s->qdev.conf.logical_block_size = 512;
        s->qdev.conf.physical_block_size = 4096;
        if (!blkconf_blocksizes(&s->qdev.conf, errp)) {
            goto fail_early;
        }
        if (blk_get_aio_context(s->qdev.conf.blk) != qemu_get_aio_context() &&
            !s->qdev.hba_supports_iothread) {
            error_setg(errp, "HBA does not support iothreads");
            goto fail_early;
        }
        bool read_only = !blk_supports_write_perm(s->qdev.conf.blk);
        if (!blkconf_apply_backend_options(&s->qdev.conf, read_only, false, errp)) {
            goto fail_early;
        }
        uint64_t backend_sectors = 0;
        blk_get_geometry(s->qdev.conf.blk, &backend_sectors);
        if (s->nr_zones == 0) {
            uint64_t derived = backend_sectors / zone_sectors;
            if (derived > HDS_REF_TOTAL_ZONES) {
                derived = HDS_REF_TOTAL_ZONES;
            }
            s->nr_zones = (uint32_t)derived;
        }
        uint64_t needed_sectors = (uint64_t)s->nr_zones * zone_sectors;
        if (s->nr_zones < 8U || s->nr_zones > HDS_REF_TOTAL_ZONES ||
            backend_sectors < needed_sectors) {
            error_setg(errp, "hddsim: invalid nr_zones=%u or backing sectors (%llu < %llu)",
                       s->nr_zones, (unsigned long long)backend_sectors,
                       (unsigned long long)needed_sectors);
            goto fail_early;
        }
    }

    if (s->nr_zones < 8U || s->nr_zones > HDS_REF_TOTAL_ZONES) {
        error_setg(errp, "hddsim: nr_zones (%u) must be in [8..%u]",
                   s->nr_zones, HDS_REF_TOTAL_ZONES);
        goto fail_blk;
    }
    if (s->pmr_zones >= s->nr_zones) {
        error_setg(errp, "hddsim: pmr_zones (%u) must be < nr_zones (%u)",
                   s->pmr_zones, s->nr_zones);
        goto fail_blk;
    }

    uint64_t total_sectors = (uint64_t)s->nr_zones * zone_sectors;
    if (s->use_ram) {
        uint64_t bytes64 = total_sectors * BDRV_SECTOR_SIZE;
        if (bytes64 > (uint64_t)(SIZE_MAX / 2U)) {
            error_setg(errp, "hddsim: RAM capacity too large");
            goto fail_blk;
        }
        s->ram_bytes = (size_t)bytes64;
        void *mem = mmap(NULL, s->ram_bytes, PROT_READ | PROT_WRITE,
                         MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
        if (mem == MAP_FAILED) {
            error_setg_errno(errp, errno, "hddsim: mmap(%zu bytes) failed", s->ram_bytes);
            goto fail_blk;
        }
        qemu_madvise(mem, s->ram_bytes, QEMU_MADV_DONTDUMP);
        s->ram_ptr = (uint8_t *)mem;
    }

    if (!s->vendor) {
        s->vendor = g_strdup("ATA     ");
    }
    if (!s->product) {
        s->product = g_strdup("HSH721414ALE6M0 ");
    }
    if (!s->version) {
        s->version = g_strdup("T240");
    }
    if (!s->serial) {
        s->serial = g_strdup_printf("%s%04u",
                                    fast_mode ? "HC620FS" : "HC620RT",
                                    s->instance_id);
    }

    s->default_wce = s->wce;
    s->default_rcd = s->rcd;
    s->qdev.blocksize = 512;
    s->qdev.type = TYPE_ZBC;
    s->qdev.max_lba = total_sectors - 1ULL;
    s->qdev.scsi_version = s->qdev.default_scsi_version;

    hds_params_t p;
    hds_default_params(&p, s->nr_zones, s->pmr_zones);
    p.nr_pmr_zones = s->pmr_zones;
    p.explicit_pmr_zones = true;
    p.zone_sectors = zone_sectors;
    p.max_open_zones = s->max_open_zones;
    p.ncq_depth = s->ncq_depth;
    p.wce = s->wce;
    p.rcd = s->rcd;
    p.urswrz = s->urswrz;
    p.head_profile = s->head_profile;

    s->hds = hds_create(&p, hddsim_on_sim_done_locked, s);
    if (!s->hds) {
        error_setg(errp, "hddsim: hds_create failed");
        goto fail_ram;
    }

    if (!s->use_ram && s->zmeta_path && *s->zmeta_path) {
        uint64_t loaded_seq = 0ULL;
        uint32_t loaded_slot = 1U;
        if (hds_load_state_ex(s->hds, s->zmeta_path, &loaded_seq, &loaded_slot) < 0) {
            hds_destroy(s->hds);
            s->hds = NULL;
            error_setg(errp, "hddsim: corrupt or mismatched zmeta file '%s'", s->zmeta_path);
            goto fail_ram;
        }
        s->zmeta_gen_ctr = loaded_seq;
        qatomic_store_release(&s->zmeta_written_gen, loaded_seq);
        s->zmeta_slot_idx = loaded_slot;
    }

    s->dur_zones = g_new0(hds_durable_zone_t, s->nr_zones);
    s->bk_zones = g_new0(HddSimZoneBk, s->nr_zones);
    hds_export_durable_zones(s->hds, s->dur_zones);
    for (uint32_t z = 0; z < s->nr_zones; z++) {
        uint64_t z_start = (uint64_t)z * zone_sectors;
        uint64_t init_ve = (z < s->pmr_zones) ? z_start : s->dur_zones[z].ve;
        s->bk_zones[z].reset_gen = 0ULL;
        s->bk_zones[z].contiguous_bk_wp = init_ve;
        s->bk_zones[z].flushed_bk_wp = init_ve;
    }

    int64_t init_vt = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    hds_ns_t init_v = fast_mode ? 1000000ULL : ((init_vt > 0) ? (hds_ns_t)init_vt : 1ULL);
    s->vc.v_now = init_v;
    s->vc.v_epoch_start = init_v;
    s->vc.v_last_done = init_v;
    s->vc.v_settled_done = init_v;
    s->vc.g_anchor_ns = init_vt;
    s->vc.wall_epoch_start_ns = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);
    if (s->guest_qd == 0) {
        s->guest_qd = s->ncq_depth;
    }

    if (!s->use_ram) {
        blk_set_enable_write_cache(s->qdev.conf.blk, s->wce);
    }
    blk_set_dev_ops(s->qdev.conf.blk, &hddsim_block_ops, s);
    if (!s->use_ram) {
        blk_iostatus_enable(s->qdev.conf.blk);
    }

    AioContext *ctx = blk_get_aio_context(s->qdev.conf.blk);
    s->cur_ctx = ctx;
    s->mode_ops->attach_ctx(s, ctx);
    blk_add_aio_context_notifier(s->qdev.conf.blk,
                                 hddsim_attached_aio_context,
                                 hddsim_detach_aio_context, s);

    s->vmstate_entry = qemu_add_vm_change_state_handler(hddsim_vm_state_change, s);
    s->exit_notifier.notify = hddsim_exit_notify;
    qemu_add_exit_notifier(&s->exit_notifier);
    s->exit_notifier_added = true;
    return;

fail_ram:
    if (s->ram_ptr) {
        munmap(s->ram_ptr, s->ram_bytes);
        s->ram_ptr = NULL;
    }
fail_blk:
    if (s->created_anon_blk && s->qdev.conf.blk) {
        blk_detach_dev(s->qdev.conf.blk, &s->qdev.qdev);
        blk_unref(s->qdev.conf.blk);
        s->qdev.conf.blk = NULL;
        s->created_anon_blk = false;
    }
fail_early:
    qemu_mutex_destroy(&s->zmeta_io_lock);
    qemu_mutex_destroy(&s->lock);
}

void hddsim_common_unrealize(SCSIHddSimBase *s)
{
    if (s->qdev.conf.blk) {
        scsi_device_purge_requests(&s->qdev, SENSE_CODE(NO_SENSE));
    }
    if (s->vmstate_entry) {
        qemu_del_vm_change_state_handler(s->vmstate_entry);
        s->vmstate_entry = NULL;
    }
    if (s->exit_notifier_added) {
        qemu_remove_exit_notifier(&s->exit_notifier);
        s->exit_notifier_added = false;
    }
    if (s->qdev.conf.blk) {
        blk_remove_aio_context_notifier(s->qdev.conf.blk,
                                        hddsim_attached_aio_context,
                                        hddsim_detach_aio_context, s);
    }

    persist_clean_shutdown_zmeta(s, "unrealize", true);

    qemu_mutex_lock(&s->lock);
    s->mode_ops->detach_ctx(s);
    drain_backend_queues_locked(s);
    hddsim_drop_all_sim_refs_locked(s);
    if (s->hds) {
        hds_destroy(s->hds);
        s->hds = NULL;
    }
    if (s->bk_zones) {
        for (uint32_t z = 0; z < s->nr_zones; z++) {
            g_free(s->bk_zones[z].ooo);
        }
        g_free(s->bk_zones);
        s->bk_zones = NULL;
    }
    g_free(s->dur_zones);
    s->dur_zones = NULL;
    if (s->ram_ptr) {
        munmap(s->ram_ptr, s->ram_bytes);
        s->ram_ptr = NULL;
    }
    qemu_mutex_unlock(&s->lock);
    deferred_flush_unlocked();

    if (s->created_anon_blk && s->qdev.conf.blk) {
        blk_set_dev_ops(s->qdev.conf.blk, NULL, NULL);
        blk_detach_dev(s->qdev.conf.blk, &s->qdev.qdev);
        blk_unref(s->qdev.conf.blk);
        s->qdev.conf.blk = NULL;
        s->created_anon_blk = false;
    }

    qemu_mutex_lock(&s->zmeta_io_lock);
    if (s->zmeta_fd >= 0) {
        close(s->zmeta_fd);
        s->zmeta_fd = -1;
    }
    qemu_mutex_unlock(&s->zmeta_io_lock);

    qemu_mutex_destroy(&s->zmeta_io_lock);
    qemu_mutex_destroy(&s->lock);
}
