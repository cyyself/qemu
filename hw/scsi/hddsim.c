/*
 * HGST Ultrastar DC HC620 ZBC Host-Managed SMR HDD Physics & Firmware Engine
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hddsim.h"

#include <dirent.h>
#include <libgen.h>
#include <math.h>

#define TOTAL_CYLINDERS 550000U
#define NUM_HEADS 16U
#define INIT_HEAP_CAP 4096U
#define MAX_READ_SEGS 64U
#define MAX_BUSY_LEGS 8U

typedef struct {
    uint32_t   cyl0;
    uint16_t   spt4k;
    uint16_t   pitch_q8;
    uint8_t    head0;
    uint8_t    type;
    hds_turn_t phi0;
    hds_turn_t track_skew;
    double     bw_read_mib_s;
    double     bw_write_mib_s;
} hds_pzone_geom_t;

typedef struct {
    uint32_t   cyl;
    uint8_t    head;
    uint16_t   spt4k;
    hds_turn_t phi;
    double     bw_read_mib_s;
    double     bw_write_mib_s;
} hds_pos_t;

typedef struct {
    hds_ns_t rearm_ns;
    hds_ns_t seek_ns;
    hds_ns_t rot_ns;
    hds_ns_t start_ns;
} hds_access_t;

typedef struct {
    uint64_t lba512;
    uint32_t len512;
    uint64_t gen;
} hds_ext_t;

typedef struct {
    uint64_t lba512;
    uint32_t len512;
} hds_comm_ext_t;

typedef struct {
    uint64_t       start_lba;
    uint64_t       cap_lba;
    uint64_t       wp_reserved;  /* Host-visible WP (ordered CDB reservation) */
    uint64_t       wp_cache;     /* Admitted WCE frontier; SWR dirty == wp_cache - wp_media */
    uint64_t       wp_media;     /* Durable platter frontier */
    uint64_t       valid_end;    /* Positive contiguous payload-committed frontier */
    uint64_t       pre_finish_wp;
    uint8_t        type;
    uint8_t        cond;
    bool           explicit_finish_pending;
    bool           explicit_finish_durable;
    uint64_t       reset_gen;
    uint64_t       last_open_seq;
    hds_ext_t     *conv_exts;
    uint32_t       nr_conv_exts;
    uint32_t       cap_conv_exts;
    uint64_t       conv_dirty_sec512;
    hds_comm_ext_t *comm_exts;
    uint32_t       nr_comm_exts;
    uint32_t       cap_comm_exts;
    bool           in_rr_dirty;
} hds_zone_state_t;

typedef enum {
    SVC_NONE = 0,
    SVC_WCE_CACHED,
    SVC_SYNC_MEDIA,
    SVC_PINGPONG_SYNC,
} hds_svc_t;

typedef struct {
    bool      active;
    bool      in_ncq;
    bool      payload_ready;
    bool      dispatched;
    bool      waiting_wce_space;
    bool      host_canceled;
    hds_svc_t svc;
    uint64_t  req_id;
    uint64_t  seq;
    uint64_t  zone_reset_gen;
    hds_ns_t  t_arr;
    hds_opc_t op;
    uint64_t  lba512;
    uint32_t  nr_sec512;
    uint32_t  flags;
    uint32_t  zone_idx;
    uint64_t  out_lba512;
} hds_slot_t;

typedef struct {
    bool     active;
    bool     had_dirty;
    uint64_t req_id;
    uint64_t arr_seq;
    hds_ns_t arr_ns;
} hds_flush_waiter_t;

typedef struct {
    bool      active;
    uint64_t  req_id;
    uint64_t  arr_seq;
    hds_ns_t  arr_ns;
    hds_ns_t  lat_ns;
    uint32_t  nr_zones;
    uint32_t *zones;
    uint64_t *rgens;
    uint64_t *prev_wps;
} hds_finish_waiter_t;

typedef enum {
    EV_REQ_DONE = 1,
    EV_MEDIA_DONE = 2,
    EV_FLUSH_DONE = 3,
    EV_IDLE_CHECK = 4,
} hds_ev_kind_t;

typedef struct {
    hds_ns_t      t;
    uint8_t       prio;
    uint64_t      seq;
    hds_ev_kind_t kind;
    bool          canceled;
    uint64_t      req_id;
    uint32_t      slot_idx;
    hds_ns_t      t_arr;
    hds_opc_t     op;
    hds_status_t  status;
    uint64_t      out_lba512;
} hds_event_t;

typedef struct {
    bool     valid;
    uint64_t start_lba512;
    uint32_t len_sec512;
    uint64_t lru_tick;
} hds_rcache_seg_t;

typedef struct {
    bool     live;
    uint32_t zone_idx;
    uint64_t seg_start_lba;
    uint64_t base_lba;
    uint64_t limit_lba;
    hds_ns_t base_ns;
    hds_ns_t limit_ns;
    hds_ns_t charged_until_ns;
    hds_ns_t frozen_ns;
    double   bw_mib_s;
} hds_ra_t;

typedef enum {
    BCOMP_REARM = 0,
    BCOMP_SEEK,
    BCOMP_ROT,
    BCOMP_RD,
    BCOMP_WR,
    BCOMP_DST_SEEK,
    BCOMP_DST_ROT,
    BCOMP_DST_XFER,
} hds_bcomp_t;

typedef struct {
    hds_ns_t    s;
    hds_ns_t    e;
    hds_bcomp_t comp;
} hds_busy_leg_t;

typedef struct {
    bool           busy;
    bool           is_destage;
    bool           is_write;
    bool           is_pingpong;
    bool           is_journal_batch;
    uint32_t       destage_zone;
    uint64_t       destage_reset_gen;
    uint64_t       destage_max_wgen;
    uint64_t       destage_lba512;
    uint32_t       destage_len512;
    uint32_t       pingpong_prev_zone;
    uint64_t       pingpong_prev_target_lba;
    uint64_t       pingpong_prev_rgen;
    uint32_t       nr_slots;
    uint32_t       slots[HDS_MAX_NCQ_DEPTH];
    uint64_t       slot_req_ids[HDS_MAX_NCQ_DEPTH];
    hds_ns_t       slot_done_ns[HDS_MAX_NCQ_DEPTH];
    uint32_t       batch_zones[HDS_MAX_NCQ_DEPTH];
    uint64_t       batch_s_lba[HDS_MAX_NCQ_DEPTH];
    uint64_t       batch_e_lba[HDS_MAX_NCQ_DEPTH];
    uint64_t       batch_rgen[HDS_MAX_NCQ_DEPTH];
    uint64_t       run_s;
    uint64_t       run_e;
    uint32_t       run_zone;
    uint64_t       run_reset_gen;
    hds_pos_t      end_pos;
    bool           sets_wr_rearm;
    uint32_t       nr_legs;
    hds_busy_leg_t legs[MAX_BUSY_LEGS];
} hds_active_op_t;

typedef struct {
    uint64_t     req_id;
    hds_status_t status;
    hds_ns_t     done_ns;
    uint64_t     out_lba512;
} hds_cb_item_t;

struct hds_disk {
    hds_params_t        p;
    hds_done_cb         cb;
    void               *cb_ctx;

    hds_pzone_geom_t   *ref_geom;
    uint32_t           *phys_zone;
    hds_zone_state_t   *zones;

    uint32_t            nr_exp_open;
    uint32_t            nr_imp_open;
    uint64_t            open_seq_ctr;

    hds_ns_t            now_ns;
    uint32_t            cur_cyl;
    uint8_t             cur_head;
    uint32_t            last_destage_zone;
    uint64_t            wr_stream_next_lba;
    hds_ns_t            wr_stream_valid_until;
    hds_ns_t            wr_rearm_until;
    hds_ns_t            zbc_ctx_free;
    hds_ns_t            link_out_free;
    hds_ns_t            link_in_free;
    hds_ns_t            last_host_io_ns;
    hds_active_op_t     cur_op;

    hds_slot_t          slots[HDS_MAX_HOST_QUEUE];
    uint32_t            ncq_count;
    uint64_t            seq_ctr;

    hds_flush_waiter_t  flushes[HDS_MAX_FLUSH_WAITERS];
    uint32_t            nr_flushes;
    hds_finish_waiter_t finishes[HDS_MAX_FINISH_WAITERS];
    uint32_t            nr_finishes;

    hds_ns_t            busy_cursor_ns;
    uint64_t            busy_overlap_ns;

    uint64_t            dirty_sectors512;
    bool                wce_draining;
    bool                force_drain_all;
    uint32_t            total_conv_extents;
    uint32_t            max_conv_extents;
    uint64_t            wce_cap_sec512;
    uint64_t            wce_hwm_sec512;
    uint64_t            wce_lwm_sec512;
    uint64_t            write_gen;
    uint32_t           *rr_dirty_zones;
    uint32_t            rr_head;
    uint32_t            rr_count;

    uint32_t            hist_zone[2];
    uint64_t            hist_end_lba[2];
    uint64_t            cur_stream_bytes;
    uint64_t            prev_stream_bytes;
    uint32_t            pingpong_streak;

    hds_ra_t            ra;
    hds_rcache_seg_t    rcache[MAX_READ_SEGS];
    uint64_t            rcache_tick;

    hds_event_t        *heap;
    uint32_t            heap_sz;
    uint32_t            heap_cap;
    uint64_t            ev_seq;
    bool                idle_event_queued;

    hds_cb_item_t      *cb_q;
    uint32_t            cb_q_head;
    uint32_t            cb_q_tail;
    uint32_t            cb_q_cap;
    bool                in_transition;
    bool                draining_cbs;

    hds_stats_t         stats;
    hds_tstats_t        tstats;
};

static inline hds_turn_t spindle_at(hds_ns_t t) {
    return (hds_turn_t)(((t % HDS_T_REV_NS) << 32) / HDS_T_REV_NS);
}

static inline hds_ns_t rot_wait_ns(hds_turn_t target_phi, hds_turn_t cur_phi) {
    return ((uint64_t)(hds_turn_t)(target_phi - cur_phi) * HDS_T_REV_NS) >> 32;
}

static inline hds_ns_t us_to_ns(double us) {
    return (us <= 0.0) ? 0ULL : (hds_ns_t)(us * 1000.0 + 0.5);
}

static inline hds_ns_t calc_xfer_ns(uint64_t nr_sec512, double bw_mib_s) {
    double bytes = (double)nr_sec512 * 512.0;
    double sec = bytes / (bw_mib_s * 1048576.0);
    return (hds_ns_t)(sec * 1e9 + 0.5);
}

static inline uint64_t zone_dirty_sec(const hds_zone_state_t *zs) {
    if (zs->type == HDS_ZT_CONV) {
        return zs->conv_dirty_sec512;
    }
    return (zs->wp_cache > zs->wp_media) ? (zs->wp_cache - zs->wp_media) : 0ULL;
}

static void add_comp_ns(hds_tstats_t *ts, hds_bcomp_t c, hds_ns_t dt) {
    switch (c) {
    case BCOMP_REARM:    ts->rearm_ns += dt; break;
    case BCOMP_SEEK:     ts->seek_ns += dt; break;
    case BCOMP_ROT:      ts->rot_ns += dt; break;
    case BCOMP_RD:       ts->media_rd_ns += dt; break;
    case BCOMP_WR:       ts->media_wr_ns += dt; break;
    case BCOMP_DST_SEEK: ts->dst_seek_ns += dt; break;
    case BCOMP_DST_ROT:  ts->dst_rot_ns += dt; break;
    case BCOMP_DST_XFER: ts->dst_xfer_ns += dt; break;
    }
}

static void sub_comp_ns(hds_tstats_t *ts, hds_bcomp_t c, hds_ns_t dt) {
    uint64_t *p = NULL;
    switch (c) {
    case BCOMP_REARM:    p = &ts->rearm_ns; break;
    case BCOMP_SEEK:     p = &ts->seek_ns; break;
    case BCOMP_ROT:      p = &ts->rot_ns; break;
    case BCOMP_RD:       p = &ts->media_rd_ns; break;
    case BCOMP_WR:       p = &ts->media_wr_ns; break;
    case BCOMP_DST_SEEK: p = &ts->dst_seek_ns; break;
    case BCOMP_DST_ROT:  p = &ts->dst_rot_ns; break;
    case BCOMP_DST_XFER: p = &ts->dst_xfer_ns; break;
    }
    if (p) {
        *p = (*p >= dt) ? (*p - dt) : 0ULL;
    }
}

static void record_media_busy(hds_disk_t *d, hds_ns_t interval_start, hds_ns_t interval_end) {
    if (interval_end <= interval_start) return;
    if (interval_start < d->busy_cursor_ns) {
        hds_ns_t ov = (interval_end <= d->busy_cursor_ns)
                      ? (interval_end - interval_start)
                      : (d->busy_cursor_ns - interval_start);
        d->busy_overlap_ns += ov;
        assert(interval_start >= d->busy_cursor_ns);
    }
    d->tstats.media_busy_ns += (interval_end - interval_start);
    if (interval_end > d->busy_cursor_ns) {
        d->busy_cursor_ns = interval_end;
    }
}

static void push_op_leg(hds_disk_t *d, hds_active_op_t *op,
                        hds_ns_t *cursor, hds_ns_t dur, hds_bcomp_t comp) {
    if (dur == 0) return;
    hds_ns_t s = *cursor;
    hds_ns_t e = s + dur;
    *cursor = e;
    add_comp_ns(&d->tstats, comp, dur);
    record_media_busy(d, s, e);
    assert(op->nr_legs < MAX_BUSY_LEGS);
    op->legs[op->nr_legs++] = (hds_busy_leg_t){ .s = s, .e = e, .comp = comp };
}

static void free_finish_waiter(hds_finish_waiter_t *fw) {
    free(fw->zones);
    free(fw->rgens);
    free(fw->prev_wps);
    memset(fw, 0, sizeof(*fw));
}

static void swr_clear_committed_exts(hds_zone_state_t *zs) {
    zs->nr_comm_exts = 0;
}

static void swr_truncate_committed_above(hds_zone_state_t *zs, uint64_t max_lba) {
    if (zs->valid_end > max_lba) {
        zs->valid_end = max_lba;
    }
    uint32_t keep = 0;
    for (uint32_t i = 0; i < zs->nr_comm_exts; i++) {
        if (zs->comm_exts[i].lba512 >= max_lba) continue;
        uint64_t end = zs->comm_exts[i].lba512 + zs->comm_exts[i].len512;
        if (end > max_lba) {
            zs->comm_exts[i].len512 = (uint32_t)(max_lba - zs->comm_exts[i].lba512);
        }
        zs->comm_exts[keep++] = zs->comm_exts[i];
    }
    zs->nr_comm_exts = keep;
}

/* Positive contiguous payload-committed tracking: valid_end NEVER advances over missing slots! */
static void swr_record_committed_range(hds_zone_state_t *zs, uint64_t lba512, uint32_t len512) {
    if (zs->type != HDS_ZT_SWR || len512 == 0) return;
    uint64_t end = lba512 + len512;
    if (end <= zs->valid_end) return;
    if (lba512 <= zs->valid_end) {
        zs->valid_end = end;
    } else {
        if (zs->nr_comm_exts >= zs->cap_comm_exts) {
            uint32_t ncap = zs->cap_comm_exts ? zs->cap_comm_exts * 2U : 16U;
            hds_comm_ext_t *nc = realloc(zs->comm_exts, ncap * sizeof(hds_comm_ext_t));
            if (!nc) abort();
            zs->comm_exts = nc;
            zs->cap_comm_exts = ncap;
        }
        uint32_t pos = zs->nr_comm_exts;
        while (pos > 0 && zs->comm_exts[pos - 1U].lba512 > lba512) {
            zs->comm_exts[pos] = zs->comm_exts[pos - 1U];
            pos--;
        }
        zs->comm_exts[pos] = (hds_comm_ext_t){ .lba512 = lba512, .len512 = len512 };
        zs->nr_comm_exts++;
        return;
    }

    uint32_t drop = 0;
    while (drop < zs->nr_comm_exts && zs->comm_exts[drop].lba512 <= zs->valid_end) {
        uint64_t ce = zs->comm_exts[drop].lba512 + zs->comm_exts[drop].len512;
        if (ce > zs->valid_end) zs->valid_end = ce;
        drop++;
    }
    if (drop > 0) {
        memmove(zs->comm_exts, zs->comm_exts + drop,
                (zs->nr_comm_exts - drop) * sizeof(hds_comm_ext_t));
        zs->nr_comm_exts -= drop;
    }
}

static void record_dirty_peak(hds_disk_t *d) {
    uint64_t bytes = d->dirty_sectors512 * 512ULL;
    if (bytes > d->stats.dirty_bytes_peak) {
        d->stats.dirty_bytes_peak = bytes;
    }
    if (d->dirty_sectors512 <= d->wce_lwm_sec512 &&
        d->total_conv_extents <= d->max_conv_extents / 4U) {
        d->wce_draining = false;
    }
    if (d->dirty_sectors512 == 0) {
        d->force_drain_all = false;
    }
}

static void record_cmd_lat(hds_disk_t *d, hds_opc_t op, hds_ns_t t_arr, hds_ns_t done_ns) {
    if (done_ns < t_arr) return;
    uint64_t lat = done_ns - t_arr;
    uint32_t b = 0;
    if (lat > 1ULL) {
        uint64_t v = lat;
        while ((v >>= 1) != 0 && b < 39U) b++;
    }
    if (op == HDS_OP_READ) {
        d->tstats.rd_lat_sum_ns += lat;
        if (lat > d->tstats.rd_lat_max_ns) d->tstats.rd_lat_max_ns = lat;
        d->tstats.rd_lat_log2[b]++;
    } else if (op == HDS_OP_WRITE) {
        d->tstats.wr_lat_sum_ns += lat;
        if (lat > d->tstats.wr_lat_max_ns) d->tstats.wr_lat_max_ns = lat;
        d->tstats.wr_lat_log2[b]++;
    }
}

static void enqueue_cb(hds_disk_t *d, uint64_t req_id, hds_status_t st,
                       hds_ns_t done_ns, uint64_t out_lba) {
    if (!d->cb) return;
    if (d->cb_q_tail >= d->cb_q_cap) {
        if (d->cb_q_head > 0) {
            uint32_t rem = d->cb_q_tail - d->cb_q_head;
            if (rem > 0) {
                memmove(d->cb_q, d->cb_q + d->cb_q_head, rem * sizeof(hds_cb_item_t));
            }
            d->cb_q_tail = rem;
            d->cb_q_head = 0;
        }
        if (d->cb_q_tail >= d->cb_q_cap) {
            uint32_t ncap = d->cb_q_cap ? d->cb_q_cap * 2U : 256U;
            hds_cb_item_t *nq = realloc(d->cb_q, ncap * sizeof(hds_cb_item_t));
            if (!nq) abort();
            d->cb_q = nq;
            d->cb_q_cap = ncap;
        }
    }
    d->cb_q[d->cb_q_tail++] = (hds_cb_item_t){
        .req_id = req_id, .status = st, .done_ns = done_ns, .out_lba512 = out_lba
    };
}

void hds_drain_cbs(hds_disk_t *d) {
    if (d->in_transition || d->draining_cbs || !d->cb) return;
    d->draining_cbs = true;
    while (d->cb_q_head < d->cb_q_tail) {
        hds_cb_item_t item = d->cb_q[d->cb_q_head++];
        if (d->cb_q_head == d->cb_q_tail) {
            d->cb_q_head = 0;
            d->cb_q_tail = 0;
        }
        d->cb(d->cb_ctx, item.req_id, item.status, item.done_ns, item.out_lba512);
    }
    d->draining_cbs = false;
}

static bool ev_less(const hds_event_t *a, const hds_event_t *b) {
    if (a->t != b->t) return a->t < b->t;
    if (a->prio != b->prio) return a->prio < b->prio;
    return a->seq < b->seq;
}

static void heap_push(hds_disk_t *d, hds_event_t ev) {
    if (ev.t < d->now_ns) {
        ev.t = d->now_ns;
    }
    if (d->heap_sz >= d->heap_cap) {
        uint32_t ncap = d->heap_cap ? d->heap_cap * 2U : INIT_HEAP_CAP;
        hds_event_t *nh = realloc(d->heap, ncap * sizeof(hds_event_t));
        if (!nh) abort();
        d->heap = nh;
        d->heap_cap = ncap;
    }
    ev.seq = ++d->ev_seq;
    uint32_t i = d->heap_sz++;
    d->heap[i] = ev;
    while (i > 0) {
        uint32_t p = (i - 1U) / 2U;
        if (!ev_less(&d->heap[i], &d->heap[p])) break;
        hds_event_t tmp = d->heap[i];
        d->heap[i] = d->heap[p];
        d->heap[p] = tmp;
        i = p;
    }
}

static hds_event_t heap_pop(hds_disk_t *d) {
    hds_event_t top = d->heap[0];
    d->heap_sz--;
    if (d->heap_sz > 0) {
        d->heap[0] = d->heap[d->heap_sz];
        uint32_t i = 0;
        for (;;) {
            uint32_t l = 2U * i + 1U, r = 2U * i + 2U, best = i;
            if (l < d->heap_sz && ev_less(&d->heap[l], &d->heap[best])) best = l;
            if (r < d->heap_sz && ev_less(&d->heap[r], &d->heap[best])) best = r;
            if (best == i) break;
            hds_event_t tmp = d->heap[i];
            d->heap[i] = d->heap[best];
            d->heap[best] = tmp;
            i = best;
        }
    }
    return top;
}

void hds_default_params(hds_params_t *p, uint32_t nr_zones, uint32_t nr_pmr_zones) {
    memset(p, 0, sizeof(*p));
    p->nr_zones = nr_zones ? nr_zones : 256U;
    p->nr_pmr_zones = nr_pmr_zones ? nr_pmr_zones
                                   : (p->nr_zones == HDS_REF_TOTAL_ZONES ? HDS_REF_PMR_ZONES : 16U);
    p->explicit_pmr_zones = (nr_pmr_zones != 0);
    if (p->nr_pmr_zones >= p->nr_zones) {
        p->nr_pmr_zones = p->nr_zones / 4U;
    }
    p->zone_sectors = HDS_ZONE_SECTORS_DEFAULT;
    p->max_open_zones = HDS_MAX_OPEN_ZONES_DEFAULT;
    p->ncq_depth = HDS_MAX_NCQ_DEPTH;
    p->wce = true;
    p->rcd = false;
    p->urswrz = true;

    p->read_cmd_ovh_us = 63.0;
    p->write_cmd_ovh_us = 32.0;
    p->link_read_mib_s = 530.0;
    p->link_write_mib_s = 512.0;
    p->empty_flush_us = 880.0;
    p->unwritten_read_us = 950.0;

    p->seek_a_ms = 1.02;
    p->seek_b_sqrt_ms = 6.25;
    p->seek_c_lin_ms = 7.20;
    p->head_switch_ms = 0.65;
    p->write_settle_ms = 0.35;
    p->rpo_guard_us = 160.0;
    p->sync_wr_rearm_us = 2700.0;
    p->sync_journal_gap_kib = 192U;

    p->sptf_aging_alpha = 0.008;
    p->starve_cap_ms = 450.0;
    p->read_bridge_gap_kib = 128U;

    p->read_cache_segs = 32U;
    p->read_cache_seg_kib = 1024U;
    p->wce_cap_mib = 104.0;
    p->wce_hwm_mib = 76.0;
    p->wce_lwm_mib = 28.0;
    p->wce_idle_ms = 45.0;
    p->destage_bias_max_ms = 14.0;

    p->z_open_us = 662.6;
    p->z_close_us = 1447.2;
    p->z_finish_us = 1134.3;
    p->z_reset_us = 1250.0;
    p->z_reset_all_us = 1098780.0;

    p->head_profile = false;
    p->use_sdc_anchor_heads = true;
    static const double default_head_bpi[16] = {
        1.0314, 1.0134, 1.0034, 0.8835,
        1.0254, 0.9904, 1.0913, 1.0014,
        1.0663, 0.9115, 1.0394, 0.9614,
        0.9954, 1.0643, 0.8545, 0.9674
    };
    memcpy(p->head_bpi_scale, default_head_bpi, sizeof(default_head_bpi));
    p->serp_tracks_per_band = 340U;
    p->dirty_flush_ovh_us = 1350.0;
}

static bool lookup_calibrated_sdc_head(uint32_t pz, uint8_t *out_head) {
    static const struct { uint32_t z; uint8_t h; } tbl[] = {
        {524U, 0U}, {530U, 4U}, {1000U, 4U}, {2500U, 2U}, {5000U, 8U}, {7500U, 3U}, {10000U, 15U}, {12500U, 7U},
        {15000U, 14U}, {17500U, 10U}, {20000U, 9U}, {22500U, 8U}, {25000U, 6U}, {27500U, 13U}, {30000U, 11U}, {32500U, 0U},
        {35000U, 15U}, {37500U, 4U}, {38984U, 3U}, {38985U, 10U}, {38986U, 4U}, {38987U, 3U}, {38988U, 10U}, {38989U, 13U},
        {38990U, 13U}, {38991U, 13U}, {38992U, 3U}, {38993U, 3U}, {38994U, 1U}, {38995U, 6U}, {38996U, 6U}, {38997U, 4U},
        {38998U, 4U}, {38999U, 4U}, {39000U, 4U}, {39001U, 6U}, {39002U, 6U}, {39003U, 9U}, {39004U, 9U}, {39005U, 9U},
        {39006U, 1U}, {39007U, 8U}, {39008U, 8U}, {39009U, 15U}, {39010U, 15U}, {39011U, 4U}, {39012U, 4U}, {39013U, 6U},
        {39014U, 6U}, {39015U, 9U}, {40000U, 12U}, {42500U, 10U}, {45000U, 11U}, {47500U, 5U}, {50000U, 4U}, {51500U, 11U},
        {52150U, 7U},
    };
    int lo = 0, hi = (int)(sizeof(tbl) / sizeof(tbl[0])) - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (tbl[mid].z == pz) {
            *out_head = tbl[mid].h;
            return true;
        }
        if (tbl[mid].z < pz) lo = mid + 1;
        else hi = mid - 1;
    }
    return false;
}

static double interp_smr_read_bw(uint32_t pz) {
    static const struct { uint32_t z; double bw; } knots[] = {
        {524, 242.24},   {2500, 236.50},  {5000, 238.00},  {10000, 212.00},
        {17500, 209.00}, {25000, 204.50}, {30000, 174.00}, {35000, 162.00},
        {40000, 152.22}, {45000, 133.09}, {50000, 126.00}, {52155, 114.80}
    };
    const int nk = (int)(sizeof(knots) / sizeof(knots[0]));
    if (pz <= knots[0].z) return knots[0].bw;
    if (pz >= knots[nk - 1].z) return knots[nk - 1].bw;
    for (int i = 0; i < nk - 1; i++) {
        if (pz >= knots[i].z && pz <= knots[i + 1].z) {
            double t = (double)(pz - knots[i].z) / (double)(knots[i + 1].z - knots[i].z);
            return knots[i].bw + t * (knots[i + 1].bw - knots[i].bw);
        }
    }
    return 180.0;
}

static int build_reference_geometry(hds_disk_t *d) {
    d->ref_geom = calloc(HDS_REF_TOTAL_ZONES, sizeof(hds_pzone_geom_t));
    if (!d->ref_geom) return -1;
    const double rho = 0.470;
    const double skew_frac = 0.065;

    uint32_t pmr_cyl_base = (uint32_t)(0.660 * TOTAL_CYLINDERS);
    for (uint32_t pz = 0; pz < HDS_REF_PMR_ZONES; pz++) {
        double v_pos = fabs(((double)pz - 261.5) / 261.5);
        double bw_r = 133.81 + (150.06 - 133.81) * v_pos;
        double bw_w = bw_r * 0.985;
        double bytes_per_trk = (bw_r * 1048576.0) * (HDS_T_REV_NS / 1e9) * (1.0 + skew_frac);
        uint16_t spt4k = (uint16_t)fmax(128.0, floor(bytes_per_trk / 4096.0 + 0.5));

        uint32_t fold_idx = (pz < 262U) ? pz : (523U - pz);
        d->ref_geom[pz].cyl0 = pmr_cyl_base + fold_idx * 160U;
        d->ref_geom[pz].spt4k = spt4k;
        d->ref_geom[pz].pitch_q8 = 384U;
        d->ref_geom[pz].head0 = (uint8_t)((pz < 262U) ? 0U : 1U);
        d->ref_geom[pz].type = HDS_ZT_CONV;
        d->ref_geom[pz].phi0 = (hds_turn_t)(pz * 2654435761U);
        d->ref_geom[pz].track_skew = (hds_turn_t)(0.075 * 4294967296.0);
        d->ref_geom[pz].bw_read_mib_s = bw_r;
        d->ref_geom[pz].bw_write_mib_s = bw_w;
    }

    uint32_t band_idx = 0U;
    uint32_t slot_in_band = 0U;
    uint8_t serp_head = 0U;
    double rem_tracks_on_head = 0.0;
    uint32_t band_cyl_base = 0U;
    uint32_t trk_per_band = d->p.serp_tracks_per_band ? d->p.serp_tracks_per_band : 340U;

    for (uint32_t pz = HDS_REF_PMR_ZONES; pz < HDS_REF_TOTAL_ZONES; pz++) {
        double f = (double)(pz - HDS_REF_PMR_ZONES) / (double)(HDS_REF_SMR_ZONES - 1U);
        double u = (1.0 - sqrt(1.0 - (1.0 - rho * rho) * f)) / (1.0 - rho);
        double bw_r;
        double bw_w;
        uint8_t head0;
        uint32_t cyl0;

        if (!d->p.head_profile) {
            bw_r = interp_smr_read_bw(pz);
            bw_w = bw_r * 0.973;
            head0 = (uint8_t)((pz - HDS_REF_PMR_ZONES) % NUM_HEADS);
            cyl0 = (uint32_t)(u * TOTAL_CYLINDERS);
        } else {
            while (rem_tracks_on_head <= 40.0) {
                uint8_t h_cur = (band_idx % 2U == 0U)
                                ? (uint8_t)slot_in_band
                                : (uint8_t)(NUM_HEADS - 1U - slot_in_band);
                if (slot_in_band == 0U) {
                    band_cyl_base = (uint32_t)(u * TOTAL_CYLINDERS);
                }
                double m_step = (d->p.head_bpi_scale[h_cur] > 0.2)
                                ? d->p.head_bpi_scale[h_cur] : 1.0;
                rem_tracks_on_head += (double)trk_per_band * m_step;
                serp_head = h_cur;
                slot_in_band++;
                if (slot_in_band >= NUM_HEADS) {
                    slot_in_band = 0U;
                    band_idx++;
                }
            }
            head0 = serp_head;
            if (d->p.use_sdc_anchor_heads) {
                uint8_t cal_h = 0U;
                if (lookup_calibrated_sdc_head(pz, &cal_h)) {
                    head0 = cal_h;
                }
            }
            double m_h = (d->p.head_bpi_scale[head0] > 0.2) ? d->p.head_bpi_scale[head0] : 1.0;
            double base_zbr = 1.202339 * u * u - 119.913127 * u + 234.640365;
            bw_r = base_zbr * m_h;
            bw_w = bw_r * 0.976;
            cyl0 = band_cyl_base;
        }

        double bytes_per_trk = (bw_r * 1048576.0) * (HDS_T_REV_NS / 1e9) * (1.0 + skew_frac);
        uint16_t spt4k = (uint16_t)fmax(128.0, floor(bytes_per_trk / 4096.0 + 0.5));
        if (d->p.head_profile) {
            uint32_t zone_trks = (65536U + (uint32_t)spt4k - 1U) / (uint32_t)spt4k;
            rem_tracks_on_head -= (double)zone_trks;
        }

        d->ref_geom[pz].cyl0 = cyl0;
        d->ref_geom[pz].spt4k = spt4k;
        d->ref_geom[pz].pitch_q8 = 256U;
        d->ref_geom[pz].head0 = head0;
        d->ref_geom[pz].type = HDS_ZT_SWR;
        d->ref_geom[pz].phi0 = (hds_turn_t)((pz - HDS_REF_PMR_ZONES) * 374761393U);
        d->ref_geom[pz].track_skew = (hds_turn_t)(0.068 * 4294967296.0);
        d->ref_geom[pz].bw_read_mib_s = bw_r;
        d->ref_geom[pz].bw_write_mib_s = bw_w;
    }
    return 0;
}

static int build_zone_mapping(hds_disk_t *d) {
    uint32_t nz = d->p.nr_zones;
    uint32_t npmr = d->p.nr_pmr_zones;
    uint32_t nsmr = nz - npmr;
    d->phys_zone = calloc(nz, sizeof(uint32_t));
    if (!d->phys_zone) return -1;

    if (nz == HDS_REF_TOTAL_ZONES && npmr == HDS_REF_PMR_ZONES) {
        for (uint32_t z = 0; z < nz; z++) d->phys_zone[z] = z;
        return 0;
    }

    for (uint32_t z = 0; z < npmr; z++) {
        if (npmr <= 32U) {
            d->phys_zone[z] = z;
        } else {
            d->phys_zone[z] = (uint32_t)(((uint64_t)z * (HDS_REF_PMR_ZONES - 1U)) / (npmr - 1U));
        }
    }

    if (nsmr == 0) return 0;

    if (nsmr < 40U || nsmr > 12000U) {
        for (uint32_t i = 0; i < nsmr; i++) {
            uint32_t rz = HDS_REF_PMR_ZONES +
                          (nsmr > 1U ? (uint32_t)(((uint64_t)i * (HDS_REF_SMR_ZONES - 1U)) / (nsmr - 1U)) : 0U);
            d->phys_zone[npmr + i] = rz;
        }
        return 0;
    }

    uint32_t b_std = nsmr / 5U;
    uint32_t b_last = nsmr - 4U * b_std;
    uint32_t base_anchors[5] = {
        600U,
        13000U,
        26324U,
        38984U,
        (HDS_REF_TOTAL_ZONES > b_last + 2U) ? (HDS_REF_TOTAL_ZONES - b_last - 2U) : 45000U
    };
    uint32_t cursor = 0;
    for (uint32_t b = 0; b < 5U; b++) {
        uint32_t blen = (b < 4U) ? b_std : b_last;
        for (uint32_t j = 0; j < blen; j++) {
            uint32_t ref_z = base_anchors[b] + j;
            if (ref_z >= HDS_REF_TOTAL_ZONES) ref_z = HDS_REF_TOTAL_ZONES - 1U;
            d->phys_zone[npmr + cursor + j] = ref_z;
        }
        cursor += blen;
    }
    return 0;
}

static hds_pos_t map_lba_pos(const hds_disk_t *d, uint64_t lba512) {
    uint32_t gz = (uint32_t)(lba512 / d->p.zone_sectors);
    if (gz >= d->p.nr_zones) gz = d->p.nr_zones - 1U;
    uint32_t pz = d->phys_zone[gz];
    const hds_pzone_geom_t *g = &d->ref_geom[pz];

    uint64_t in_zone_sec512 = lba512 % d->p.zone_sectors;
    uint32_t spt512 = (uint32_t)g->spt4k * 8U;
    uint32_t trk_idx = (uint32_t)(in_zone_sec512 / spt512);
    uint32_t s_in_trk512 = (uint32_t)(in_zone_sec512 % spt512);

    uint32_t n_heads = (g->type == HDS_ZT_CONV) ? 2U
                       : (d->p.head_profile ? 1U : NUM_HEADS);
    uint32_t cyl_step = ((trk_idx / n_heads) * g->pitch_q8) >> 8;
    uint32_t cyl;
    if (g->type == HDS_ZT_CONV && pz >= 262U) {
        cyl = (g->cyl0 > cyl_step) ? (g->cyl0 - cyl_step) : 0U;
    } else {
        cyl = g->cyl0 + cyl_step;
    }
    if (cyl >= TOTAL_CYLINDERS) cyl = TOTAL_CYLINDERS - 1U;
    uint8_t head = (g->type == HDS_ZT_CONV)
                   ? (uint8_t)((g->head0 + (trk_idx & 1U)) & 1U)
                   : (d->p.head_profile ? g->head0
                                        : (uint8_t)((g->head0 + (trk_idx % NUM_HEADS)) % NUM_HEADS));
    hds_turn_t phi = g->phi0 + trk_idx * g->track_skew +
                     (hds_turn_t)(((uint64_t)s_in_trk512 << 32) / spt512);

    return (hds_pos_t){
        .cyl = cyl,
        .head = head,
        .spt4k = g->spt4k,
        .phi = phi,
        .bw_read_mib_s = g->bw_read_mib_s,
        .bw_write_mib_s = g->bw_write_mib_s,
    };
}

static hds_ns_t calc_seek_ns(const hds_disk_t *d, uint32_t dcyl, bool head_sw, bool is_write) {
    if (dcyl == 0 && !head_sw) return 0ULL;
    double ms = 0.0;
    if (dcyl > 0) {
        double du = (double)dcyl / (double)TOTAL_CYLINDERS;
        ms = d->p.seek_a_ms + d->p.seek_b_sqrt_ms * sqrt(du) + d->p.seek_c_lin_ms * du;
    }
    if (head_sw && ms < d->p.head_switch_ms) {
        ms = d->p.head_switch_ms;
    }
    if (is_write) {
        ms += d->p.write_settle_ms;
    }
    return us_to_ns(ms * 1000.0);
}

static hds_access_t calc_access_components_from(const hds_disk_t *d, uint32_t from_cyl,
                                                uint8_t from_head, hds_ns_t t0,
                                                const hds_pos_t *to, bool is_write,
                                                bool wait_wr_rearm) {
    hds_ns_t rearm = 0ULL;
    hds_ns_t ready = t0;
    if (wait_wr_rearm && ready < d->wr_rearm_until) {
        rearm = d->wr_rearm_until - ready;
        ready = d->wr_rearm_until;
    }
    uint32_t dcyl = (to->cyl > from_cyl) ? (to->cyl - from_cyl) : (from_cyl - to->cyl);
    bool hsw = (to->head != from_head);
    hds_ns_t mv = calc_seek_ns(d, dcyl, hsw, is_write);
    hds_ns_t arr = ready + mv;
    hds_ns_t rot = rot_wait_ns(to->phi, spindle_at(arr));
    if ((dcyl > 0 || hsw) && rot < us_to_ns(d->p.rpo_guard_us)) {
        rot += HDS_T_REV_NS;
    }
    return (hds_access_t){
        .rearm_ns = rearm,
        .seek_ns = mv,
        .rot_ns = rot,
        .start_ns = arr + rot,
    };
}

static hds_access_t calc_access_components(const hds_disk_t *d, hds_ns_t t0,
                                           const hds_pos_t *to, bool is_write,
                                           bool wait_wr_rearm) {
    return calc_access_components_from(d, d->cur_cyl, d->cur_head, t0, to, is_write, wait_wr_rearm);
}

/* Speculative Read-Ahead Frontier + Busy-Time Accounting */
static uint64_t ra_frontier_lba(const hds_ra_t *ra, hds_ns_t t) {
    if (!ra->live) return 0ULL;
    hds_ns_t te = (t < ra->frozen_ns) ? t : ra->frozen_ns;
    if (te >= ra->limit_ns) return ra->limit_lba;
    if (te <= ra->base_ns) return ra->base_lba;
    double dt_s = (double)(te - ra->base_ns) / 1e9;
    uint64_t adv_sec = (uint64_t)((dt_s * ra->bw_mib_s * 1048576.0) / 512.0);
    uint64_t f = ra->base_lba + adv_sec;
    return (f < ra->limit_lba) ? f : ra->limit_lba;
}

static void charge_ra_busy_up_to(hds_disk_t *d, hds_ns_t now) {
    if (!d->ra.live) return;
    hds_ns_t cap_t = (now < d->ra.limit_ns) ? now : d->ra.limit_ns;
    if (d->ra.frozen_ns < cap_t) cap_t = d->ra.frozen_ns;
    if (cap_t > d->ra.charged_until_ns) {
        hds_ns_t delta = cap_t - d->ra.charged_until_ns;
        d->tstats.media_rd_ns += delta;
        record_media_busy(d, d->ra.charged_until_ns, cap_t);
        d->ra.charged_until_ns = cap_t;
    }
}

static void rcache_store_segment(hds_disk_t *d, uint64_t start_lba, uint32_t len_sec) {
    if (d->p.rcd || len_sec == 0) return;
    uint32_t max_seg_sec = d->p.read_cache_seg_kib * 2U;
    if (max_seg_sec > 0 && len_sec > max_seg_sec) {
        start_lba += (len_sec - max_seg_sec);
        len_sec = max_seg_sec;
    }
    uint32_t nsegs = (d->p.read_cache_segs <= MAX_READ_SEGS) ? d->p.read_cache_segs : MAX_READ_SEGS;
    if (nsegs == 0) return;

    for (uint32_t i = 0; i < nsegs; i++) {
        if (d->rcache[i].valid && d->rcache[i].start_lba512 == start_lba) {
            if (len_sec > d->rcache[i].len_sec512) d->rcache[i].len_sec512 = len_sec;
            d->rcache[i].lru_tick = ++d->rcache_tick;
            return;
        }
    }

    uint32_t victim = 0;
    uint64_t best_tick = UINT64_MAX;
    for (uint32_t i = 0; i < nsegs; i++) {
        if (!d->rcache[i].valid) { victim = i; break; }
        if (d->rcache[i].lru_tick < best_tick) {
            best_tick = d->rcache[i].lru_tick;
            victim = i;
        }
    }
    d->rcache[victim] = (hds_rcache_seg_t){
        .valid = true,
        .start_lba512 = start_lba,
        .len_sec512 = len_sec,
        .lru_tick = ++d->rcache_tick,
    };
}

static void freeze_readahead(hds_disk_t *d, hds_ns_t now) {
    if (!d->ra.live) return;
    charge_ra_busy_up_to(d, now);
    d->ra.frozen_ns = now;
    uint64_t f = ra_frontier_lba(&d->ra, now);
    if (f > d->ra.seg_start_lba) {
        rcache_store_segment(d, d->ra.seg_start_lba, (uint32_t)(f - d->ra.seg_start_lba));
        hds_pos_t endp = map_lba_pos(d, f - 1ULL);
        d->cur_cyl = endp.cyl;
        d->cur_head = endp.head;
    }
    d->ra.live = false;
}

static void start_or_extend_readahead(hds_disk_t *d, uint32_t z, uint64_t seg_start,
                                      uint64_t run_e, hds_ns_t end_ns, double bw) {
    if (d->p.rcd) return;
    const hds_zone_state_t *zs = &d->zones[z];
    uint64_t max_valid = (zs->type == HDS_ZT_CONV) ? (zs->start_lba + zs->cap_lba) : zs->valid_end;
    uint64_t seg_sec = (uint64_t)d->p.read_cache_seg_kib * 2ULL;
    if (seg_sec > 0 && run_e > seg_start + seg_sec) {
        seg_start = run_e - seg_sec;
    }
    uint64_t lim = run_e + seg_sec;
    if (lim > max_valid) lim = max_valid;
    if (lim < run_e) lim = run_e;

    uint64_t cache_end = (run_e < max_valid) ? run_e : max_valid;
    if (cache_end > seg_start) {
        rcache_store_segment(d, seg_start, (uint32_t)(cache_end - seg_start));
    }

    hds_ns_t lim_ns = end_ns + calc_xfer_ns(lim - run_e, bw);
    d->ra = (hds_ra_t){
        .live = (lim > run_e),
        .zone_idx = z,
        .seg_start_lba = seg_start,
        .base_lba = run_e,
        .limit_lba = lim,
        .base_ns = end_ns,
        .limit_ns = lim_ns,
        .charged_until_ns = end_ns,
        .frozen_ns = HDS_NEVER,
        .bw_mib_s = bw,
    };
}

/* Dirty Extent & RR Ring Management */
static void mark_zone_dirty_rr(hds_disk_t *d, uint32_t z) {
    hds_zone_state_t *zs = &d->zones[z];
    if (!zs->in_rr_dirty && zone_dirty_sec(zs) > 0) {
        uint32_t pos = (d->rr_head + d->rr_count) % d->p.nr_zones;
        d->rr_dirty_zones[pos] = z;
        d->rr_count++;
        zs->in_rr_dirty = true;
    }
}

static void remove_zone_from_rr(hds_disk_t *d, uint32_t z) {
    if (!d->zones[z].in_rr_dirty) return;
    uint32_t *tmp = malloc(d->p.nr_zones * sizeof(uint32_t));
    if (!tmp) abort();
    uint32_t new_cnt = 0;
    for (uint32_t i = 0; i < d->rr_count; i++) {
        uint32_t cur = d->rr_dirty_zones[(d->rr_head + i) % d->p.nr_zones];
        if (cur == z) continue;
        tmp[new_cnt++] = cur;
    }
    if (new_cnt > 0) {
        memcpy(d->rr_dirty_zones, tmp, new_cnt * sizeof(uint32_t));
    }
    free(tmp);
    d->rr_head = 0;
    d->rr_count = new_cnt;
    d->zones[z].in_rr_dirty = false;
}

static void conv_insert_dirty_single(hds_disk_t *d, uint32_t z, uint64_t lba512,
                                     uint32_t len512, uint64_t gen) {
    hds_zone_state_t *zs = &d->zones[z];
    if (len512 == 0) return;
    uint64_t ns = lba512, ne = lba512 + len512;

    if (!zs->conv_exts) {
        zs->cap_conv_exts = 64U;
        zs->conv_exts = calloc(zs->cap_conv_exts, sizeof(hds_ext_t));
        if (!zs->conv_exts) abort();
    }
    if (zs->nr_conv_exts + 4U >= zs->cap_conv_exts) {
        uint32_t ncap = zs->cap_conv_exts * 2U;
        hds_ext_t *nx = realloc(zs->conv_exts, ncap * sizeof(hds_ext_t));
        if (!nx) abort();
        zs->conv_exts = nx;
        zs->cap_conv_exts = ncap;
    }

    hds_ext_t *tmp = malloc((zs->nr_conv_exts + 4U) * sizeof(hds_ext_t));
    if (!tmp) abort();
    uint32_t out_n = 0;
    uint64_t old_sec = zs->conv_dirty_sec512;
    bool placed = false;

    for (uint32_t i = 0; i < zs->nr_conv_exts; i++) {
        hds_ext_t e = zs->conv_exts[i];
        uint64_t es = e.lba512, ee = es + e.len512;
        if (ee <= ns) {
            tmp[out_n++] = e;
        } else if (es >= ne) {
            if (!placed) {
                tmp[out_n++] = (hds_ext_t){ .lba512 = ns, .len512 = (uint32_t)(ne - ns), .gen = gen };
                placed = true;
            }
            tmp[out_n++] = e;
        } else {
            if (es < ns) {
                tmp[out_n++] = (hds_ext_t){ .lba512 = es, .len512 = (uint32_t)(ns - es), .gen = e.gen };
            }
            if (!placed) {
                tmp[out_n++] = (hds_ext_t){ .lba512 = ns, .len512 = (uint32_t)(ne - ns), .gen = gen };
                placed = true;
            }
            if (ee > ne) {
                tmp[out_n++] = (hds_ext_t){ .lba512 = ne, .len512 = (uint32_t)(ee - ne), .gen = e.gen };
            }
        }
    }
    if (!placed) {
        tmp[out_n++] = (hds_ext_t){ .lba512 = ns, .len512 = (uint32_t)(ne - ns), .gen = gen };
    }

    uint32_t merged_n = 0;
    uint64_t new_sec = 0;
    for (uint32_t i = 0; i < out_n; i++) {
        if (merged_n > 0) {
            hds_ext_t *prev = &tmp[merged_n - 1U];
            if (prev->lba512 + prev->len512 == tmp[i].lba512 && prev->gen == tmp[i].gen) {
                prev->len512 += tmp[i].len512;
                new_sec += tmp[i].len512;
                continue;
            }
        }
        tmp[merged_n++] = tmp[i];
        new_sec += tmp[i].len512;
    }

    uint32_t prev_exts = zs->nr_conv_exts;
    memcpy(zs->conv_exts, tmp, merged_n * sizeof(hds_ext_t));
    zs->nr_conv_exts = merged_n;
    zs->conv_dirty_sec512 = new_sec;
    free(tmp);

    if (merged_n >= prev_exts) d->total_conv_extents += (merged_n - prev_exts);
    else d->total_conv_extents -= (prev_exts - merged_n);

    if (new_sec >= old_sec) d->dirty_sectors512 += (new_sec - old_sec);
    else d->dirty_sectors512 -= (old_sec - new_sec);
    record_dirty_peak(d);
    mark_zone_dirty_rr(d, z);
}

static void conv_insert_dirty_range(hds_disk_t *d, uint64_t lba512, uint32_t len512, uint64_t gen) {
    uint64_t cur = lba512;
    uint32_t rem = len512;
    while (rem > 0) {
        uint32_t z = (uint32_t)(cur / d->p.zone_sectors);
        uint64_t z_end = (uint64_t)(z + 1U) * d->p.zone_sectors;
        uint32_t chunk = (cur + rem > z_end) ? (uint32_t)(z_end - cur) : rem;
        conv_insert_dirty_single(d, z, cur, chunk, gen);
        cur += chunk;
        rem -= chunk;
    }
}

static void conv_retire_dirty_single(hds_disk_t *d, uint32_t z, uint64_t dlba,
                                     uint32_t dlen, uint64_t max_gen) {
    hds_zone_state_t *zs = &d->zones[z];
    if (zs->nr_conv_exts == 0 || dlen == 0) return;
    uint64_t ds = dlba, de = dlba + dlen;

    if (zs->nr_conv_exts + 4U >= zs->cap_conv_exts) {
        uint32_t ncap = zs->cap_conv_exts * 2U;
        hds_ext_t *nx = realloc(zs->conv_exts, ncap * sizeof(hds_ext_t));
        if (!nx) abort();
        zs->conv_exts = nx;
        zs->cap_conv_exts = ncap;
    }

    hds_ext_t *tmp = malloc((zs->nr_conv_exts + 4U) * sizeof(hds_ext_t));
    if (!tmp) abort();
    uint32_t out_n = 0;
    uint64_t old_sec = zs->conv_dirty_sec512;
    uint64_t new_sec = 0;

    for (uint32_t i = 0; i < zs->nr_conv_exts; i++) {
        hds_ext_t e = zs->conv_exts[i];
        uint64_t es = e.lba512, ee = es + e.len512;
        if (ee <= ds || es >= de || e.gen > max_gen) {
            tmp[out_n++] = e;
            new_sec += e.len512;
        } else {
            if (es < ds) {
                uint32_t l = (uint32_t)(ds - es);
                tmp[out_n++] = (hds_ext_t){ .lba512 = es, .len512 = l, .gen = e.gen };
                new_sec += l;
            }
            if (ee > de) {
                uint32_t l = (uint32_t)(ee - de);
                tmp[out_n++] = (hds_ext_t){ .lba512 = de, .len512 = l, .gen = e.gen };
                new_sec += l;
            }
        }
    }

    uint32_t prev_exts = zs->nr_conv_exts;
    memcpy(zs->conv_exts, tmp, out_n * sizeof(hds_ext_t));
    zs->nr_conv_exts = out_n;
    zs->conv_dirty_sec512 = new_sec;
    free(tmp);

    if (out_n >= prev_exts) d->total_conv_extents += (out_n - prev_exts);
    else d->total_conv_extents -= (prev_exts - out_n);

    if (old_sec >= new_sec) d->dirty_sectors512 -= (old_sec - new_sec);
    record_dirty_peak(d);
    if (zs->conv_dirty_sec512 == 0) {
        remove_zone_from_rr(d, z);
    }
}

static void conv_retire_dirty_range(hds_disk_t *d, uint64_t lba512, uint32_t len512, uint64_t max_gen) {
    uint64_t cur = lba512;
    uint32_t rem = len512;
    while (rem > 0) {
        uint32_t z = (uint32_t)(cur / d->p.zone_sectors);
        uint64_t z_end = (uint64_t)(z + 1U) * d->p.zone_sectors;
        uint32_t chunk = (cur + rem > z_end) ? (uint32_t)(z_end - cur) : rem;
        conv_retire_dirty_single(d, z, cur, chunk, max_gen);
        cur += chunk;
        rem -= chunk;
    }
}

static uint64_t conv_incremental_dirty_sectors(const hds_disk_t *d, uint64_t lba512, uint32_t len512) {
    uint64_t add = 0;
    uint64_t cur = lba512;
    uint32_t rem = len512;
    while (rem > 0) {
        uint32_t z = (uint32_t)(cur / d->p.zone_sectors);
        const hds_zone_state_t *zs = &d->zones[z];
        uint64_t z_end = zs->start_lba + zs->cap_lba;
        uint32_t chunk = (cur + rem > z_end) ? (uint32_t)(z_end - cur) : rem;
        uint64_t cs = cur, ce = cur + chunk;
        uint64_t overlap = 0;
        for (uint32_t i = 0; i < zs->nr_conv_exts; i++) {
            uint64_t es = zs->conv_exts[i].lba512;
            uint64_t ee = es + zs->conv_exts[i].len512;
            if (ee <= cs) continue;
            if (es >= ce) break;
            uint64_t os = (es > cs) ? es : cs;
            uint64_t oe = (ee < ce) ? ee : ce;
            if (oe > os) overlap += (oe - os);
        }
        add += (chunk > overlap) ? (chunk - overlap) : 0ULL;
        cur += chunk;
        rem -= chunk;
    }
    return add;
}

static bool conv_covers_read(const hds_zone_state_t *zs, uint64_t lba512, uint32_t len512) {
    uint64_t cur = lba512, end = lba512 + len512;
    for (uint32_t i = 0; i < zs->nr_conv_exts && cur < end; i++) {
        uint64_t es = zs->conv_exts[i].lba512;
        uint64_t ee = es + zs->conv_exts[i].len512;
        if (ee <= cur) continue;
        if (es > cur) return false;
        cur = ee;
    }
    return cur >= end;
}

static bool rcache_lookup(hds_disk_t *d, uint64_t lba512, uint32_t nr_sec512,
                          uint32_t flags, hds_ns_t now) {
    if (d->p.rcd || (flags & HDS_REQ_FUA)) return false;
    uint32_t z = (uint32_t)(lba512 / d->p.zone_sectors);
    uint32_t z_end = (uint32_t)((lba512 + nr_sec512 - 1U) / d->p.zone_sectors);
    if (z == z_end) {
        const hds_zone_state_t *zs = &d->zones[z];
        if (zs->type == HDS_ZT_CONV) {
            if (conv_covers_read(zs, lba512, nr_sec512)) return true;
        } else if (lba512 >= zs->wp_media && (lba512 + nr_sec512) <= zs->wp_cache) {
            return true;
        }
    }
    uint64_t end = lba512 + nr_sec512;
    if (d->ra.live && z == d->ra.zone_idx && lba512 >= d->ra.seg_start_lba) {
        charge_ra_busy_up_to(d, now);
        uint64_t f = ra_frontier_lba(&d->ra, now);
        if (now >= d->ra.limit_ns) {
            freeze_readahead(d, now);
        }
        if (end <= f) return true;
    }
    uint32_t nsegs = (d->p.read_cache_segs <= MAX_READ_SEGS) ? d->p.read_cache_segs : MAX_READ_SEGS;
    for (uint32_t i = 0; i < nsegs; i++) {
        if (d->rcache[i].valid &&
            d->rcache[i].start_lba512 <= lba512 &&
            (d->rcache[i].start_lba512 + d->rcache[i].len_sec512) >= end) {
            d->rcache[i].lru_tick = ++d->rcache_tick;
            return true;
        }
    }
    return false;
}

static void rcache_invalidate_range(hds_disk_t *d, uint64_t lba512, uint32_t nr_sec512) {
    uint64_t end = lba512 + nr_sec512;
    if (d->ra.live && d->ra.seg_start_lba < end && d->ra.limit_lba > lba512) {
        freeze_readahead(d, d->now_ns);
    }
    uint32_t nsegs = (d->p.read_cache_segs <= MAX_READ_SEGS) ? d->p.read_cache_segs : MAX_READ_SEGS;
    for (uint32_t i = 0; i < nsegs; i++) {
        if (!d->rcache[i].valid) continue;
        uint64_t cs = d->rcache[i].start_lba512;
        uint64_t ce = cs + d->rcache[i].len_sec512;
        if (cs < end && ce > lba512) {
            d->rcache[i].valid = false;
        }
    }
}

static void reclaim_lru_imp_open(hds_disk_t *d) {
    uint32_t victim = UINT32_MAX;
    uint64_t oldest = UINT64_MAX;
    for (uint32_t i = d->p.nr_pmr_zones; i < d->p.nr_zones; i++) {
        if (d->zones[i].cond == HDS_ZC_IMP_OPEN && d->zones[i].last_open_seq < oldest) {
            oldest = d->zones[i].last_open_seq;
            victim = i;
        }
    }
    if (victim != UINT32_MAX) {
        d->zones[victim].cond = (d->zones[victim].wp_reserved == d->zones[victim].start_lba)
                                ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
        d->nr_imp_open--;
    }
}

static hds_status_t ensure_zone_open_for_write(hds_disk_t *d, uint32_t z) {
    hds_zone_state_t *zs = &d->zones[z];
    if (zs->type == HDS_ZT_CONV) return HDS_OK;
    if (zs->cond == HDS_ZC_FULL) return HDS_ERR_ZONE_FULL;
    if (zs->cond == HDS_ZC_IMP_OPEN || zs->cond == HDS_ZC_EXP_OPEN) {
        zs->last_open_seq = ++d->open_seq_ctr;
        return HDS_OK;
    }
    if (d->nr_exp_open + d->nr_imp_open >= d->p.max_open_zones) {
        if (d->nr_imp_open == 0) {
            return HDS_ERR_ZONE_RESOURCES;
        }
        reclaim_lru_imp_open(d);
    }
    zs->cond = HDS_ZC_IMP_OPEN;
    zs->last_open_seq = ++d->open_seq_ctr;
    d->nr_imp_open++;
    assert(d->nr_exp_open + d->nr_imp_open <= d->p.max_open_zones);
    return HDS_OK;
}

static uint64_t earliest_flush_seq(const hds_disk_t *d) {
    uint64_t m = UINT64_MAX;
    for (uint32_t i = 0; i < HDS_MAX_FLUSH_WAITERS; i++) {
        if (d->flushes[i].active && d->flushes[i].arr_seq < m) {
            m = d->flushes[i].arr_seq;
        }
    }
    return m;
}

static bool has_older_active_slots(const hds_disk_t *d, uint64_t seq) {
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        if (d->slots[i].active && d->slots[i].seq < seq) return true;
    }
    return false;
}

static void arm_idle_timer(hds_disk_t *d, hds_ns_t now) {
    if (d->dirty_sectors512 > 0 && !d->cur_op.busy && !d->idle_event_queued) {
        hds_ns_t deadline = d->last_host_io_ns + us_to_ns(d->p.wce_idle_ms * 1000.0);
        if (deadline <= now) deadline = now + 50000ULL;
        d->idle_event_queued = true;
        heap_push(d, (hds_event_t){
            .t = deadline, .prio = 3, .kind = EV_IDLE_CHECK
        });
    }
}

static bool any_wce_waiter(const hds_disk_t *d) {
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        if (d->slots[i].active && d->slots[i].waiting_wce_space) return true;
    }
    return false;
}

static bool has_earlier_swr_write_in_zone(const hds_disk_t *d, uint32_t z,
                                          uint64_t rgen, uint64_t lba512, uint64_t seq) {
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        const hds_slot_t *o = &d->slots[i];
        if (!o->active || o->op != HDS_OP_WRITE || o->zone_idx != z) continue;
        if (o->zone_reset_gen != rgen) continue;
        if (o->seq < seq && o->lba512 < lba512 && !o->dispatched) return true;
    }
    return false;
}

static bool wce_can_admit_slot(const hds_disk_t *d, const hds_slot_t *s) {
    if (!s->payload_ready) return false;
    const hds_zone_state_t *zs = &d->zones[s->zone_idx];
    uint64_t inc;
    if (zs->type == HDS_ZT_CONV) {
        inc = conv_incremental_dirty_sectors(d, s->lba512, s->nr_sec512);
    } else {
        if (zs->reset_gen == s->zone_reset_gen && s->lba512 != zs->wp_cache) {
            return false;
        }
        inc = (uint64_t)s->nr_sec512;
    }
    if (d->dirty_sectors512 > 0 && d->dirty_sectors512 + inc > d->wce_cap_sec512) {
        return false;
    }
    if (zs->type == HDS_ZT_CONV && inc > 0 && d->total_conv_extents >= d->max_conv_extents) {
        return false;
    }
    return true;
}

static void dispatch_actuator(hds_disk_t *d, hds_ns_t now);
static void promote_waiting_host_commands(hds_disk_t *d, hds_ns_t now);
static void admit_wce_write_slot(hds_disk_t *d, uint32_t sidx, hds_ns_t now);

static void retire_stale_swr_slots_in_zone(hds_disk_t *d, uint32_t z, hds_ns_t now) {
    uint64_t cur_rgen = d->zones[z].reset_gen;
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        hds_slot_t *s = &d->slots[i];
        if (s->active && !s->dispatched && s->payload_ready &&
            s->op == HDS_OP_WRITE && s->zone_idx == z &&
            s->zone_reset_gen != cur_rgen) {
            s->dispatched = true;
            s->waiting_wce_space = false;
            heap_push(d, (hds_event_t){
                .t = now + us_to_ns(d->p.write_cmd_ovh_us), .prio = 1, .kind = EV_REQ_DONE,
                .canceled = s->host_canceled, .req_id = s->req_id, .slot_idx = i,
                .t_arr = s->t_arr, .op = s->op, .status = HDS_OK, .out_lba512 = s->out_lba512
            });
        }
    }
}

static void retry_wce_waiters(hds_disk_t *d, hds_ns_t ts) {
    for (;;) {
        int best_i = -1;
        uint64_t best_seq = UINT64_MAX;
        for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
            const hds_slot_t *s = &d->slots[i];
            if (s->active && s->in_ncq && s->waiting_wce_space &&
                s->payload_ready && s->seq < best_seq) {
                best_seq = s->seq;
                best_i = (int)i;
            }
        }
        if (best_i < 0 || !wce_can_admit_slot(d, &d->slots[best_i])) break;
        d->slots[best_i].waiting_wce_space = false;
        admit_wce_write_slot(d, (uint32_t)best_i, ts);
    }
}

static bool has_older_active_writes_in_zone_gen(const hds_disk_t *d, uint32_t z,
                                                uint64_t rgen, uint64_t seq) {
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        const hds_slot_t *s = &d->slots[i];
        if (s->active && s->op == HDS_OP_WRITE && s->zone_idx == z &&
            s->zone_reset_gen == rgen && s->seq < seq) {
            return true;
        }
    }
    return false;
}

static bool zone_has_other_pending_finish(const hds_disk_t *d, uint32_t skip_i,
                                          uint32_t z, uint64_t rgen) {
    for (uint32_t i = 0; i < HDS_MAX_FINISH_WAITERS; i++) {
        if (i == skip_i || !d->finishes[i].active) continue;
        const hds_finish_waiter_t *fw = &d->finishes[i];
        for (uint32_t k = 0; k < fw->nr_zones; k++) {
            if (fw->zones[k] == z && fw->rgens[k] == rgen) return true;
        }
    }
    return false;
}

static void check_and_fire_finishes(hds_disk_t *d, hds_ns_t now) {
    if (d->nr_finishes == 0) return;
    for (uint32_t i = 0; i < HDS_MAX_FINISH_WAITERS; i++) {
        if (!d->finishes[i].active) continue;
        hds_finish_waiter_t *fw = &d->finishes[i];
        bool blocked = false;
        for (uint32_t k = 0; k < fw->nr_zones; k++) {
            uint32_t z = fw->zones[k];
            uint64_t rgen = fw->rgens[k];
            const hds_zone_state_t *zs = &d->zones[z];
            if (zs->reset_gen != rgen) continue;
            if (d->cur_op.busy || zone_dirty_sec(zs) > 0 ||
                has_older_active_writes_in_zone_gen(d, z, rgen, fw->arr_seq)) {
                blocked = true;
                break;
            }
        }
        if (!blocked) {
            for (uint32_t k = 0; k < fw->nr_zones; k++) {
                uint32_t z = fw->zones[k];
                uint64_t rgen = fw->rgens[k];
                hds_zone_state_t *zs = &d->zones[z];
                if (zs->reset_gen == rgen) {
                    zs->explicit_finish_durable = true;
                    if (!zone_has_other_pending_finish(d, i, z, rgen)) {
                        zs->explicit_finish_pending = false;
                    }
                }
            }
            uint64_t req_id = fw->req_id;
            hds_ns_t lat = fw->lat_ns;
            free_finish_waiter(fw);
            d->nr_finishes--;
            d->tstats.zone_mgmt_ns += lat;
            heap_push(d, (hds_event_t){
                .t = now + lat, .prio = 1, .kind = EV_REQ_DONE,
                .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_OK
            });
        }
    }
}

static void check_and_fire_flushes(hds_disk_t *d, hds_ns_t now) {
    if (d->nr_flushes == 0 || d->cur_op.busy || d->dirty_sectors512 > 0) {
        return;
    }
    bool completed_any = false;
    for (uint32_t i = 0; i < HDS_MAX_FLUSH_WAITERS; i++) {
        if (!d->flushes[i].active) continue;
        if (!has_older_active_slots(d, d->flushes[i].arr_seq)) {
            uint64_t fid = d->flushes[i].req_id;
            hds_ns_t arr = d->flushes[i].arr_ns;
            bool had_dirty = d->flushes[i].had_dirty;
            d->flushes[i].active = false;
            d->nr_flushes--;
            completed_any = true;
            double fl_us = (d->p.head_profile && had_dirty && d->p.dirty_flush_ovh_us > 0.0)
                           ? d->p.dirty_flush_ovh_us : d->p.empty_flush_us;
            hds_ns_t done_t = now + us_to_ns(fl_us);
            heap_push(d, (hds_event_t){
                .t = done_t, .prio = 1, .kind = EV_FLUSH_DONE,
                .req_id = fid, .t_arr = arr, .status = HDS_OK
            });
        }
    }
    if (completed_any) {
        promote_waiting_host_commands(d, now);
        if (!d->cur_op.busy) dispatch_actuator(d, now);
    }
}

static void admit_wce_write_slot(hds_disk_t *d, uint32_t sidx, hds_ns_t now) {
    hds_slot_t *s = &d->slots[sidx];
    uint32_t z = s->zone_idx;
    hds_zone_state_t *zs = &d->zones[z];
    uint64_t gen = ++d->write_gen;

    rcache_invalidate_range(d, s->lba512, s->nr_sec512);

    if (zs->type == HDS_ZT_SWR && zs->reset_gen != s->zone_reset_gen) {
        s->dispatched = true;
        heap_push(d, (hds_event_t){
            .t = now + us_to_ns(d->p.write_cmd_ovh_us), .prio = 1, .kind = EV_REQ_DONE,
            .canceled = s->host_canceled, .req_id = s->req_id, .slot_idx = sidx,
            .t_arr = s->t_arr, .op = s->op, .status = HDS_OK, .out_lba512 = s->out_lba512
        });
        return;
    }

    bool trigger_pingpong_sync = false;
    bool switched_swr_zone = false;

    if (zs->type == HDS_ZT_CONV) {
        conv_insert_dirty_range(d, s->lba512, s->nr_sec512, gen);
    } else {
        uint64_t target_end = s->lba512 + s->nr_sec512;
        if (target_end > zs->wp_cache) {
            uint64_t delta = target_end - zs->wp_cache;
            zs->wp_cache = target_end;
            d->dirty_sectors512 += delta;
            record_dirty_peak(d);
            mark_zone_dirty_rr(d, z);
        }

        uint64_t bytes = (uint64_t)s->nr_sec512 * 512ULL;
        if (z == d->hist_zone[0] && s->lba512 == d->hist_end_lba[0]) {
            d->cur_stream_bytes += bytes;
            d->hist_end_lba[0] = target_end;
            if (d->cur_stream_bytes > (384ULL * 1024ULL)) {
                d->pingpong_streak = 0;
            }
        } else {
            switched_swr_zone = (d->hist_zone[0] != UINT32_MAX);
            if (z == d->hist_zone[1] && s->lba512 == d->hist_end_lba[1] &&
                d->cur_stream_bytes > 0 && d->cur_stream_bytes <= (384ULL * 1024ULL) &&
                d->prev_stream_bytes > 0 && d->prev_stream_bytes <= (384ULL * 1024ULL) &&
                d->ncq_count <= 2U) {
                d->pingpong_streak++;
                if (d->pingpong_streak >= 3U && d->rr_count <= 2U) {
                    trigger_pingpong_sync = true;
                    d->stats.pingpong_flushes++;
                }
            } else {
                d->pingpong_streak = 0;
            }
            d->prev_stream_bytes = d->cur_stream_bytes;
            d->hist_zone[1] = d->hist_zone[0];
            d->hist_end_lba[1] = d->hist_end_lba[0];
            d->hist_zone[0] = z;
            d->hist_end_lba[0] = target_end;
            d->cur_stream_bytes = bytes;
        }
    }

    d->stats.wce_writes_admitted++;

    if (d->dirty_sectors512 >= d->wce_hwm_sec512 ||
        d->total_conv_extents >= (d->max_conv_extents * 3U) / 4U) {
        d->wce_draining = true;
    }

    if (trigger_pingpong_sync) {
        s->svc = SVC_PINGPONG_SYNC;
        s->waiting_wce_space = false;
        if (!d->cur_op.busy) dispatch_actuator(d, now);
        return;
    }

    hds_ns_t dma_start = (now > d->link_in_free) ? now : d->link_in_free;
    hds_ns_t dma_ns = calc_xfer_ns(s->nr_sec512, d->p.link_write_mib_s);
    d->link_in_free = dma_start + dma_ns;
    d->tstats.link_ns += dma_ns;
    hds_ns_t ack_ns = d->link_in_free + us_to_ns(d->p.write_cmd_ovh_us);
    if (switched_swr_zone) {
        hds_ns_t pipe_st = (d->link_in_free > d->zbc_ctx_free) ? d->link_in_free : d->zbc_ctx_free;
        d->zbc_ctx_free = pipe_st + us_to_ns(85.0);
        hds_ns_t ctx_done = d->zbc_ctx_free + us_to_ns(390.0);
        if (ctx_done > ack_ns) ack_ns = ctx_done;
    }

    s->dispatched = true;
    heap_push(d, (hds_event_t){
        .t = ack_ns, .prio = 1, .kind = EV_REQ_DONE,
        .canceled = s->host_canceled, .req_id = s->req_id, .slot_idx = sidx,
        .t_arr = s->t_arr, .op = s->op, .status = HDS_OK, .out_lba512 = s->out_lba512
    });

    if (!d->cur_op.busy && (d->wce_draining || d->nr_flushes > 0 || d->nr_finishes > 0 || d->force_drain_all)) {
        dispatch_actuator(d, now);
    } else if (!d->cur_op.busy) {
        arm_idle_timer(d, now);
    }
}

static void dispatch_actuator(hds_disk_t *d, hds_ns_t now) {
    if (d->cur_op.busy) return;

    if (d->ra.live && now >= d->ra.limit_ns) {
        freeze_readahead(d, now);
    }

    int best_slot = -1;
    double best_score_ns = 1e30;
    bool best_rides_ra = false;

    bool force_starved = false;
    hds_ns_t starve_ns = us_to_ns(d->p.starve_cap_ms * 1000.0);
    uint32_t sync_wr_queued = 0;

    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        hds_slot_t *s = &d->slots[i];
        if (!s->active || !s->in_ncq || !s->payload_ready ||
            s->dispatched || s->waiting_wce_space) {
            continue;
        }
        if (s->op == HDS_OP_WRITE && d->zones[s->zone_idx].type == HDS_ZT_SWR &&
            d->zones[s->zone_idx].reset_gen != s->zone_reset_gen) {
            retire_stale_swr_slots_in_zone(d, s->zone_idx, now);
            continue;
        }
        if (s->op == HDS_OP_WRITE && s->svc == SVC_SYNC_MEDIA) sync_wr_queued++;
        if (now > s->t_arr && (now - s->t_arr) >= starve_ns) {
            force_starved = true;
        }
    }

    uint64_t cur_ra_f = d->ra.live ? ra_frontier_lba(&d->ra, now) : 0ULL;

    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        const hds_slot_t *s = &d->slots[i];
        if (!s->active || !s->in_ncq || !s->payload_ready ||
            s->dispatched || s->waiting_wce_space) {
            continue;
        }
        if (s->op != HDS_OP_READ && s->op != HDS_OP_WRITE) continue;
        if (force_starved && (now <= s->t_arr || (now - s->t_arr) < starve_ns)) continue;
        if (s->op == HDS_OP_WRITE && d->zones[s->zone_idx].type == HDS_ZT_SWR &&
            has_earlier_swr_write_in_zone(d, s->zone_idx, s->zone_reset_gen, s->lba512, s->seq)) {
            continue;
        }

        bool is_wr = (s->op == HDS_OP_WRITE);
        bool rides_ra = false;
        hds_ns_t st_ns;

        if (!is_wr && !(s->flags & HDS_REQ_FUA) && d->ra.live && now < d->ra.limit_ns &&
            s->zone_idx == d->ra.zone_idx && s->lba512 >= d->ra.seg_start_lba &&
            s->lba512 <= cur_ra_f) {
            rides_ra = true;
            st_ns = now;
        } else {
            uint32_t saved_cyl = d->cur_cyl;
            uint8_t saved_head = d->cur_head;
            if (d->ra.live && cur_ra_f > d->ra.seg_start_lba) {
                hds_pos_t fp = map_lba_pos(d, cur_ra_f - 1ULL);
                d->cur_cyl = fp.cyl;
                d->cur_head = fp.head;
            }
            hds_pos_t pos = map_lba_pos(d, s->lba512);
            hds_access_t acc = calc_access_components(d, now, &pos, is_wr,
                                                      is_wr && s->svc == SVC_SYNC_MEDIA);
            st_ns = acc.start_ns;
            d->cur_cyl = saved_cyl;
            d->cur_head = saved_head;
        }

        double wait_ns = (double)(st_ns - now);
        double age_ns = (now > s->t_arr) ? (double)(now - s->t_arr) : 0.0;
        double score = wait_ns - d->p.sptf_aging_alpha * age_ns;

        if (score < best_score_ns) {
            best_score_ns = score;
            best_slot = (int)i;
            best_rides_ra = rides_ra;
        }
    }

    /* 2. Evaluate Dirty Write-Back Cache Destage Candidate */
    bool allow_destage = false;
    double destage_bias_ns = 0.0;
    bool wce_wait = any_wce_waiter(d);
    if (d->dirty_sectors512 > 0) {
        if (d->nr_flushes > 0 || d->nr_finishes > 0 || d->force_drain_all || wce_wait || d->wce_draining) {
            allow_destage = !force_starved || best_slot < 0;
            destage_bias_ns = (d->nr_flushes > 0 || d->nr_finishes > 0 || d->force_drain_all ||
                               wce_wait || d->dirty_sectors512 >= d->wce_hwm_sec512)
                              ? -5.0e6 : 2.0e6;
        } else if (best_slot >= 0 && (d->dirty_sectors512 >= d->wce_lwm_sec512 ||
                                      d->total_conv_extents >= d->max_conv_extents / 3U)) {
            allow_destage = !force_starved;
            double p_bytes = (double)d->dirty_sectors512 / (double)d->wce_hwm_sec512;
            double p_exts = (double)d->total_conv_extents / (double)d->max_conv_extents;
            double p_max = (p_bytes > p_exts) ? p_bytes : p_exts;
            double frac = (p_max < 1.0) ? (1.0 - p_max) : 0.0;
            destage_bias_ns = frac * (d->p.destage_bias_max_ms * 1e6);
        } else if (best_slot < 0 && now >= d->last_host_io_ns &&
                   (now - d->last_host_io_ns) >= us_to_ns(d->p.wce_idle_ms * 1000.0)) {
            allow_destage = true;
            destage_bias_ns = 0.0;
        }
    }

    int best_destage_zone = -1;
    uint64_t destage_lba = 0;
    uint32_t destage_len = 0;
    uint64_t destage_wgen = 0;
    hds_access_t destage_acc = {0};
    hds_pos_t destage_pos = {0};
    double best_destage_score = 1e30;

    if (allow_destage && d->rr_count > 0) {
        while (d->rr_count > 0 && zone_dirty_sec(&d->zones[d->rr_dirty_zones[d->rr_head]]) == 0) {
            uint32_t fz = d->rr_dirty_zones[d->rr_head];
            d->zones[fz].in_rr_dirty = false;
            d->rr_head = (d->rr_head + 1U) % d->p.nr_zones;
            d->rr_count--;
        }

        uint32_t scan_lim = (d->rr_count < 6U) ? d->rr_count : 6U;
        uint32_t scanned = 0, idx = 0;
        while (idx < d->rr_count && scanned < scan_lim) {
            uint32_t z = d->rr_dirty_zones[(d->rr_head + idx) % d->p.nr_zones];
            idx++;
            hds_zone_state_t *zs = &d->zones[z];
            uint64_t dlba = 0;
            uint32_t dlen = 0;
            uint64_t dwgen = d->write_gen;
            hds_pos_t p_cand = {0};
            hds_access_t acc_cand = { .start_ns = HDS_NEVER };

            if (zs->type == HDS_ZT_SWR) {
                if (zs->wp_cache > zs->wp_media) {
                    dlba = zs->wp_media;
                    uint64_t avail = zs->wp_cache - zs->wp_media;
                    p_cand = map_lba_pos(d, dlba);
                    uint32_t max_trks = (d->rr_count <= 1U) ? 8U : 2U;
                    uint32_t cap_sec = (uint32_t)p_cand.spt4k * 8U * max_trks;
                    dlen = (avail > cap_sec) ? cap_sec : (uint32_t)avail;
                    if (!d->ra.live && dlba == d->wr_stream_next_lba && now <= d->wr_stream_valid_until) {
                        acc_cand = (hds_access_t){ .start_ns = now };
                    } else {
                        acc_cand = calc_access_components(d, now, &p_cand, true, false);
                    }
                }
            } else if (zs->nr_conv_exts > 0) {
                uint32_t step = (zs->nr_conv_exts > 16U) ? (zs->nr_conv_exts / 16U) : 1U;
                for (uint32_t ei = 0; ei < zs->nr_conv_exts; ei += step) {
                    uint64_t elba = zs->conv_exts[ei].lba512;
                    uint32_t elen = zs->conv_exts[ei].len512;
                    if (elen > 8192U) elen = 8192U;
                    hds_pos_t pe = map_lba_pos(d, elba);
                    hds_access_t ea;
                    if (!d->ra.live && elba == d->wr_stream_next_lba && now <= d->wr_stream_valid_until) {
                        ea = (hds_access_t){ .start_ns = now };
                    } else {
                        ea = calc_access_components(d, now, &pe, true, false);
                    }
                    if (ea.start_ns < acc_cand.start_ns) {
                        acc_cand = ea;
                        dlba = elba;
                        dlen = elen;
                        dwgen = d->write_gen;
                        p_cand = pe;
                    }
                }
            }
            if (dlen == 0) continue;
            scanned++;

            double sc = (double)(acc_cand.start_ns - now) + destage_bias_ns;
            if (d->rr_count >= 2U && z == d->last_destage_zone) {
                sc += 12.0e6;
            }
            if (sc < best_destage_score) {
                best_destage_score = sc;
                best_destage_zone = (int)z;
                destage_lba = dlba;
                destage_len = dlen;
                destage_wgen = dwgen;
                destage_acc = acc_cand;
                destage_pos = p_cand;
            }
        }
    }

    if (best_slot < 0 && best_destage_zone < 0) {
        check_and_fire_finishes(d, now);
        if (d->nr_flushes > 0 && d->dirty_sectors512 == 0) {
            check_and_fire_flushes(d, now);
        } else {
            arm_idle_timer(d, now);
        }
        return;
    }

    if (best_destage_zone >= 0 && (best_slot < 0 || best_destage_score <= best_score_ns)) {
        freeze_readahead(d, now);
        uint32_t z = (uint32_t)best_destage_zone;
        d->last_destage_zone = z;
        for (uint32_t k = 0; k < d->rr_count; k++) {
            uint32_t pos = (d->rr_head + k) % d->p.nr_zones;
            if (d->rr_dirty_zones[pos] == z) {
                for (uint32_t m = k; m + 1U < d->rr_count; m++) {
                    uint32_t p1 = (d->rr_head + m) % d->p.nr_zones;
                    uint32_t p2 = (d->rr_head + m + 1U) % d->p.nr_zones;
                    d->rr_dirty_zones[p1] = d->rr_dirty_zones[p2];
                }
                d->rr_dirty_zones[(d->rr_head + d->rr_count - 1U) % d->p.nr_zones] = z;
                break;
            }
        }

        if (destage_lba == d->wr_stream_next_lba && now <= d->wr_stream_valid_until) {
            destage_acc = (hds_access_t){ .start_ns = now };
        } else {
            destage_acc = calc_access_components(d, now, &destage_pos, true, false);
        }
        hds_ns_t xfer = calc_xfer_ns(destage_len, destage_pos.bw_write_mib_s);

        memset(&d->cur_op, 0, sizeof(d->cur_op));
        hds_ns_t cur_t = now;
        push_op_leg(d, &d->cur_op, &cur_t, destage_acc.seek_ns, BCOMP_DST_SEEK);
        push_op_leg(d, &d->cur_op, &cur_t, destage_acc.rot_ns, BCOMP_DST_ROT);
        push_op_leg(d, &d->cur_op, &cur_t, xfer, BCOMP_DST_XFER);
        hds_ns_t end_ns = cur_t;

        d->cur_op.busy = true;
        d->cur_op.is_destage = true;
        d->cur_op.is_write = true;
        d->cur_op.destage_zone = z;
        d->cur_op.destage_reset_gen = d->zones[z].reset_gen;
        d->cur_op.destage_max_wgen = destage_wgen;
        d->cur_op.destage_lba512 = destage_lba;
        d->cur_op.destage_len512 = destage_len;
        d->cur_op.end_pos = map_lba_pos(d, destage_lba + destage_len - 1U);
        d->wr_stream_next_lba = destage_lba + destage_len;
        d->wr_stream_valid_until = end_ns + us_to_ns(2500.0);
        d->stats.media_ops++;
        d->stats.destage_ops++;

        heap_push(d, (hds_event_t){ .t = end_ns, .prio = 0, .kind = EV_MEDIA_DONE });
        return;
    }

    /* 3. Build Foreground Media Pass starting from seed `best_slot` */
    hds_slot_t *seed = &d->slots[best_slot];
    bool is_wr = (seed->op == HDS_OP_WRITE);

    if (is_wr && seed->svc == SVC_SYNC_MEDIA && sync_wr_queued >= 4U) {
        freeze_readahead(d, now);
        bool any_small_gap = false;
        uint32_t batch_slots[HDS_MAX_NCQ_DEPTH];
        uint64_t total_batch_sec = 0;
        uint32_t nb = 0;
        for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE && nb < HDS_MAX_NCQ_DEPTH; i++) {
            hds_slot_t *cand = &d->slots[i];
            if (!cand->active || !cand->in_ncq || !cand->payload_ready ||
                cand->dispatched || cand->op != HDS_OP_WRITE || cand->svc != SVC_SYNC_MEDIA) {
                continue;
            }
            const hds_zone_state_t *czs = &d->zones[cand->zone_idx];
            if (czs->type == HDS_ZT_SWR) {
                if (czs->reset_gen != cand->zone_reset_gen) continue;
                if (has_earlier_swr_write_in_zone(d, cand->zone_idx, cand->zone_reset_gen,
                                                  cand->lba512, cand->seq)) {
                    continue;
                }
            }
            batch_slots[nb++] = i;
            uint64_t xsec = cand->nr_sec512;
            if (czs->type == HDS_ZT_SWR && czs->wp_media < cand->lba512) {
                xsec += (cand->lba512 - czs->wp_media);
            }
            total_batch_sec += xsec;
        }
        uint64_t journal_gap_sec = (uint64_t)d->p.sync_journal_gap_kib * 2ULL;
        bool has_nonzero_gap = false;
        for (uint32_t a = 0; a < nb; a++) {
            uint64_t ae = d->slots[batch_slots[a]].lba512 + d->slots[batch_slots[a]].nr_sec512;
            for (uint32_t b = 0; b < nb; b++) {
                if (a == b) continue;
                uint64_t bs = d->slots[batch_slots[b]].lba512;
                if (bs >= ae) {
                    uint64_t gap = bs - ae;
                    if (gap > 0) has_nonzero_gap = true;
                    if (gap > 0 && gap < journal_gap_sec) any_small_gap = true;
                }
            }
        }
        if (has_nonzero_gap && !any_small_gap && nb >= 8U) {
            memset(&d->cur_op, 0, sizeof(d->cur_op));
            hds_ns_t seek_j = us_to_ns(12500.0);
            hds_ns_t xfer_j = us_to_ns(140.0 * nb) + calc_xfer_ns(total_batch_sec, 180.0);
            hds_ns_t cur_t = now;
            push_op_leg(d, &d->cur_op, &cur_t, seek_j, BCOMP_SEEK);
            push_op_leg(d, &d->cur_op, &cur_t, xfer_j, BCOMP_WR);
            hds_ns_t batch_end = cur_t;

            d->cur_op.busy = true;
            d->cur_op.is_write = true;
            d->cur_op.is_journal_batch = true;
            d->cur_op.destage_max_wgen = d->write_gen;
            d->cur_op.nr_slots = nb;

            for (uint32_t k = 0; k < nb; k++) {
                uint32_t si = batch_slots[k];
                hds_slot_t *cs = &d->slots[si];
                cs->dispatched = true;
                d->cur_op.slots[k] = si;
                d->cur_op.slot_req_ids[k] = cs->req_id;
                d->cur_op.slot_done_ns[k] = batch_end;
                d->cur_op.batch_zones[k] = cs->zone_idx;
                d->cur_op.batch_s_lba[k] = cs->lba512;
                d->cur_op.batch_e_lba[k] = cs->lba512 + cs->nr_sec512;
                d->cur_op.batch_rgen[k] = cs->zone_reset_gen;
            }
            d->cur_op.end_pos = map_lba_pos(d, seed->lba512);
            d->stats.media_ops++;
            heap_push(d, (hds_event_t){ .t = batch_end, .prio = 0, .kind = EV_MEDIA_DONE });
            return;
        }
    }

    uint64_t run_s = seed->lba512;
    uint64_t run_e = seed->lba512 + seed->nr_sec512;
    uint32_t chosen[HDS_MAX_NCQ_DEPTH];
    uint64_t chosen_ids[HDS_MAX_NCQ_DEPTH];
    hds_ns_t chosen_done[HDS_MAX_NCQ_DEPTH];
    uint32_t n_chosen = 0;

    seed->dispatched = true;
    chosen[n_chosen] = (uint32_t)best_slot;
    chosen_ids[n_chosen] = seed->req_id;
    n_chosen++;

    bool grew = true;
    while (grew && n_chosen < HDS_MAX_NCQ_DEPTH) {
        grew = false;
        for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE && n_chosen < HDS_MAX_NCQ_DEPTH; i++) {
            hds_slot_t *c = &d->slots[i];
            if (!c->active || !c->in_ncq || !c->payload_ready ||
                c->dispatched || c->waiting_wce_space) {
                continue;
            }
            /* Strictly match operation, zone, service class, AND reset generation! */
            if (c->op != seed->op || c->zone_idx != seed->zone_idx ||
                c->svc != seed->svc || c->zone_reset_gen != seed->zone_reset_gen) {
                continue;
            }
            uint64_t cs = c->lba512, ce = cs + c->nr_sec512;
            if (cs <= run_e && ce >= run_s) {
                if (cs < run_s) run_s = cs;
                if (ce > run_e) run_e = ce;
                c->dispatched = true;
                chosen[n_chosen] = i;
                chosen_ids[n_chosen] = c->req_id;
                n_chosen++;
                grew = true;
                if (is_wr) d->stats.combined_writes++;
                else d->stats.combined_reads++;
            }
        }
    }

    if (is_wr && d->zones[seed->zone_idx].type == HDS_ZT_SWR) {
        hds_zone_state_t *zs = &d->zones[seed->zone_idx];
        if (zs->reset_gen == seed->zone_reset_gen && zs->wp_media < run_s) {
            run_s = zs->wp_media;
        }
    }

    hds_active_op_t next_op;
    memset(&next_op, 0, sizeof(next_op));
    hds_ns_t leg_cursor = now;

    uint32_t pp_prev_z = UINT32_MAX;
    uint64_t pp_prev_target = 0;
    uint64_t pp_prev_rgen = 0;
    uint32_t from_cyl = d->cur_cyl;
    uint8_t from_head = d->cur_head;

    if (is_wr && seed->svc == SVC_PINGPONG_SYNC) {
        freeze_readahead(d, now);
        from_cyl = d->cur_cyl;
        from_head = d->cur_head;
        if (d->hist_zone[1] < d->p.nr_zones && d->hist_zone[1] != seed->zone_idx) {
            hds_zone_state_t *zprev = &d->zones[d->hist_zone[1]];
            if (zprev->type == HDS_ZT_SWR && zprev->wp_cache > zprev->wp_media) {
                pp_prev_z = d->hist_zone[1];
                pp_prev_target = zprev->wp_cache;
                pp_prev_rgen = zprev->reset_gen;
                hds_pos_t p_prev_s = map_lba_pos(d, zprev->wp_media);
                hds_access_t prev_acc = calc_access_components_from(d, from_cyl, from_head,
                                                                    leg_cursor, &p_prev_s, true, false);
                hds_ns_t prev_xf = calc_xfer_ns(pp_prev_target - zprev->wp_media, p_prev_s.bw_write_mib_s);
                push_op_leg(d, &next_op, &leg_cursor, prev_acc.seek_ns, BCOMP_DST_SEEK);
                push_op_leg(d, &next_op, &leg_cursor, prev_acc.rot_ns, BCOMP_DST_ROT);
                push_op_leg(d, &next_op, &leg_cursor, prev_xf, BCOMP_DST_XFER);
                hds_pos_t p_prev_e = map_lba_pos(d, pp_prev_target - 1ULL);
                from_cyl = p_prev_e.cyl;
                from_head = p_prev_e.head;
            }
        }
    }

    hds_pos_t start_pos = map_lba_pos(d, run_s);
    double bw = is_wr ? start_pos.bw_write_mib_s : start_pos.bw_read_mib_s;
    uint64_t seg_start_for_ra = run_s;

    if (!is_wr && best_rides_ra && d->ra.live && now < d->ra.limit_ns &&
        seed->zone_idx == d->ra.zone_idx && run_s >= d->ra.seg_start_lba && run_s <= cur_ra_f) {
        charge_ra_busy_up_to(d, now);
        seg_start_for_ra = d->ra.seg_start_lba;
        d->stats.stream_ride_reads++;
        uint64_t rem_sec = (run_e > cur_ra_f) ? (run_e - cur_ra_f) : 0ULL;
        hds_ns_t rem_xfer = (rem_sec > 0) ? calc_xfer_ns(rem_sec, d->ra.bw_mib_s) : 1000ULL;
        if (rem_xfer == 0) rem_xfer = 1000ULL;
        d->ra.live = false;
        push_op_leg(d, &next_op, &leg_cursor, rem_xfer, BCOMP_RD);
    } else {
        if (!(is_wr && seed->svc == SVC_PINGPONG_SYNC)) {
            freeze_readahead(d, now);
            from_cyl = d->cur_cyl;
            from_head = d->cur_head;
        }
        hds_access_t acc = calc_access_components_from(d, from_cyl, from_head, leg_cursor,
                                                       &start_pos, is_wr,
                                                       is_wr && seed->svc == SVC_SYNC_MEDIA);
        hds_ns_t xfer = calc_xfer_ns(run_e - run_s, bw);
        push_op_leg(d, &next_op, &leg_cursor, acc.rearm_ns, BCOMP_REARM);
        push_op_leg(d, &next_op, &leg_cursor, acc.seek_ns, BCOMP_SEEK);
        push_op_leg(d, &next_op, &leg_cursor, acc.rot_ns, BCOMP_ROT);
        push_op_leg(d, &next_op, &leg_cursor, xfer, is_wr ? BCOMP_WR : BCOMP_RD);
    }

    hds_ns_t first_run_end = leg_cursor;
    for (uint32_t k = 0; k < n_chosen; k++) {
        chosen_done[k] = first_run_end;
    }

    uint64_t bridge_max_sec = (uint64_t)d->p.read_bridge_gap_kib * 2ULL;
    hds_ns_t add_bridge_total = 0;
    if (!is_wr && bridge_max_sec > 0) {
        for (;;) {
            int next_i = -1;
            uint64_t best_gap = UINT64_MAX;
            hds_pos_t cur_end_pos = map_lba_pos(d, run_e - 1ULL);
            for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
                hds_slot_t *c = &d->slots[i];
                if (!c->active || !c->in_ncq || c->dispatched || c->op != HDS_OP_READ) continue;
                if (c->zone_idx != seed->zone_idx || c->lba512 < run_e) continue;
                uint64_t gap = c->lba512 - run_e;
                if (gap <= bridge_max_sec && gap < best_gap) {
                    hds_pos_t np = map_lba_pos(d, c->lba512);
                    if (np.cyl == cur_end_pos.cyl && np.head == cur_end_pos.head) {
                        best_gap = gap;
                        next_i = (int)i;
                    }
                }
            }
            if (next_i < 0 || n_chosen >= HDS_MAX_NCQ_DEPTH) break;
            hds_slot_t *nc = &d->slots[next_i];
            uint64_t next_end = nc->lba512 + nc->nr_sec512;
            hds_ns_t add_xfer = calc_xfer_ns(next_end - run_e, bw);
            add_bridge_total += add_xfer;
            run_e = next_end;
            nc->dispatched = true;
            chosen[n_chosen] = (uint32_t)next_i;
            chosen_ids[n_chosen] = nc->req_id;
            chosen_done[n_chosen] = first_run_end + add_bridge_total;
            n_chosen++;
            d->stats.bridged_reads++;
        }
    }
    if (add_bridge_total > 0) {
        push_op_leg(d, &next_op, &leg_cursor, add_bridge_total, BCOMP_RD);
    }
    hds_ns_t pass_end = leg_cursor;

    d->cur_op = next_op;
    d->cur_op.busy = true;
    d->cur_op.is_destage = false;
    d->cur_op.is_write = is_wr;
    d->cur_op.is_pingpong = (is_wr && seed->svc == SVC_PINGPONG_SYNC);
    d->cur_op.pingpong_prev_zone = pp_prev_z;
    d->cur_op.pingpong_prev_target_lba = pp_prev_target;
    d->cur_op.pingpong_prev_rgen = pp_prev_rgen;
    d->cur_op.destage_max_wgen = d->write_gen;
    d->cur_op.nr_slots = n_chosen;
    for (uint32_t k = 0; k < n_chosen; k++) {
        d->cur_op.slots[k] = chosen[k];
        d->cur_op.slot_req_ids[k] = chosen_ids[k];
        d->cur_op.slot_done_ns[k] = chosen_done[k];
    }
    d->cur_op.run_s = (is_wr ? run_s : seg_start_for_ra);
    d->cur_op.run_e = run_e;
    d->cur_op.run_zone = seed->zone_idx;
    d->cur_op.run_reset_gen = seed->zone_reset_gen;
    d->cur_op.end_pos = map_lba_pos(d, run_e - 1U);
    d->cur_op.sets_wr_rearm = (is_wr && seed->svc == SVC_SYNC_MEDIA);
    d->wr_stream_valid_until = 0;
    d->stats.media_ops++;

    for (uint32_t k = 0; k < n_chosen; k++) {
        if (chosen_done[k] < pass_end) {
            hds_slot_t *s = &d->slots[chosen[k]];
            uint32_t tail_sec = (s->nr_sec512 < 8U) ? s->nr_sec512 : 8U;
            hds_ns_t link_st = (chosen_done[k] > d->link_out_free) ? chosen_done[k] : d->link_out_free;
            hds_ns_t dma = calc_xfer_ns(tail_sec, d->p.link_read_mib_s);
            d->link_out_free = link_st + dma;
            d->tstats.link_ns += dma;
            heap_push(d, (hds_event_t){
                .t = d->link_out_free + us_to_ns(4.0),
                .prio = 1, .kind = EV_REQ_DONE,
                .canceled = s->host_canceled, .req_id = chosen_ids[k], .slot_idx = chosen[k],
                .t_arr = s->t_arr, .op = s->op,
                .status = HDS_OK, .out_lba512 = s->out_lba512
            });
            d->cur_op.slot_done_ns[k] = HDS_NEVER;
        }
    }

    heap_push(d, (hds_event_t){ .t = pass_end, .prio = 0, .kind = EV_MEDIA_DONE });
}

static void handle_newly_ncq_slot(hds_disk_t *d, uint32_t slot_i, hds_ns_t now) {
    hds_slot_t *s = &d->slots[slot_i];
    if (s->op == HDS_OP_READ) {
        hds_read_span_t sp[4];
        uint32_t nsp = hds_read_spans(d, s->lba512, s->nr_sec512, sp, 4);
        if (nsp == 1U && !sp[0].valid_media) {
            s->dispatched = true;
            d->stats.unwritten_fast_reads++;
            heap_push(d, (hds_event_t){
                .t = now + us_to_ns(d->p.unwritten_read_us), .prio = 1,
                .kind = EV_REQ_DONE, .canceled = s->host_canceled,
                .req_id = s->req_id, .slot_idx = slot_i,
                .t_arr = s->t_arr, .op = s->op, .status = HDS_OK, .out_lba512 = s->out_lba512
            });
            return;
        }
        if (rcache_lookup(d, s->lba512, s->nr_sec512, s->flags, now)) {
            s->dispatched = true;
            d->stats.read_cache_hits++;
            hds_ns_t st = (now > d->link_out_free) ? now : d->link_out_free;
            hds_ns_t xfer = calc_xfer_ns(s->nr_sec512, d->p.link_read_mib_s);
            d->link_out_free = st + xfer;
            d->tstats.link_ns += xfer;
            heap_push(d, (hds_event_t){
                .t = d->link_out_free + us_to_ns(d->p.read_cmd_ovh_us), .prio = 1,
                .kind = EV_REQ_DONE, .canceled = s->host_canceled,
                .req_id = s->req_id, .slot_idx = slot_i,
                .t_arr = s->t_arr, .op = s->op, .status = HDS_OK, .out_lba512 = s->out_lba512
            });
            return;
        }
    } else if (s->op == HDS_OP_WRITE) {
        if (!s->payload_ready) {
            return;
        }
        /* Stale pre-reset SWR write (cached OR sync): retire cleanly without touching new generation! */
        if (d->zones[s->zone_idx].type == HDS_ZT_SWR &&
            d->zones[s->zone_idx].reset_gen != s->zone_reset_gen) {
            s->dispatched = true;
            heap_push(d, (hds_event_t){
                .t = now + us_to_ns(d->p.write_cmd_ovh_us), .prio = 1, .kind = EV_REQ_DONE,
                .canceled = s->host_canceled, .req_id = s->req_id, .slot_idx = slot_i,
                .t_arr = s->t_arr, .op = s->op, .status = HDS_OK, .out_lba512 = s->out_lba512
            });
            return;
        }
        if (s->svc == SVC_WCE_CACHED) {
            if (!any_wce_waiter(d) && wce_can_admit_slot(d, s)) {
                admit_wce_write_slot(d, slot_i, now);
            } else {
                s->waiting_wce_space = true;
                d->wce_draining = true;
                if (!d->cur_op.busy) dispatch_actuator(d, now);
            }
            return;
        } else {
            rcache_invalidate_range(d, s->lba512, s->nr_sec512);
        }
    }
}

static void promote_waiting_host_commands(hds_disk_t *d, hds_ns_t now) {
    uint64_t fence_seq = earliest_flush_seq(d);

    while (d->ncq_count < d->p.ncq_depth) {
        int oldest_i = -1;
        uint64_t oldest_seq = UINT64_MAX;
        for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
            if (d->slots[i].active && !d->slots[i].in_ncq &&
                d->slots[i].seq < fence_seq && d->slots[i].seq < oldest_seq) {
                oldest_seq = d->slots[i].seq;
                oldest_i = (int)i;
            }
        }
        if (oldest_i < 0) break;

        d->slots[oldest_i].in_ncq = true;
        d->ncq_count++;
        handle_newly_ncq_slot(d, (uint32_t)oldest_i, now);
    }
}

static void retire_swr_sync_range(hds_disk_t *d, uint32_t z, uint64_t target_end, uint64_t exp_rgen) {
    hds_zone_state_t *zs = &d->zones[z];
    if (zs->type != HDS_ZT_SWR || zs->reset_gen != exp_rgen) return;
    uint64_t old_dirty = zone_dirty_sec(zs);
    if (target_end > zs->wp_cache) zs->wp_cache = target_end;
    if (target_end > zs->wp_media) zs->wp_media = target_end;
    uint64_t new_dirty = zone_dirty_sec(zs);
    if (old_dirty > new_dirty) {
        uint64_t retired = old_dirty - new_dirty;
        if (d->dirty_sectors512 >= retired) d->dirty_sectors512 -= retired;
        else d->dirty_sectors512 = 0;
    }
    if (new_dirty == 0) remove_zone_from_rr(d, z);
}

static void complete_destage_op(hds_disk_t *d, hds_ns_t ts) {
    uint32_t z = d->cur_op.destage_zone;
    uint32_t len = d->cur_op.destage_len512;
    hds_zone_state_t *zs = &d->zones[z];

    if (zs->type == HDS_ZT_SWR) {
        if (zs->reset_gen == d->cur_op.destage_reset_gen && zs->wp_cache > zs->wp_media) {
            uint64_t avail = zs->wp_cache - zs->wp_media;
            uint64_t actual = (len < avail) ? len : avail;
            zs->wp_media += actual;
            if (d->dirty_sectors512 >= actual) d->dirty_sectors512 -= actual;
            else d->dirty_sectors512 = 0;
            record_dirty_peak(d);
            if (zs->wp_cache == zs->wp_media) {
                remove_zone_from_rr(d, z);
            }
        }
    } else {
        conv_retire_dirty_single(d, z, d->cur_op.destage_lba512, len, d->cur_op.destage_max_wgen);
    }

    retry_wce_waiters(d, ts);
}

static void advance_internal(hds_disk_t *d, hds_ns_t now);

hds_disk_t *hds_create(const hds_params_t *p, hds_done_cb cb, void *cb_ctx) {
    if (!p || p->nr_zones == 0 || p->zone_sectors != HDS_ZONE_SECTORS_DEFAULT ||
        p->ncq_depth == 0 || p->ncq_depth > HDS_MAX_NCQ_DEPTH ||
        p->nr_pmr_zones > p->nr_zones ||
        p->link_read_mib_s <= 0.0 || p->link_write_mib_s <= 0.0) {
        return NULL;
    }

    hds_disk_t *d = calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->p = *p;
    d->cb = cb;
    d->cb_ctx = cb_ctx;

    d->heap_cap = INIT_HEAP_CAP;
    d->heap = calloc(d->heap_cap, sizeof(hds_event_t));
    d->zones = calloc(d->p.nr_zones, sizeof(hds_zone_state_t));
    d->rr_dirty_zones = calloc(d->p.nr_zones, sizeof(uint32_t));
    if (!d->heap || !d->zones || !d->rr_dirty_zones ||
        build_reference_geometry(d) < 0 || build_zone_mapping(d) < 0) {
        hds_destroy(d);
        return NULL;
    }

    for (uint32_t z = 0; z < d->p.nr_zones; z++) {
        uint64_t st = (uint64_t)z * d->p.zone_sectors;
        bool is_conv = (z < d->p.nr_pmr_zones);
        d->zones[z].start_lba = st;
        d->zones[z].cap_lba = d->p.zone_sectors;
        d->zones[z].wp_reserved = st;
        d->zones[z].wp_cache = st;
        d->zones[z].wp_media = st;
        d->zones[z].valid_end = st;
        d->zones[z].pre_finish_wp = st;
        d->zones[z].type = is_conv ? HDS_ZT_CONV : HDS_ZT_SWR;
        d->zones[z].cond = is_conv ? HDS_ZC_NOT_WP : HDS_ZC_EMPTY;
    }

    d->max_conv_extents = 256U;
    d->wce_cap_sec512 = (uint64_t)(d->p.wce_cap_mib * 2048.0);
    d->wce_hwm_sec512 = (uint64_t)(d->p.wce_hwm_mib * 2048.0);
    d->wce_lwm_sec512 = (uint64_t)(d->p.wce_lwm_mib * 2048.0);
    d->last_destage_zone = UINT32_MAX;
    d->hist_zone[0] = UINT32_MAX;
    d->hist_zone[1] = UINT32_MAX;
    return d;
}

void hds_destroy(hds_disk_t *d) {
    if (!d) return;
    for (uint32_t i = 0; i < HDS_MAX_FINISH_WAITERS; i++) {
        if (d->finishes[i].active) free_finish_waiter(&d->finishes[i]);
    }
    if (d->zones) {
        for (uint32_t z = 0; z < d->p.nr_zones; z++) {
            free(d->zones[z].conv_exts);
            free(d->zones[z].comm_exts);
        }
        free(d->zones);
    }
    free(d->rr_dirty_zones);
    free(d->phys_zone);
    free(d->ref_geom);
    free(d->heap);
    free(d->cb_q);
    free(d);
}

void hds_reset_controller(hds_disk_t *d, hds_ns_t now) {
    d->in_transition = true;
    advance_internal(d, now);
    d->in_transition = false;
    freeze_readahead(d, d->now_ns);

    /* Refund both media_busy_ns AND exact sub-phase component counters for unelapsed cur_op! */
    if (d->cur_op.busy) {
        for (uint32_t i = 0; i < d->cur_op.nr_legs; i++) {
            const hds_busy_leg_t *l = &d->cur_op.legs[i];
            if (l->e > d->now_ns) {
                hds_ns_t cut = (l->s > d->now_ns) ? l->s : d->now_ns;
                hds_ns_t rem = l->e - cut;
                sub_comp_ns(&d->tstats, l->comp, rem);
                if (d->tstats.media_busy_ns >= rem) d->tstats.media_busy_ns -= rem;
                else d->tstats.media_busy_ns = 0;
            }
        }
    }
    if (d->busy_cursor_ns > d->now_ns) {
        d->busy_cursor_ns = d->now_ns;
    }

    for (uint32_t i = 0; i < HDS_MAX_FINISH_WAITERS; i++) {
        if (d->finishes[i].active) {
            for (uint32_t k = 0; k < d->finishes[i].nr_zones; k++) {
                uint32_t z = d->finishes[i].zones[k];
                hds_zone_state_t *zs = &d->zones[z];
                if (zs->reset_gen == d->finishes[i].rgens[k] && !zs->explicit_finish_durable) {
                    uint64_t rwp = d->finishes[i].prev_wps[k];
                    if (zs->pre_finish_wp < rwp) rwp = zs->pre_finish_wp;
                    zs->wp_reserved = rwp;
                }
            }
            free_finish_waiter(&d->finishes[i]);
        }
    }
    d->nr_finishes = 0;

    for (uint32_t z = d->p.nr_pmr_zones; z < d->p.nr_zones; z++) {
        hds_zone_state_t *zs = &d->zones[z];
        zs->explicit_finish_pending = false;
        if (!zs->explicit_finish_durable && zs->wp_reserved > zs->wp_cache) {
            zs->wp_reserved = zs->wp_cache;
            swr_truncate_committed_above(zs, zs->wp_cache);
        }
        if (!zs->explicit_finish_durable && zs->cond == HDS_ZC_FULL &&
            zs->wp_reserved < zs->start_lba + zs->cap_lba) {
            zs->cond = (zs->wp_reserved == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
        } else if (zs->cond == HDS_ZC_IMP_OPEN || zs->cond == HDS_ZC_EXP_OPEN) {
            zs->cond = (zs->wp_reserved == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
        }
    }
    d->nr_imp_open = 0;
    d->nr_exp_open = 0;

    memset(d->slots, 0, sizeof(d->slots));
    memset(d->flushes, 0, sizeof(d->flushes));
    d->nr_flushes = 0;
    d->ncq_count = 0;
    memset(&d->cur_op, 0, sizeof(d->cur_op));
    d->heap_sz = 0;
    d->cb_q_head = 0;
    d->cb_q_tail = 0;
    d->idle_event_queued = false;
    d->wr_stream_valid_until = 0;
    d->wr_rearm_until = 0;
    d->zbc_ctx_free = d->now_ns;
    d->link_in_free = d->now_ns;
    d->link_out_free = d->now_ns;
    d->last_host_io_ns = d->now_ns;
    arm_idle_timer(d, d->now_ns);
}

void hds_set_wce(hds_disk_t *d, bool wce, hds_ns_t now) {
    d->in_transition = true;
    advance_internal(d, now);
    bool was_wce = d->p.wce;
    d->p.wce = wce;
    if (was_wce && !wce && d->dirty_sectors512 > 0) {
        d->force_drain_all = true;
        if (!d->cur_op.busy) {
            dispatch_actuator(d, d->now_ns);
        }
    }
    d->in_transition = false;
    hds_drain_cbs(d);
}

bool hds_get_wce(const hds_disk_t *d) { return d->p.wce; }
void hds_set_rcd(hds_disk_t *d, bool rcd) { d->p.rcd = rcd; }
bool hds_get_rcd(const hds_disk_t *d) { return d->p.rcd; }
bool hds_get_urswrz(const hds_disk_t *d) { return d->p.urswrz; }

static void advance_internal(hds_disk_t *d, hds_ns_t now) {
    if (now < d->now_ns) now = d->now_ns;
    while (d->heap_sz > 0 && d->heap[0].t <= now) {
        hds_event_t ev = heap_pop(d);
        hds_ns_t ts = ev.t;
        if (ts > d->now_ns) d->now_ns = ts;

        if (ev.kind == EV_REQ_DONE) {
            bool suppress_cb = ev.canceled;
            if (ev.slot_idx != UINT32_MAX && ev.slot_idx < HDS_MAX_HOST_QUEUE) {
                hds_slot_t *s = &d->slots[ev.slot_idx];
                if (!s->active || s->req_id != ev.req_id) continue;
                if (s->host_canceled) suppress_cb = true;
                if (s->in_ncq) d->ncq_count--;
                s->active = false;
                if (!suppress_cb) {
                    record_cmd_lat(d, ev.op, ev.t_arr, ts);
                }
                promote_waiting_host_commands(d, ts);
                retry_wce_waiters(d, ts);
                if (!d->cur_op.busy) dispatch_actuator(d, ts);
                check_and_fire_finishes(d, ts);
                check_and_fire_flushes(d, ts);
            }
            if (!suppress_cb) {
                enqueue_cb(d, ev.req_id, ev.status, ts, ev.out_lba512);
            }
        } else if (ev.kind == EV_FLUSH_DONE) {
            if (!ev.canceled) {
                if (ts >= ev.t_arr) d->tstats.flush_wait_ns += (ts - ev.t_arr);
                enqueue_cb(d, ev.req_id, ev.status, ts, 0ULL);
            }
        } else if (ev.kind == EV_MEDIA_DONE) {
            if (!d->cur_op.busy) continue;
            d->cur_cyl = d->cur_op.end_pos.cyl;
            d->cur_head = d->cur_op.end_pos.head;
            if (d->cur_op.sets_wr_rearm) {
                d->wr_rearm_until = ts + us_to_ns(d->p.sync_wr_rearm_us);
            }

            if (d->cur_op.is_destage) {
                d->cur_op.busy = false;
                complete_destage_op(d, ts);
            } else {
                hds_active_op_t op_snap = d->cur_op;
                d->cur_op.busy = false;

                if (op_snap.is_write) {
                    if (op_snap.is_journal_batch) {
                        for (uint32_t k = 0; k < op_snap.nr_slots; k++) {
                            uint32_t bz = op_snap.batch_zones[k];
                            if (d->zones[bz].type == HDS_ZT_SWR) {
                                retire_swr_sync_range(d, bz, op_snap.batch_e_lba[k], op_snap.batch_rgen[k]);
                            } else {
                                conv_retire_dirty_range(d, op_snap.batch_s_lba[k],
                                                        (uint32_t)(op_snap.batch_e_lba[k] - op_snap.batch_s_lba[k]),
                                                        op_snap.destage_max_wgen);
                            }
                        }
                    } else {
                        if (op_snap.is_pingpong && op_snap.pingpong_prev_zone < d->p.nr_zones) {
                            retire_swr_sync_range(d, op_snap.pingpong_prev_zone,
                                                  op_snap.pingpong_prev_target_lba,
                                                  op_snap.pingpong_prev_rgen);
                        }
                        if (d->zones[op_snap.run_zone].type == HDS_ZT_SWR) {
                            retire_swr_sync_range(d, op_snap.run_zone,
                                                  op_snap.run_e, op_snap.run_reset_gen);
                        } else {
                            conv_retire_dirty_range(d, op_snap.run_s,
                                                    (uint32_t)(op_snap.run_e - op_snap.run_s),
                                                    op_snap.destage_max_wgen);
                        }
                    }
                    record_dirty_peak(d);
                    retry_wce_waiters(d, ts);
                } else {
                    start_or_extend_readahead(d, op_snap.run_zone, op_snap.run_s,
                                              op_snap.run_e, ts, op_snap.end_pos.bw_read_mib_s);
                }

                for (uint32_t k = 0; k < op_snap.nr_slots; k++) {
                    if (op_snap.slot_done_ns[k] == HDS_NEVER) continue;
                    hds_slot_t *s = &d->slots[op_snap.slots[k]];
                    if (!s->active || s->req_id != op_snap.slot_req_ids[k]) continue;
                    hds_ns_t base_t = (op_snap.slot_done_ns[k] > ts) ? op_snap.slot_done_ns[k] : ts;
                    hds_ns_t link_st = (base_t > d->link_out_free) ? base_t : d->link_out_free;
                    uint32_t tail_sec = (s->nr_sec512 < 8U) ? s->nr_sec512 : 8U;
                    hds_ns_t dma = op_snap.is_write ? us_to_ns(4.0) : calc_xfer_ns(tail_sec, d->p.link_read_mib_s);
                    if (op_snap.nr_slots > 1U) dma = us_to_ns(0.3);
                    d->link_out_free = link_st + dma;
                    d->tstats.link_ns += dma;
                    heap_push(d, (hds_event_t){
                        .t = d->link_out_free + us_to_ns(4.0),
                        .prio = 1, .kind = EV_REQ_DONE,
                        .canceled = s->host_canceled,
                        .req_id = s->req_id, .slot_idx = op_snap.slots[k],
                        .t_arr = s->t_arr, .op = s->op,
                        .status = HDS_OK, .out_lba512 = s->out_lba512
                    });
                }
            }

            dispatch_actuator(d, ts);
            check_and_fire_finishes(d, ts);
            check_and_fire_flushes(d, ts);
        } else if (ev.kind == EV_IDLE_CHECK) {
            d->idle_event_queued = false;
            if (!d->cur_op.busy && d->dirty_sectors512 > 0) {
                if (ts >= d->last_host_io_ns &&
                    (ts - d->last_host_io_ns) >= us_to_ns(d->p.wce_idle_ms * 1000.0)) {
                    dispatch_actuator(d, ts);
                } else {
                    arm_idle_timer(d, ts);
                }
            }
        }
    }
    if (now > d->now_ns) d->now_ns = now;
}

void hds_advance(hds_disk_t *d, hds_ns_t now) {
    d->in_transition = true;
    advance_internal(d, now);
    d->in_transition = false;
    hds_drain_cbs(d);
}

hds_status_t hds_submit_ex(hds_disk_t *d, hds_ns_t now, uint64_t req_id, hds_opc_t op,
                           uint64_t lba512, uint32_t nr_sectors512, uint32_t flags) {
    d->in_transition = true;
    advance_internal(d, now);
    hds_ns_t ts = d->now_ns;
    d->last_host_io_ns = ts;

    uint64_t total_sec = (uint64_t)d->p.nr_zones * d->p.zone_sectors;

    if (op == HDS_OP_ZONE_REPORT) {
        d->tstats.zone_cmds++;
        hds_ns_t lat = us_to_ns(120.0);
        d->tstats.zone_mgmt_ns += lat;
        heap_push(d, (hds_event_t){
            .t = ts + lat, .prio = 1, .kind = EV_REQ_DONE,
            .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_OK
        });
        d->in_transition = false;
        return HDS_OK;
    }

    if (op == HDS_OP_FLUSH) {
        int fw_i = -1;
        for (uint32_t i = 0; i < HDS_MAX_FLUSH_WAITERS; i++) {
            if (!d->flushes[i].active) { fw_i = (int)i; break; }
        }
        if (fw_i < 0) {
            d->in_transition = false;
            return HDS_ERR_QUEUE_FULL;
        }
        d->tstats.flush_cmds++;
        uint64_t fseq = ++d->seq_ctr;
        if (d->dirty_sectors512 == 0 && !d->cur_op.busy && !has_older_active_slots(d, fseq)) {
            hds_ns_t lat = us_to_ns(d->p.empty_flush_us);
            heap_push(d, (hds_event_t){
                .t = ts + lat, .prio = 1, .kind = EV_FLUSH_DONE,
                .req_id = req_id, .t_arr = ts, .status = HDS_OK
            });
        } else {
            bool dirty_now = (d->dirty_sectors512 > 0) ||
                             (d->cur_op.busy && (d->cur_op.is_write || d->cur_op.is_destage));
            if (!dirty_now) {
                for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
                    if (d->slots[i].active && d->slots[i].seq < fseq &&
                        d->slots[i].op == HDS_OP_WRITE) {
                        dirty_now = true;
                        break;
                    }
                }
            }
            d->flushes[fw_i] = (hds_flush_waiter_t){
                .active = true, .had_dirty = dirty_now,
                .req_id = req_id, .arr_seq = fseq, .arr_ns = ts
            };
            d->nr_flushes++;
            if (!d->cur_op.busy) dispatch_actuator(d, ts);
        }
        d->in_transition = false;
        return HDS_OK;
    }

    if (op == HDS_OP_ZONE_RESET_ALL || (op == HDS_OP_ZONE_RESET && (flags & HDS_REQ_ALL))) {
        d->tstats.zone_cmds++;
        for (uint32_t z = d->p.nr_pmr_zones; z < d->p.nr_zones; z++) {
            hds_zone_state_t *zs = &d->zones[z];
            uint64_t zd = zone_dirty_sec(zs);
            if (d->dirty_sectors512 >= zd) d->dirty_sectors512 -= zd;
            else d->dirty_sectors512 = 0;
            zs->wp_reserved = zs->start_lba;
            zs->wp_cache = zs->start_lba;
            zs->wp_media = zs->start_lba;
            zs->valid_end = zs->start_lba;
            zs->pre_finish_wp = zs->start_lba;
            swr_clear_committed_exts(zs);
            zs->cond = HDS_ZC_EMPTY;
            zs->explicit_finish_pending = false;
            zs->explicit_finish_durable = false;
            zs->reset_gen++;
            rcache_invalidate_range(d, zs->start_lba, (uint32_t)zs->cap_lba);
            retire_stale_swr_slots_in_zone(d, z, ts);
        }
        d->nr_exp_open = 0;
        d->nr_imp_open = 0;
        d->hist_zone[0] = UINT32_MAX;
        d->hist_zone[1] = UINT32_MAX;
        d->cur_stream_bytes = 0;
        d->prev_stream_bytes = 0;
        d->pingpong_streak = 0;
        d->rr_head = 0;
        d->rr_count = 0;
        for (uint32_t z = 0; z < d->p.nr_zones; z++) {
            d->zones[z].in_rr_dirty = false;
            if (zone_dirty_sec(&d->zones[z]) > 0) mark_zone_dirty_rr(d, z);
        }
        record_dirty_peak(d);
        retry_wce_waiters(d, ts);
        hds_ns_t lat = us_to_ns(d->p.z_reset_all_us);
        d->tstats.zone_mgmt_ns += lat;
        heap_push(d, (hds_event_t){
            .t = ts + lat, .prio = 1, .kind = EV_REQ_DONE,
            .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_OK
        });
        check_and_fire_finishes(d, ts);
        check_and_fire_flushes(d, ts);
        d->in_transition = false;
        return HDS_OK;
    }

    if (op == HDS_OP_ZONE_OPEN || op == HDS_OP_ZONE_CLOSE ||
        op == HDS_OP_ZONE_FINISH || op == HDS_OP_ZONE_RESET) {
        d->tstats.zone_cmds++;
        if (flags & HDS_REQ_ALL) {
            hds_status_t st = HDS_OK;
            double lat_us = 1500.0;
            if (op == HDS_OP_ZONE_CLOSE) {
                for (uint32_t z = d->p.nr_pmr_zones; z < d->p.nr_zones; z++) {
                    hds_zone_state_t *zs = &d->zones[z];
                    if (zs->cond == HDS_ZC_IMP_OPEN || zs->cond == HDS_ZC_EXP_OPEN) {
                        zs->cond = (zs->wp_reserved == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
                    }
                }
                d->nr_imp_open = 0;
                d->nr_exp_open = 0;
                lat_us = d->p.z_close_us;
            } else if (op == HDS_OP_ZONE_FINISH) {
                int fwi = -1;
                for (uint32_t i = 0; i < HDS_MAX_FINISH_WAITERS; i++) {
                    if (!d->finishes[i].active) { fwi = (int)i; break; }
                }
                if (fwi < 0) {
                    d->tstats.zone_cmds--;
                    d->in_transition = false;
                    return HDS_ERR_QUEUE_FULL;
                }
                uint64_t fseq = ++d->seq_ctr;
                uint32_t max_t = d->p.nr_zones - d->p.nr_pmr_zones;
                uint32_t *f_zones = max_t ? calloc(max_t, sizeof(uint32_t)) : NULL;
                uint64_t *f_rgens = max_t ? calloc(max_t, sizeof(uint64_t)) : NULL;
                uint64_t *f_pwps  = max_t ? calloc(max_t, sizeof(uint64_t)) : NULL;
                uint32_t n_pend = 0;
                for (uint32_t z = d->p.nr_pmr_zones; z < d->p.nr_zones; z++) {
                    hds_zone_state_t *zs = &d->zones[z];
                    if (zs->cond == HDS_ZC_IMP_OPEN || zs->cond == HDS_ZC_EXP_OPEN || zs->cond == HDS_ZC_CLOSED) {
                        uint64_t prev_wp = zs->wp_reserved;
                        if (zs->cond == HDS_ZC_IMP_OPEN) d->nr_imp_open--;
                        else if (zs->cond == HDS_ZC_EXP_OPEN) d->nr_exp_open--;
                        zs->pre_finish_wp = prev_wp;
                        zs->wp_reserved = zs->start_lba + zs->cap_lba;
                        zs->cond = HDS_ZC_FULL;
                        if (zone_dirty_sec(zs) > 0 ||
                            has_older_active_writes_in_zone_gen(d, z, zs->reset_gen, fseq) ||
                            d->cur_op.busy) {
                            zs->explicit_finish_pending = true;
                            f_zones[n_pend] = z;
                            f_rgens[n_pend] = zs->reset_gen;
                            f_pwps[n_pend] = prev_wp;
                            n_pend++;
                        } else {
                            zs->explicit_finish_durable = true;
                        }
                    }
                }
                lat_us = d->p.z_finish_us * 2.0;
                if (n_pend > 0) {
                    d->finishes[fwi] = (hds_finish_waiter_t){
                        .active = true, .req_id = req_id, .arr_seq = fseq,
                        .arr_ns = ts, .lat_ns = us_to_ns(lat_us),
                        .nr_zones = n_pend, .zones = f_zones, .rgens = f_rgens, .prev_wps = f_pwps
                    };
                    d->nr_finishes++;
                    d->wce_draining = true;
                    d->force_drain_all = true;
                    if (!d->cur_op.busy) dispatch_actuator(d, ts);
                    check_and_fire_finishes(d, ts);
                    check_and_fire_flushes(d, ts);
                    d->in_transition = false;
                    return HDS_OK;
                }
                free(f_zones);
                free(f_rgens);
                free(f_pwps);
            } else if (op == HDS_OP_ZONE_OPEN) {
                uint8_t *was_closed = calloc(d->p.nr_zones, 1U);
                if (!was_closed) abort();
                uint32_t need_closed = 0;
                for (uint32_t z = d->p.nr_pmr_zones; z < d->p.nr_zones; z++) {
                    if (d->zones[z].cond == HDS_ZC_CLOSED) {
                        was_closed[z] = 1U;
                        need_closed++;
                    }
                }
                if (d->nr_exp_open + need_closed > d->p.max_open_zones) {
                    st = HDS_ERR_ZONE_RESOURCES;
                    lat_us = 120.0;
                } else {
                    while (d->nr_exp_open + d->nr_imp_open + need_closed > d->p.max_open_zones &&
                           d->nr_imp_open > 0) {
                        reclaim_lru_imp_open(d);
                    }
                    for (uint32_t z = d->p.nr_pmr_zones; z < d->p.nr_zones; z++) {
                        if (was_closed[z]) {
                            d->zones[z].cond = HDS_ZC_EXP_OPEN;
                            d->nr_exp_open++;
                        }
                    }
                    assert(d->nr_exp_open + d->nr_imp_open <= d->p.max_open_zones);
                    lat_us = d->p.z_open_us;
                }
                free(was_closed);
            }
            hds_ns_t tot = us_to_ns(lat_us);
            d->tstats.zone_mgmt_ns += tot;
            heap_push(d, (hds_event_t){
                .t = ts + tot, .prio = 1, .kind = EV_REQ_DONE,
                .req_id = req_id, .slot_idx = UINT32_MAX, .status = st
            });
            check_and_fire_flushes(d, ts);
            d->in_transition = false;
            return st;
        }

        if (lba512 >= total_sec) {
            heap_push(d, (hds_event_t){
                .t = ts + us_to_ns(50.0), .prio = 1, .kind = EV_REQ_DONE,
                .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_LBA_RANGE
            });
            d->in_transition = false;
            return HDS_ERR_LBA_RANGE;
        }
        if ((lba512 % d->p.zone_sectors) != 0) {
            heap_push(d, (hds_event_t){
                .t = ts + us_to_ns(50.0), .prio = 1, .kind = EV_REQ_DONE,
                .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_INVALID_FIELD
            });
            d->in_transition = false;
            return HDS_ERR_INVALID_FIELD;
        }

        uint32_t z = (uint32_t)(lba512 / d->p.zone_sectors);
        hds_zone_state_t *zs = &d->zones[z];
        if (zs->type == HDS_ZT_CONV) {
            heap_push(d, (hds_event_t){
                .t = ts + us_to_ns(50.0), .prio = 1, .kind = EV_REQ_DONE,
                .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_INVALID_FIELD
            });
            d->in_transition = false;
            return HDS_ERR_INVALID_FIELD;
        }

        hds_status_t st = HDS_OK;
        double lat_us = 500.0;
        if (op == HDS_OP_ZONE_OPEN) {
            lat_us = d->p.z_open_us;
            if (zs->cond == HDS_ZC_FULL) {
                st = HDS_OK;
                lat_us = 80.0;
            } else if (zs->cond != HDS_ZC_EXP_OPEN) {
                if (zs->cond == HDS_ZC_IMP_OPEN) {
                    d->nr_imp_open--;
                    zs->cond = HDS_ZC_EXP_OPEN;
                    d->nr_exp_open++;
                } else if (d->nr_exp_open >= d->p.max_open_zones) {
                    st = HDS_ERR_ZONE_RESOURCES;
                    lat_us = 120.0;
                } else {
                    if (d->nr_exp_open + d->nr_imp_open >= d->p.max_open_zones && d->nr_imp_open > 0) {
                        reclaim_lru_imp_open(d);
                    }
                    zs->cond = HDS_ZC_EXP_OPEN;
                    d->nr_exp_open++;
                }
                assert(d->nr_exp_open + d->nr_imp_open <= d->p.max_open_zones);
            }
        } else if (op == HDS_OP_ZONE_CLOSE) {
            lat_us = d->p.z_close_us;
            if (zs->cond == HDS_ZC_IMP_OPEN) {
                d->nr_imp_open--;
                zs->cond = (zs->wp_reserved == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
            } else if (zs->cond == HDS_ZC_EXP_OPEN) {
                d->nr_exp_open--;
                zs->cond = (zs->wp_reserved == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
            }
        } else if (op == HDS_OP_ZONE_FINISH) {
            lat_us = d->p.z_finish_us;
            int fwi = -1;
            for (uint32_t i = 0; i < HDS_MAX_FINISH_WAITERS; i++) {
                if (!d->finishes[i].active) { fwi = (int)i; break; }
            }
            if (fwi < 0) {
                d->tstats.zone_cmds--;
                d->in_transition = false;
                return HDS_ERR_QUEUE_FULL;
            }
            uint64_t fseq = ++d->seq_ctr;
            uint64_t prev_wp = zs->explicit_finish_pending ? zs->pre_finish_wp : zs->wp_reserved;
            if (zs->cond != HDS_ZC_FULL) {
                if (zs->cond == HDS_ZC_IMP_OPEN) d->nr_imp_open--;
                else if (zs->cond == HDS_ZC_EXP_OPEN) d->nr_exp_open--;
                zs->pre_finish_wp = prev_wp;
                zs->wp_reserved = zs->start_lba + zs->cap_lba;
                zs->cond = HDS_ZC_FULL;
            } else if (!zs->explicit_finish_pending && !zs->explicit_finish_durable) {
                zs->pre_finish_wp = prev_wp;
            }
            if (!zs->explicit_finish_durable &&
                (zone_dirty_sec(zs) > 0 ||
                 has_older_active_writes_in_zone_gen(d, z, zs->reset_gen, fseq) ||
                 d->cur_op.busy)) {
                zs->explicit_finish_pending = true;
                uint32_t *fz = calloc(1, sizeof(uint32_t));
                uint64_t *fr = calloc(1, sizeof(uint64_t));
                uint64_t *fp = calloc(1, sizeof(uint64_t));
                *fz = z;
                *fr = zs->reset_gen;
                *fp = prev_wp;
                d->finishes[fwi] = (hds_finish_waiter_t){
                    .active = true, .req_id = req_id, .arr_seq = fseq,
                    .arr_ns = ts, .lat_ns = us_to_ns(lat_us),
                    .nr_zones = 1U, .zones = fz, .rgens = fr, .prev_wps = fp
                };
                d->nr_finishes++;
                d->wce_draining = true;
                d->force_drain_all = true;
                if (!d->cur_op.busy) dispatch_actuator(d, ts);
                check_and_fire_finishes(d, ts);
                check_and_fire_flushes(d, ts);
                d->in_transition = false;
                return HDS_OK;
            }
            zs->explicit_finish_durable = true;
            zs->explicit_finish_pending = false;
        } else if (op == HDS_OP_ZONE_RESET) {
            lat_us = d->p.z_reset_us;
            if (zs->cond == HDS_ZC_IMP_OPEN) d->nr_imp_open--;
            else if (zs->cond == HDS_ZC_EXP_OPEN) d->nr_exp_open--;
            uint64_t zd = zone_dirty_sec(zs);
            if (zd > 0) {
                if (d->dirty_sectors512 >= zd) d->dirty_sectors512 -= zd;
                else d->dirty_sectors512 = 0;
                remove_zone_from_rr(d, z);
                record_dirty_peak(d);
            }
            zs->wp_reserved = zs->start_lba;
            zs->wp_cache = zs->start_lba;
            zs->wp_media = zs->start_lba;
            zs->valid_end = zs->start_lba;
            zs->pre_finish_wp = zs->start_lba;
            swr_clear_committed_exts(zs);
            zs->cond = HDS_ZC_EMPTY;
            zs->explicit_finish_pending = false;
            zs->explicit_finish_durable = false;
            zs->reset_gen++;
            rcache_invalidate_range(d, zs->start_lba, (uint32_t)zs->cap_lba);
            retire_stale_swr_slots_in_zone(d, z, ts);
            retry_wce_waiters(d, ts);
            check_and_fire_finishes(d, ts);
        }
        hds_ns_t tot = us_to_ns(lat_us);
        d->tstats.zone_mgmt_ns += tot;
        heap_push(d, (hds_event_t){
            .t = ts + tot, .prio = 1, .kind = EV_REQ_DONE,
            .req_id = req_id, .slot_idx = UINT32_MAX, .status = st
        });
        check_and_fire_flushes(d, ts);
        d->in_transition = false;
        return st;
    }

    if (nr_sectors512 == 0) {
        if (lba512 >= total_sec) {
            heap_push(d, (hds_event_t){
                .t = ts + us_to_ns(50.0), .prio = 1, .kind = EV_REQ_DONE,
                .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_LBA_RANGE
            });
            d->in_transition = false;
            return HDS_ERR_LBA_RANGE;
        }
        heap_push(d, (hds_event_t){
            .t = ts + us_to_ns(40.0), .prio = 1, .kind = EV_REQ_DONE,
            .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_OK
        });
        d->in_transition = false;
        return HDS_OK;
    }

    if (nr_sectors512 > HDS_MAX_XFER_SECTORS) {
        heap_push(d, (hds_event_t){
            .t = ts + us_to_ns(50.0), .prio = 1, .kind = EV_REQ_DONE,
            .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_INVALID_FIELD
        });
        d->in_transition = false;
        return HDS_ERR_INVALID_FIELD;
    }

    if (lba512 >= total_sec || nr_sectors512 > total_sec - lba512) {
        heap_push(d, (hds_event_t){
            .t = ts + us_to_ns(50.0), .prio = 1, .kind = EV_REQ_DONE,
            .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_LBA_RANGE
        });
        d->in_transition = false;
        return HDS_ERR_LBA_RANGE;
    }

    int free_i = -1;
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        if (!d->slots[i].active) { free_i = (int)i; break; }
    }
    if (free_i < 0) {
        d->in_transition = false;
        return HDS_ERR_QUEUE_FULL;
    }

    uint32_t z_start = (uint32_t)(lba512 / d->p.zone_sectors);
    uint32_t z_end = (uint32_t)((lba512 + nr_sectors512 - 1U) / d->p.zone_sectors);
    hds_zone_state_t *zs = &d->zones[z_start];
    uint64_t out_lba = lba512;
    hds_svc_t svc = SVC_NONE;
    bool defer_payload = (op == HDS_OP_WRITE) && ((flags & HDS_REQ_DEFER_PAYLOAD) != 0);

    if (op == HDS_OP_WRITE) {
        if (z_start != z_end && (zs->type == HDS_ZT_SWR || d->zones[z_end].type == HDS_ZT_SWR)) {
            heap_push(d, (hds_event_t){
                .t = ts + us_to_ns(60.0), .prio = 1, .kind = EV_REQ_DONE,
                .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_WRITE_BOUNDARY
            });
            d->in_transition = false;
            return HDS_ERR_WRITE_BOUNDARY;
        }
        if (zs->type == HDS_ZT_SWR) {
            if (zs->cond == HDS_ZC_FULL) {
                heap_push(d, (hds_event_t){
                    .t = ts + us_to_ns(60.0), .prio = 1, .kind = EV_REQ_DONE,
                    .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_ZONE_FULL
                });
                d->in_transition = false;
                return HDS_ERR_ZONE_FULL;
            }
            if ((lba512 & 7ULL) != 0 || (nr_sectors512 & 7ULL) != 0) {
                heap_push(d, (hds_event_t){
                    .t = ts + us_to_ns(60.0), .prio = 1, .kind = EV_REQ_DONE,
                    .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_UNALIGNED_WP
                });
                d->in_transition = false;
                return HDS_ERR_UNALIGNED_WP;
            }
            if (flags & HDS_REQ_ZAPPEND) {
                lba512 = zs->wp_reserved;
                out_lba = lba512;
            }
            if (lba512 != zs->wp_reserved) {
                heap_push(d, (hds_event_t){
                    .t = ts + us_to_ns(60.0), .prio = 1, .kind = EV_REQ_DONE,
                    .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_UNALIGNED_WP
                });
                d->in_transition = false;
                return HDS_ERR_UNALIGNED_WP;
            }
            if (zs->wp_reserved + nr_sectors512 > zs->start_lba + zs->cap_lba) {
                heap_push(d, (hds_event_t){
                    .t = ts + us_to_ns(60.0), .prio = 1, .kind = EV_REQ_DONE,
                    .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_WRITE_BOUNDARY
                });
                d->in_transition = false;
                return HDS_ERR_WRITE_BOUNDARY;
            }
            hds_status_t open_rc = ensure_zone_open_for_write(d, z_start);
            if (open_rc != HDS_OK) {
                heap_push(d, (hds_event_t){
                    .t = ts + us_to_ns(80.0), .prio = 1, .kind = EV_REQ_DONE,
                    .req_id = req_id, .slot_idx = UINT32_MAX, .status = open_rc
                });
                d->in_transition = false;
                return open_rc;
            }
            zs->wp_reserved += nr_sectors512;
            if (!defer_payload) {
                swr_record_committed_range(zs, lba512, nr_sectors512);
            }
            if (zs->wp_reserved == zs->start_lba + zs->cap_lba) {
                if (zs->cond == HDS_ZC_IMP_OPEN) d->nr_imp_open--;
                else if (zs->cond == HDS_ZC_EXP_OPEN) d->nr_exp_open--;
                zs->cond = HDS_ZC_FULL;
            }
        }
        bool fua = (flags & HDS_REQ_FUA) != 0;
        svc = (d->p.wce && !fua) ? SVC_WCE_CACHED : SVC_SYNC_MEDIA;
        d->tstats.wr_cmds++;
        d->tstats.wr_sectors += nr_sectors512;
    } else if (op == HDS_OP_READ) {
        if (!d->p.urswrz) {
            for (uint32_t z = z_start; z <= z_end; z++) {
                if (d->zones[z].type == HDS_ZT_SWR) {
                    if (z_start != z_end) {
                        heap_push(d, (hds_event_t){
                            .t = ts + us_to_ns(60.0), .prio = 1, .kind = EV_REQ_DONE,
                            .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_READ_BOUNDARY
                        });
                        d->in_transition = false;
                        return HDS_ERR_READ_BOUNDARY;
                    }
                    if (lba512 + nr_sectors512 > d->zones[z].valid_end) {
                        heap_push(d, (hds_event_t){
                            .t = ts + us_to_ns(60.0), .prio = 1, .kind = EV_REQ_DONE,
                            .req_id = req_id, .slot_idx = UINT32_MAX, .status = HDS_ERR_READ_UNWRITTEN
                        });
                        d->in_transition = false;
                        return HDS_ERR_READ_UNWRITTEN;
                    }
                }
            }
        }
        d->tstats.rd_cmds++;
        d->tstats.rd_sectors += nr_sectors512;
    }

    d->slots[free_i] = (hds_slot_t){
        .active = true,
        .in_ncq = false,
        .payload_ready = !defer_payload,
        .dispatched = false,
        .waiting_wce_space = false,
        .host_canceled = false,
        .svc = svc,
        .req_id = req_id,
        .seq = ++d->seq_ctr,
        .zone_reset_gen = zs->reset_gen,
        .t_arr = ts,
        .op = op,
        .lba512 = lba512,
        .nr_sec512 = nr_sectors512,
        .flags = flags,
        .zone_idx = z_start,
        .out_lba512 = out_lba,
    };

    promote_waiting_host_commands(d, ts);
    if (!d->cur_op.busy) {
        dispatch_actuator(d, ts);
    }
    d->in_transition = false;
    return HDS_OK;
}

void hds_commit_write_payload(hds_disk_t *d, uint64_t lba512, uint32_t nr_sectors512,
                              uint64_t req_id) {
    (void)lba512;
    (void)nr_sectors512;
    d->in_transition = true;
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        hds_slot_t *s = &d->slots[i];
        if (s->active && s->req_id == req_id && s->op == HDS_OP_WRITE) {
            if (!s->payload_ready) {
                s->payload_ready = true;
                uint32_t z = s->zone_idx;
                if (d->zones[z].type == HDS_ZT_SWR && d->zones[z].reset_gen == s->zone_reset_gen) {
                    swr_record_committed_range(&d->zones[z], s->lba512, s->nr_sec512);
                }
                if (s->in_ncq && !s->dispatched) {
                    handle_newly_ncq_slot(d, i, d->now_ns);
                    retry_wce_waiters(d, d->now_ns);
                    if (!d->cur_op.busy) dispatch_actuator(d, d->now_ns);
                }
            }
            break;
        }
    }
    d->in_transition = false;
}

static void abort_uncommitted_slot_internal(hds_disk_t *d, uint32_t slot_i) {
    hds_slot_t *s = &d->slots[slot_i];
    if (s->op != HDS_OP_WRITE || s->payload_ready) return;
    uint32_t z = s->zone_idx;
    hds_zone_state_t *zs = &d->zones[z];
    if (zs->type != HDS_ZT_SWR || zs->reset_gen != s->zone_reset_gen) return;

    /* Truncate any out-of-order committed extents above the aborted write! */
    swr_truncate_committed_above(zs, s->lba512);

    if (!zs->explicit_finish_durable && !zs->explicit_finish_pending) {
        if (s->lba512 < zs->wp_reserved) {
            zs->wp_reserved = s->lba512;
            if (zs->cond == HDS_ZC_FULL && zs->wp_reserved < zs->start_lba + zs->cap_lba) {
                if (d->nr_exp_open + d->nr_imp_open < d->p.max_open_zones) {
                    zs->cond = HDS_ZC_IMP_OPEN;
                    d->nr_imp_open++;
                } else {
                    zs->cond = (zs->wp_reserved == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
                }
            }
        }
    } else {
        if (s->lba512 < zs->pre_finish_wp) {
            zs->pre_finish_wp = s->lba512;
        }
        for (uint32_t fi = 0; fi < HDS_MAX_FINISH_WAITERS; fi++) {
            if (!d->finishes[fi].active) continue;
            hds_finish_waiter_t *fw = &d->finishes[fi];
            for (uint32_t fk = 0; fk < fw->nr_zones; fk++) {
                if (fw->zones[fk] == z && fw->rgens[fk] == zs->reset_gen &&
                    s->lba512 < fw->prev_wps[fk]) {
                    fw->prev_wps[fk] = s->lba512;
                }
            }
        }
    }

    /* Terminate any younger pipelined writes in this zone & generation above s->lba512! */
    for (uint32_t k = 0; k < HDS_MAX_HOST_QUEUE; k++) {
        if (k == slot_i) continue;
        hds_slot_t *o = &d->slots[k];
        if (o->active && o->op == HDS_OP_WRITE && o->zone_idx == z &&
            o->zone_reset_gen == zs->reset_gen && o->seq > s->seq && o->lba512 > s->lba512) {
            if (o->in_ncq) d->ncq_count--;
            bool was_canc = o->host_canceled;
            uint64_t oid = o->req_id;
            o->active = false;
            heap_push(d, (hds_event_t){
                .t = d->now_ns + us_to_ns(40.0), .prio = 1, .kind = EV_REQ_DONE,
                .canceled = was_canc, .req_id = oid, .slot_idx = UINT32_MAX,
                .status = HDS_ERR_UNALIGNED_WP
            });
        }
    }
}

void hds_abort_uncommitted_write(hds_disk_t *d, uint64_t req_id, hds_ns_t now) {
    d->in_transition = true;
    advance_internal(d, now);
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        hds_slot_t *s = &d->slots[i];
        if (s->active && s->req_id == req_id && s->op == HDS_OP_WRITE && !s->payload_ready) {
            abort_uncommitted_slot_internal(d, i);
            if (s->in_ncq) d->ncq_count--;
            s->active = false;
            for (uint32_t k = 0; k < d->heap_sz; k++) {
                if (d->heap[k].kind == EV_REQ_DONE && d->heap[k].req_id == req_id) {
                    d->heap[k].canceled = true;
                }
            }
            promote_waiting_host_commands(d, d->now_ns);
            retry_wce_waiters(d, d->now_ns);
            if (!d->cur_op.busy) dispatch_actuator(d, d->now_ns);
            check_and_fire_finishes(d, d->now_ns);
            check_and_fire_flushes(d, d->now_ns);
            break;
        }
    }
    d->in_transition = false;
    hds_drain_cbs(d);
}

uint64_t hds_zone_reset_gen_at(const hds_disk_t *d, uint64_t lba512) {
    uint32_t z = (uint32_t)(lba512 / d->p.zone_sectors);
    if (z >= d->p.nr_zones) return 0ULL;
    return d->zones[z].reset_gen;
}

void hds_query_zone_durable(const hds_disk_t *d, uint32_t z,
                            uint64_t *out_wp_media, uint64_t *out_valid_end,
                            bool *out_explicit_finish_durable, uint64_t *out_reset_gen) {
    if (!d || z >= d->p.nr_zones) return;
    const hds_zone_state_t *zs = &d->zones[z];
    if (out_wp_media) *out_wp_media = zs->wp_media;
    if (out_valid_end) *out_valid_end = zs->valid_end;
    if (out_explicit_finish_durable) *out_explicit_finish_durable = zs->explicit_finish_durable;
    if (out_reset_gen) *out_reset_gen = zs->reset_gen;
}

void hds_export_durable_zones(const hds_disk_t *d, hds_durable_zone_t *out_zones) {
    if (!d || !out_zones) return;
    for (uint32_t z = 0; z < d->p.nr_zones; z++) {
        const hds_zone_state_t *zs = &d->zones[z];
        if (zs->type == HDS_ZT_CONV) {
            out_zones[z] = (hds_durable_zone_t){
                .wp = zs->start_lba, .ve = zs->start_lba,
                .type = HDS_ZT_CONV, .cond = HDS_ZC_NOT_WP
            };
        } else {
            bool full_dur = zs->explicit_finish_durable ||
                            (zs->wp_media == zs->start_lba + zs->cap_lba);
            uint64_t wp = full_dur ? (zs->start_lba + zs->cap_lba) : zs->wp_media;
            uint64_t ve = (zs->valid_end <= wp) ? zs->valid_end : wp;
            uint8_t c = full_dur ? HDS_ZC_FULL : ((wp == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED);
            out_zones[z] = (hds_durable_zone_t){
                .wp = wp, .ve = ve, .type = HDS_ZT_SWR, .cond = c
            };
        }
    }
}

int hds_submit(hds_disk_t *d, hds_ns_t now, uint64_t req_id, hds_opc_t op,
               uint64_t lba512, uint32_t nr_sectors512, uint32_t flags) {
    hds_status_t st = hds_submit_ex(d, now, req_id, op, lba512, nr_sectors512, flags);
    hds_drain_cbs(d);
    return (st == HDS_ERR_QUEUE_FULL) ? -1 : 0;
}

hds_ns_t hds_next_event(const hds_disk_t *d) {
    return (d->heap_sz > 0) ? d->heap[0].t : HDS_NEVER;
}

bool hds_cancel(hds_disk_t *d, uint64_t req_id, hds_ns_t now) {
    d->in_transition = true;
    advance_internal(d, now);

    /* 1. Cancel pending FINISH waiter with full ownership rollback */
    for (uint32_t i = 0; i < HDS_MAX_FINISH_WAITERS; i++) {
        if (d->finishes[i].active && d->finishes[i].req_id == req_id) {
            hds_finish_waiter_t *fw = &d->finishes[i];
            for (uint32_t k = 0; k < fw->nr_zones; k++) {
                uint32_t z = fw->zones[k];
                uint64_t rgen = fw->rgens[k];
                hds_zone_state_t *zs = &d->zones[z];
                if (zs->reset_gen == rgen && !zs->explicit_finish_durable &&
                    !zone_has_other_pending_finish(d, i, z, rgen)) {
                    zs->explicit_finish_pending = false;
                    uint64_t rwp = fw->prev_wps[k];
                    if (zs->pre_finish_wp < rwp) rwp = zs->pre_finish_wp;
                    zs->wp_reserved = rwp;
                    swr_truncate_committed_above(zs, rwp);
                    if (zs->wp_reserved < zs->start_lba + zs->cap_lba) {
                        zs->cond = (zs->wp_reserved == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
                    }
                }
            }
            free_finish_waiter(fw);
            d->nr_finishes--;
            d->in_transition = false;
            return true;
        }
    }

    /* 2. Cancel pending FLUSH waiter */
    for (uint32_t i = 0; i < HDS_MAX_FLUSH_WAITERS; i++) {
        if (d->flushes[i].active && d->flushes[i].req_id == req_id) {
            d->flushes[i].active = false;
            d->nr_flushes--;
            promote_waiting_host_commands(d, d->now_ns);
            retry_wce_waiters(d, d->now_ns);
            if (!d->cur_op.busy) dispatch_actuator(d, d->now_ns);
            check_and_fire_finishes(d, d->now_ns);
            check_and_fire_flushes(d, d->now_ns);
            d->in_transition = false;
            return true;
        }
    }

    /* 3. Cancel active slot */
    for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
        hds_slot_t *s = &d->slots[i];
        if (s->active && s->req_id == req_id && !s->host_canceled) {
            if (s->op == HDS_OP_WRITE && s->payload_ready) {
                /* Retain committed write as internal work so wp_cache never sees a gap! */
                s->host_canceled = true;
                for (uint32_t k = 0; k < d->heap_sz; k++) {
                    if (d->heap[k].kind == EV_REQ_DONE && d->heap[k].req_id == req_id) {
                        d->heap[k].canceled = true;
                    }
                }
                d->in_transition = false;
                return true;
            }
            abort_uncommitted_slot_internal(d, i);
            if (s->in_ncq) d->ncq_count--;
            s->active = false;
            for (uint32_t k = 0; k < d->heap_sz; k++) {
                if (d->heap[k].kind == EV_REQ_DONE && d->heap[k].req_id == req_id) {
                    d->heap[k].canceled = true;
                }
            }
            promote_waiting_host_commands(d, d->now_ns);
            retry_wce_waiters(d, d->now_ns);
            if (!d->cur_op.busy) dispatch_actuator(d, d->now_ns);
            check_and_fire_finishes(d, d->now_ns);
            check_and_fire_flushes(d, d->now_ns);
            d->in_transition = false;
            return true;
        }
    }

    /* 4. Cancel slotless or already-scheduled completion event in heap */
    for (uint32_t k = 0; k < d->heap_sz; k++) {
        if ((d->heap[k].kind == EV_REQ_DONE || d->heap[k].kind == EV_FLUSH_DONE) &&
            d->heap[k].req_id == req_id && !d->heap[k].canceled) {
            d->heap[k].canceled = true;
            d->in_transition = false;
            return true;
        }
    }

    d->in_transition = false;
    return false;
}

hds_ns_t hds_quiesce(hds_disk_t *d, hds_ns_t now) {
    d->in_transition = true;
    advance_internal(d, now);
    charge_ra_busy_up_to(d, d->now_ns);
    if (d->dirty_sectors512 > 0) {
        d->force_drain_all = true;
        if (!d->cur_op.busy) {
            dispatch_actuator(d, d->now_ns);
        }
    }
    d->in_transition = false;
    hds_drain_cbs(d);

    for (;;) {
        bool any_fg = d->cur_op.busy || (d->nr_flushes > 0) ||
                      (d->nr_finishes > 0) || (d->dirty_sectors512 > 0);
        if (!any_fg) {
            for (uint32_t i = 0; i < HDS_MAX_HOST_QUEUE; i++) {
                if (d->slots[i].active && d->slots[i].payload_ready) {
                    any_fg = true;
                    break;
                }
            }
        }
        if (!any_fg && d->heap_sz == 0) break;
        hds_ns_t nxt = hds_next_event(d);
        if (nxt == HDS_NEVER) break;
        if (!any_fg && d->heap[0].kind == EV_IDLE_CHECK) break;
        hds_advance(d, nxt);
    }
    charge_ra_busy_up_to(d, d->now_ns);
    return d->now_ns;
}

hds_ns_t hds_estimate_settle_ns(const hds_disk_t *d) {
    if (d->dirty_sectors512 == 0 && !d->cur_op.busy) return 0ULL;
    hds_ns_t est = calc_xfer_ns(d->dirty_sectors512, 165.0) +
                   (uint64_t)d->rr_count * 6000000ULL;
    return est;
}

int hds_report_zones_Validate_ro(uint8_t reporting_opt) {
    uint8_t ro = reporting_opt & 0x3F;
    switch (ro) {
    case 0x00: case 0x01: case 0x02: case 0x03: case 0x04:
    case 0x05: case 0x06: case 0x07: case 0x10: case 0x11: case 0x3F:
        return 0;
    default:
        return -1;
    }
}

uint32_t hds_report_zones(const hds_disk_t *d, uint64_t start_lba512,
                          uint8_t reporting_opt, hds_zone_desc_t *out_zones,
                          uint32_t max_zones, uint64_t *total_matching) {
    uint32_t start_z = (uint32_t)(start_lba512 / d->p.zone_sectors);
    uint32_t written = 0;
    uint64_t matching = 0;
    uint8_t ro = reporting_opt & 0x3F;

    for (uint32_t z = start_z; z < d->p.nr_zones; z++) {
        const hds_zone_state_t *zs = &d->zones[z];
        bool match = false;
        switch (ro) {
        case 0x00: match = true; break;
        case 0x01: match = (zs->cond == HDS_ZC_EMPTY); break;
        case 0x02: match = (zs->cond == HDS_ZC_IMP_OPEN); break;
        case 0x03: match = (zs->cond == HDS_ZC_EXP_OPEN); break;
        case 0x04: match = (zs->cond == HDS_ZC_CLOSED); break;
        case 0x05: match = (zs->cond == HDS_ZC_FULL); break;
        case 0x06: match = (zs->cond == HDS_ZC_RDONLY); break;
        case 0x07: match = (zs->cond == HDS_ZC_OFFLINE); break;
        case 0x10: match = false; break;
        case 0x11: match = false; break;
        case 0x3F: match = (zs->cond == HDS_ZC_NOT_WP); break;
        default:   match = false; break;
        }
        if (!match) continue;
        matching++;
        if (out_zones && written < max_zones) {
            out_zones[written++] = (hds_zone_desc_t){
                .start_lba = zs->start_lba,
                .length_lba = zs->cap_lba,
                .cap_lba = zs->cap_lba,
                .wp_lba = (zs->type == HDS_ZT_CONV) ? UINT64_MAX : zs->wp_reserved,
                .type = zs->type,
                .cond = zs->cond,
                .non_seq = 0,
                .reset = 0,
            };
        }
    }
    if (total_matching) *total_matching = matching;
    return written;
}

static void append_logical_span(hds_read_span_t *out_spans, uint32_t max_spans,
                                uint32_t *n, bool *has_prev, bool *prev_valid,
                                uint64_t *prev_end, uint64_t lba, uint32_t len, bool valid) {
    if (len == 0) return;
    if (*has_prev && *prev_valid == valid && *prev_end == lba) {
        *prev_end += len;
        if (out_spans && *n <= max_spans && *n > 0) {
            out_spans[*n - 1U].nr_sec512 += len;
        }
        return;
    }
    if (out_spans && *n < max_spans) {
        out_spans[*n] = (hds_read_span_t){ .lba512 = lba, .nr_sec512 = len, .valid_media = valid };
    }
    (*n)++;
    *has_prev = true;
    *prev_valid = valid;
    *prev_end = lba + len;
}

uint32_t hds_read_spans(const hds_disk_t *d, uint64_t lba512, uint32_t nr_sectors512,
                        hds_read_span_t *out_spans, uint32_t max_spans) {
    uint32_t n = 0;
    bool has_prev = false, prev_valid = false;
    uint64_t prev_end = 0;
    uint64_t cur = lba512;
    uint32_t rem = nr_sectors512;

    while (rem > 0) {
        uint32_t z = (uint32_t)(cur / d->p.zone_sectors);
        if (z >= d->p.nr_zones) break;
        const hds_zone_state_t *zs = &d->zones[z];
        uint64_t z_end = zs->start_lba + zs->cap_lba;
        uint32_t in_z = (cur + rem > z_end) ? (uint32_t)(z_end - cur) : rem;

        if (zs->type == HDS_ZT_CONV) {
            append_logical_span(out_spans, max_spans, &n, &has_prev, &prev_valid,
                                &prev_end, cur, in_z, true);
        } else {
            uint32_t val_part = 0;
            if (cur < zs->valid_end) {
                uint64_t av = zs->valid_end - cur;
                val_part = (av >= in_z) ? in_z : (uint32_t)av;
            }
            uint32_t zero_part = in_z - val_part;
            if (val_part > 0) {
                append_logical_span(out_spans, max_spans, &n, &has_prev, &prev_valid,
                                    &prev_end, cur, val_part, true);
            }
            if (zero_part > 0) {
                append_logical_span(out_spans, max_spans, &n, &has_prev, &prev_valid,
                                    &prev_end, cur + val_part, zero_part, false);
            }
        }
        cur += in_z;
        rem -= in_z;
    }
    return n;
}

uint32_t hds_read_valid_sectors(const hds_disk_t *d, uint64_t lba512, uint32_t nr_sectors512) {
    hds_read_span_t sp[1];
    uint32_t n = hds_read_spans(d, lba512, nr_sectors512, sp, 1);
    if (n == 0 || !sp[0].valid_media) return 0;
    return sp[0].nr_sec512;
}

/* Table-Driven IEEE CRC32 + Little-Endian + mkstemp + Mandatory Dir-fsync Sidecar */
static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffU);
    p[1] = (uint8_t)((v >> 8) & 0xffU);
    p[2] = (uint8_t)((v >> 16) & 0xffU);
    p[3] = (uint8_t)((v >> 24) & 0xffU);
}

static void put_le64(uint8_t *p, uint64_t v) {
    put_le32(p, (uint32_t)(v & 0xffffffffULL));
    put_le32(p + 4, (uint32_t)(v >> 32));
}

static uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t get_le64(const uint8_t *p) {
    return (uint64_t)get_le32(p) | ((uint64_t)get_le32(p + 4) << 32);
}

static const uint32_t crc32_table[256] = {
    0x00000000U, 0x77073096U, 0xee0e612cU, 0x990951baU, 0x076dc419U, 0x706af48fU, 0xe963a535U, 0x9e6495a3U,
    0x0edb8832U, 0x79dcb8a4U, 0xe0d5e91eU, 0x97d2d988U, 0x09b64c2bU, 0x7eb17cbdU, 0xe7b82d07U, 0x90bf1d91U,
    0x1db71064U, 0x6ab020f2U, 0xf3b97148U, 0x84be41deU, 0x1adad47dU, 0x6ddde4ebU, 0xf4d4b551U, 0x83d385c7U,
    0x136c9856U, 0x646ba8c0U, 0xfd62f97aU, 0x8a65c9ecU, 0x14015c4fU, 0x63066cd9U, 0xfa0f3d63U, 0x8d080df5U,
    0x3b6e20c8U, 0x4c69105eU, 0xd56041e4U, 0xa2677172U, 0x3c03e4d1U, 0x4b04d447U, 0xd20d85fdU, 0xa50ab56bU,
    0x35b5a8faU, 0x42b2986cU, 0xdbbbc9d6U, 0xacbcf940U, 0x32d86ce3U, 0x45df5c75U, 0xdcd60dcfU, 0xabd13d59U,
    0x26d930acU, 0x51de003aU, 0xc8d75180U, 0xbfd06116U, 0x21b4f4b5U, 0x56b3c423U, 0xcfba9599U, 0xb8bda50fU,
    0x2802b89eU, 0x5f058808U, 0xc60cd9b2U, 0xb10be924U, 0x2f6f7c87U, 0x58684c11U, 0xc1611dabU, 0xb6662d3dU,
    0x76dc4190U, 0x01db7106U, 0x98d220bcU, 0xefd5102aU, 0x71b18589U, 0x06b6b51fU, 0x9fbfe4a5U, 0xe8b8d433U,
    0x7807c9a2U, 0x0f00f934U, 0x9609a88eU, 0xe10e9818U, 0x7f6a0dbbU, 0x086d3d2dU, 0x91646c97U, 0xe6635c01U,
    0x6b6b51f4U, 0x1c6c6162U, 0x856530d8U, 0xf262004eU, 0x6c0695edU, 0x1b01a57bU, 0x8208f4c1U, 0xf50fc457U,
    0x65b0d9c6U, 0x12b7e950U, 0x8bbeb8eaU, 0xfcb9887cU, 0x62dd1ddfU, 0x15da2d49U, 0x8cd37cf3U, 0xfbd44c65U,
    0x4db26158U, 0x3ab551ceU, 0xa3bc0074U, 0xd4bb30e2U, 0x4adfa541U, 0x3dd895d7U, 0xa4d1c46dU, 0xd3d6f4fbU,
    0x4369e96aU, 0x346ed9fcU, 0xad678846U, 0xda60b8d0U, 0x44042d73U, 0x33031de5U, 0xaa0a4c5fU, 0xdd0d7cc9U,
    0x5005713cU, 0x270241aaU, 0xbe0b1010U, 0xc90c2086U, 0x5768b525U, 0x206f85b3U, 0xb966d409U, 0xce61e49fU,
    0x5edef90eU, 0x29d9c998U, 0xb0d09822U, 0xc7d7a8b4U, 0x59b33d17U, 0x2eb40d81U, 0xb7bd5c3bU, 0xc0ba6cadU,
    0xedb88320U, 0x9abfb3b6U, 0x03b6e20cU, 0x74b1d29aU, 0xead54739U, 0x9dd277afU, 0x04db2615U, 0x73dc1683U,
    0xe3630b12U, 0x94643b84U, 0x0d6d6a3eU, 0x7a6a5aa8U, 0xe40ecf0bU, 0x9309ff9dU, 0x0a00ae27U, 0x7d079eb1U,
    0xf00f9344U, 0x8708a3d2U, 0x1e01f268U, 0x6906c2feU, 0xf762575dU, 0x806567cbU, 0x196c3671U, 0x6e6b06e7U,
    0xfed41b76U, 0x89d32be0U, 0x10da7a5aU, 0x67dd4accU, 0xf9b9df6fU, 0x8ebeeff9U, 0x17b7be43U, 0x60b08ed5U,
    0xd6d6a3e8U, 0xa1d1937eU, 0x38d8c2c4U, 0x4fdff252U, 0xd1bb67f1U, 0xa6bc5767U, 0x3fb506ddU, 0x48b2364bU,
    0xd80d2bdaU, 0xaf0a1b4cU, 0x36034af6U, 0x41047a60U, 0xdf60efc3U, 0xa867df55U, 0x316e8eefU, 0x4669be79U,
    0xcb61b38cU, 0xbc66831aU, 0x256fd2a0U, 0x5268e236U, 0xcc0c7795U, 0xbb0b4703U, 0x220216b9U, 0x5505262fU,
    0xc5ba3bbeU, 0xb2bd0b28U, 0x2bb45a92U, 0x5cb36a04U, 0xc2d7ffa7U, 0xb5d0cf31U, 0x2cd99e8bU, 0x5bdeae1dU,
    0x9b64c2b0U, 0xec63f226U, 0x756aa39cU, 0x026d930aU, 0x9c0906a9U, 0xeb0e363fU, 0x72076785U, 0x05005713U,
    0x95bf4a82U, 0xe2b87a14U, 0x7bb12baeU, 0x0cb61b38U, 0x92d28e9bU, 0xe5d5be0dU, 0x7cdcefb7U, 0x0bdbdf21U,
    0x86d3d2d4U, 0xf1d4e242U, 0x68ddb3f8U, 0x1fda836eU, 0x81be16cdU, 0xf6b9265bU, 0x6fb077e1U, 0x18b74777U,
    0x88085ae6U, 0xff0f6a70U, 0x66063bcaU, 0x11010b5cU, 0x8f659effU, 0xf862ae69U, 0x616bffd3U, 0x166ccf45U,
    0xa00ae278U, 0xd70dd2eeU, 0x4e048354U, 0x3903b3c2U, 0xa7672661U, 0xd06016f7U, 0x4969474dU, 0x3e6e77dbU,
    0xaed16a4aU, 0xd9d65adcU, 0x40df0b66U, 0x37d83bf0U, 0xa9bcae53U, 0xdebb9ec5U, 0x47b2cf7fU, 0x30b5ffe9U,
    0xbdbdf21cU, 0xcabac28aU, 0x53b39330U, 0x24b4a3a6U, 0xbad03605U, 0xcdd70693U, 0x54de5729U, 0x23d967bfU,
    0xb3667a2eU, 0xc4614ab8U, 0x5d681b02U, 0x2a6f2b94U, 0xb40bbe37U, 0xc30c8ea1U, 0x5a05df1bU, 0x2d02ef8dU,
};

static uint32_t crc32_update(uint32_t crc_init, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t crc = crc_init;
    for (size_t i = 0; i < len; i++) {
        crc = crc32_table[(crc ^ p[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc;
}

#define HDS_META_MAGIC    0x48433632U /* "HC62" */
#define HDS_META_VERSION  4U
#define HDS_HDR_BYTES     40U
#define HDS_ENTRY_BYTES   24U

static size_t hds_calc_slot_bytes(uint32_t nr_zones) {
    size_t raw = HDS_HDR_BYTES + (size_t)nr_zones * HDS_ENTRY_BYTES;
    return (raw + 4095U) & ~(size_t)4095U;
}

static uint32_t hds_slot_crc32(const uint8_t *slot_buf, size_t entries_bytes) {
    uint32_t crc = 0xFFFFFFFFU;
    crc = crc32_update(crc, slot_buf, 32U);
    crc = crc32_update(crc, slot_buf + HDS_HDR_BYTES, entries_bytes);
    return ~crc;
}

int hds_build_snapshot_from_table(uint32_t nr_zones, uint32_t nr_pmr_zones,
                                  uint64_t zone_sectors,
                                  const hds_durable_zone_t *zones,
                                  hds_state_snapshot_t *out_snap) {
    if (!zones || !out_snap || nr_zones == 0) return -1;
    memset(out_snap, 0, sizeof(*out_snap));
    size_t entries_bytes = (size_t)nr_zones * HDS_ENTRY_BYTES;
    size_t slot_bytes = hds_calc_slot_bytes(nr_zones);
    uint8_t *blob = calloc(1, slot_bytes);
    if (!blob) return -1;

    uint8_t *ep = blob + HDS_HDR_BYTES;
    for (uint32_t z = 0; z < nr_zones; z++) {
        uint64_t z_start = (uint64_t)z * zone_sectors;
        uint64_t z_end = z_start + zone_sectors;
        uint64_t wp = zones[z].wp;
        uint64_t ve = zones[z].ve;
        uint8_t tp = zones[z].type;
        uint8_t c = zones[z].cond;
        if (tp == HDS_ZT_CONV) {
            wp = z_start;
            ve = z_start;
            c = HDS_ZC_NOT_WP;
        } else {
            if (ve > wp) ve = wp;
            if (c == HDS_ZC_IMP_OPEN || c == HDS_ZC_EXP_OPEN) {
                c = (wp == z_start) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
            }
            if (c == HDS_ZC_CLOSED && wp == z_start) {
                c = HDS_ZC_EMPTY;
            }
            if (wp == z_end) {
                c = HDS_ZC_FULL;
            } else if (c == HDS_ZC_FULL) {
                c = (wp == z_start) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED;
            }
        }
        uint8_t *row = ep + (size_t)z * HDS_ENTRY_BYTES;
        put_le64(row + 0, wp);
        put_le64(row + 8, ve);
        row[16] = tp;
        row[17] = c;
    }

    put_le32(blob + 0, HDS_META_MAGIC);
    put_le32(blob + 4, HDS_META_VERSION);
    put_le32(blob + 8, nr_zones);
    put_le32(blob + 12, nr_pmr_zones);
    put_le64(blob + 16, zone_sectors);
    put_le64(blob + 24, 1ULL);
    put_le32(blob + 32, hds_slot_crc32(blob, entries_bytes));
    put_le32(blob + 36, 0U);

    out_snap->nr_zones = nr_zones;
    out_snap->nr_pmr_zones = nr_pmr_zones;
    out_snap->zone_sectors = zone_sectors;
    out_snap->blob = blob;
    out_snap->blob_len = slot_bytes;
    return 0;
}

int hds_capture_snapshot(const hds_disk_t *d, bool include_reserved_durable,
                         hds_state_snapshot_t *out_snap) {
    if (!d || !out_snap) return -1;
    hds_durable_zone_t *tbl = calloc(d->p.nr_zones, sizeof(hds_durable_zone_t));
    if (!tbl) return -1;

    for (uint32_t z = 0; z < d->p.nr_zones; z++) {
        const hds_zone_state_t *zs = &d->zones[z];
        if (zs->type == HDS_ZT_CONV) {
            tbl[z] = (hds_durable_zone_t){
                .wp = zs->start_lba, .ve = zs->start_lba,
                .type = HDS_ZT_CONV, .cond = HDS_ZC_NOT_WP
            };
        } else if (include_reserved_durable) {
            uint64_t ve = zs->valid_end;
            bool full_dur = zs->explicit_finish_durable || (ve == zs->start_lba + zs->cap_lba);
            uint64_t wp = full_dur ? (zs->start_lba + zs->cap_lba) : ve;
            uint8_t c = full_dur ? HDS_ZC_FULL : ((wp == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED);
            tbl[z] = (hds_durable_zone_t){ .wp = wp, .ve = ve, .type = HDS_ZT_SWR, .cond = c };
        } else {
            bool full_dur = zs->explicit_finish_durable ||
                            (zs->wp_media == zs->start_lba + zs->cap_lba);
            uint64_t wp = full_dur ? (zs->start_lba + zs->cap_lba) : zs->wp_media;
            uint64_t ve = (zs->valid_end <= wp) ? zs->valid_end : wp;
            uint8_t c = full_dur ? HDS_ZC_FULL : ((wp == zs->start_lba) ? HDS_ZC_EMPTY : HDS_ZC_CLOSED);
            tbl[z] = (hds_durable_zone_t){ .wp = wp, .ve = ve, .type = HDS_ZT_SWR, .cond = c };
        }
    }
    int rc = hds_build_snapshot_from_table(d->p.nr_zones, d->p.nr_pmr_zones,
                                           d->p.zone_sectors, tbl, out_snap);
    free(tbl);
    return rc;
}

void hds_free_snapshot(hds_state_snapshot_t *snap) {
    if (!snap) return;
    free(snap->blob);
    memset(snap, 0, sizeof(*snap));
}

void hds_cleanup_stale_tmp(const char *path) {
    if (!path || !*path) return;
    char *dc = strdup(path);
    char *bc = strdup(path);
    if (!dc || !bc) {
        free(dc);
        free(bc);
        return;
    }
    const char *dirp = dirname(dc);
    const char *basep = basename(bc);
    size_t tmp_len = strlen(basep) + 5U;
    size_t ini_len = strlen(basep) + 6U;
    char *tmp_pfx = malloc(tmp_len + 1U);
    char *ini_pfx = malloc(ini_len + 1U);
    if (tmp_pfx && ini_pfx) {
        snprintf(tmp_pfx, tmp_len + 1U, "%s.tmp.", basep);
        snprintf(ini_pfx, ini_len + 1U, "%s.init.", basep);
        DIR *dp = opendir(dirp);
        if (dp) {
            struct dirent *de;
            while ((de = readdir(dp)) != NULL) {
                if (strncmp(de->d_name, tmp_pfx, tmp_len) == 0 ||
                    strncmp(de->d_name, ini_pfx, ini_len) == 0) {
                    size_t fp_len = strlen(dirp) + 1U + strlen(de->d_name) + 1U;
                    char *fullp = malloc(fp_len);
                    if (fullp) {
                        snprintf(fullp, fp_len, "%s/%s", dirp, de->d_name);
                        unlink(fullp);
                        free(fullp);
                    }
                }
            }
            closedir(dp);
        }
    }
    free(tmp_pfx);
    free(ini_pfx);
    free(dc);
    free(bc);
}

static int sync_parent_dir(const char *path) {
    char *dircopy = strdup(path);
    if (!dircopy) return -1;
    const char *dirp = dirname(dircopy);
    int dfd = open(dirp, O_RDONLY | O_DIRECTORY);
    if (dfd < 0) {
        free(dircopy);
        return -1;
    }
    bool ok = (fsync(dfd) == 0);
    if (close(dfd) != 0) ok = false;
    free(dircopy);
    return ok ? 0 : -1;
}

static bool pwrite_all_bytes(int fd, const uint8_t *buf, size_t len, off_t base_off) {
    size_t off = 0;
    while (off < len) {
        ssize_t nw = pwrite(fd, buf + off, len - off, base_off + (off_t)off);
        if (nw <= 0) {
            if (nw < 0 && errno == EINTR) continue;
            return false;
        }
        off += (size_t)nw;
    }
    return true;
}

static bool pread_all_bytes(int fd, uint8_t *buf, size_t len, off_t base_off) {
    size_t off = 0;
    while (off < len) {
        ssize_t nr = pread(fd, buf + off, len - off, base_off + (off_t)off);
        if (nr < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (nr == 0) {
            errno = EIO;
            return false;
        }
        off += (size_t)nr;
    }
    return true;
}

static int open_retry_eintr(const char *path, int flags) {
    for (;;) {
        int fd = open(path, flags);
        if (fd < 0 && errno == EINTR) continue;
        return fd;
    }
}

static bool validate_slot_raw(uint32_t nr_zones, uint32_t nr_pmr_zones,
                              uint64_t zone_sectors, const uint8_t *blob,
                              uint64_t *out_seq) {
    size_t entries_bytes = (size_t)nr_zones * HDS_ENTRY_BYTES;
    if (get_le32(blob + 0) != HDS_META_MAGIC ||
        get_le32(blob + 4) != HDS_META_VERSION ||
        get_le32(blob + 8) != nr_zones ||
        get_le32(blob + 12) != nr_pmr_zones ||
        get_le64(blob + 16) != zone_sectors) {
        return false;
    }
    uint64_t seq = get_le64(blob + 24);
    if (seq == 0ULL) return false;
    if (hds_slot_crc32(blob, entries_bytes) != get_le32(blob + 32)) {
        return false;
    }
    const uint8_t *ep = blob + HDS_HDR_BYTES;
    for (uint32_t z = 0; z < nr_zones; z++) {
        const uint8_t *row = ep + (size_t)z * HDS_ENTRY_BYTES;
        uint64_t wp = get_le64(row + 0);
        uint64_t ve = get_le64(row + 8);
        uint8_t tp = row[16];
        uint8_t c = row[17];
        uint8_t exp_type = (z < nr_pmr_zones) ? HDS_ZT_CONV : HDS_ZT_SWR;
        uint64_t st = (uint64_t)z * zone_sectors;
        uint64_t end = st + zone_sectors;
        if (tp != exp_type) return false;
        if (exp_type == HDS_ZT_CONV) {
            if (c != HDS_ZC_NOT_WP) return false;
        } else {
            if (wp < st || wp > end || ve < st || ve > wp) return false;
            if ((wp & 7ULL) != 0 || (ve & 7ULL) != 0) return false;
            if (c != HDS_ZC_EMPTY && c != HDS_ZC_CLOSED && c != HDS_ZC_FULL) return false;
            if (c == HDS_ZC_EMPTY && wp != st) return false;
            if (c == HDS_ZC_CLOSED && (wp == st || wp == end)) return false;
            if (c == HDS_ZC_FULL && wp != end) return false;
        }
    }
    *out_seq = seq;
    return true;
}

/* Crash-safe initial publication (mkstemp + fsync + rename + dir-fsync) followed by
 * dual-slot atomic superblock updates (pwrite + fdatasync into alternating 4K-aligned slot)! */
int hds_write_snapshot_slot(const hds_state_snapshot_t *snap, const char *path,
                            int *inout_fd, uint64_t seq_no, uint32_t slot_idx) {
    if (!snap || !snap->blob || !path || !*path || seq_no == 0) return -1;
    size_t slot_bytes = hds_calc_slot_bytes(snap->nr_zones);
    if (snap->blob_len != slot_bytes) return -1;
    size_t total_file_bytes = slot_bytes * 2U;

    size_t entries_bytes = (size_t)snap->nr_zones * HDS_ENTRY_BYTES;
    put_le64(snap->blob + 24, seq_no);
    put_le32(snap->blob + 32, hds_slot_crc32(snap->blob, entries_bytes));
    put_le32(snap->blob + 36, 0U);
    off_t base_off = (off_t)(slot_idx & 1U) * (off_t)slot_bytes;

    bool own_fd = (inout_fd == NULL);
    int fd = own_fd ? -1 : *inout_fd;
    if (fd < 0) {
        fd = open(path, O_RDWR);
        if (fd < 0) {
            if (errno != ENOENT) return -1;
            /* First creation: build valid initial dual-slot image in temp file & publish atomically! */
            size_t tmplen = strlen(path) + 14U;
            char *tmppath = malloc(tmplen);
            if (!tmppath) return -1;
            snprintf(tmppath, tmplen, "%s.init.XXXXXX", path);
            int tfd = mkstemp(tmppath);
            if (tfd < 0) {
                free(tmppath);
                return -1;
            }
            bool init_ok = (fchmod(tfd, 0644) == 0) &&
                           (ftruncate(tfd, (off_t)total_file_bytes) == 0) &&
                           pwrite_all_bytes(tfd, snap->blob, slot_bytes, 0) &&
                           pwrite_all_bytes(tfd, snap->blob, slot_bytes, (off_t)slot_bytes) &&
                           (fsync(tfd) == 0) &&
                           (rename(tmppath, path) == 0) &&
                           (sync_parent_dir(path) == 0);
            if (!init_ok) {
                close(tfd);
                unlink(tmppath);
                free(tmppath);
                return -1;
            }
            free(tmppath);
            if (own_fd) {
                return (close(tfd) == 0) ? 0 : -1;
            }
            *inout_fd = tfd;
            return 0;
        }
        struct stat st;
        if (fstat(fd, &st) != 0 || (size_t)st.st_size != total_file_bytes) {
            close(fd);
            return -1;
        }
        /* Ensure parent directory entry is durable on first open in this process
         * (covers retry if an earlier creation succeeded rename() but failed dir fsync)! */
        if (sync_parent_dir(path) != 0) {
            close(fd);
            return -1;
        }
        if (!own_fd) {
            *inout_fd = fd;
        }
    }

    bool ok = pwrite_all_bytes(fd, snap->blob, slot_bytes, base_off);
    if (ok && fdatasync(fd) != 0) ok = false;

    if (own_fd) {
        if (close(fd) != 0) ok = false;
    }
    return ok ? 0 : -1;
}

int hds_write_snapshot(const hds_state_snapshot_t *snap, const char *path) {
    if (!snap || !snap->blob || !path || !*path) return -1;
    size_t slot_bytes = hds_calc_slot_bytes(snap->nr_zones);
    if (snap->blob_len != slot_bytes) return -1;
    size_t total_file_bytes = slot_bytes * 2U;

    int rwfd = open_retry_eintr(path, O_RDWR);
    if (rwfd < 0) {
        if (errno != ENOENT) return -1;
        return hds_write_snapshot_slot(snap, path, NULL, 1ULL, 0U);
    }

    struct stat st;
    if (fstat(rwfd, &st) != 0 || !S_ISREG(st.st_mode) ||
        (size_t)st.st_size != total_file_bytes) {
        close(rwfd);
        errno = EINVAL;
        return -1;
    }

    uint8_t *sbuf = malloc(slot_bytes);
    if (!sbuf) {
        close(rwfd);
        return -1;
    }

    uint64_t seq0 = 0ULL, seq1 = 0ULL;
    if (!pread_all_bytes(rwfd, sbuf, slot_bytes, 0)) {
        free(sbuf);
        close(rwfd);
        return -1;
    }
    bool ok0 = validate_slot_raw(snap->nr_zones, snap->nr_pmr_zones,
                                 snap->zone_sectors, sbuf, &seq0);

    if (!pread_all_bytes(rwfd, sbuf, slot_bytes, (off_t)slot_bytes)) {
        free(sbuf);
        close(rwfd);
        return -1;
    }
    bool ok1 = validate_slot_raw(snap->nr_zones, snap->nr_pmr_zones,
                                 snap->zone_sectors, sbuf, &seq1);
    free(sbuf);

    if (!ok0 && !ok1) {
        close(rwfd);
        errno = EILSEQ;
        return -1;
    }

    uint32_t win_slot = (ok1 && (!ok0 || seq1 > seq0)) ? 1U : 0U;
    uint64_t win_seq = win_slot ? seq1 : seq0;
    if (win_seq == UINT64_MAX || sync_parent_dir(path) != 0) {
        close(rwfd);
        return -1;
    }

    uint64_t next_seq = win_seq + 1ULL;
    uint32_t next_slot = (win_slot + 1U) & 1U;
    int rc = hds_write_snapshot_slot(snap, path, &rwfd, next_seq, next_slot);
    if (close(rwfd) != 0) rc = -1;
    return rc;
}

int hds_save_state(const hds_disk_t *d, const char *path) {
    hds_state_snapshot_t snap = {0};
    if (hds_capture_snapshot(d, false, &snap) < 0) return -1;
    int rc = hds_write_snapshot(&snap, path);
    hds_free_snapshot(&snap);
    return rc;
}

static bool validate_slot_image(const hds_disk_t *d, const uint8_t *blob, uint64_t *out_seq) {
    return validate_slot_raw(d->p.nr_zones, d->p.nr_pmr_zones,
                             d->p.zone_sectors, blob, out_seq);
}

int hds_load_state_ex(hds_disk_t *d, const char *path,
                      uint64_t *out_seq_no, uint32_t *out_slot_idx) {
    if (out_seq_no) *out_seq_no = 0ULL;
    if (out_slot_idx) *out_slot_idx = 1U;
    if (!d || !path || !*path) return -1;
    hds_cleanup_stale_tmp(path);
    int rfd = open_retry_eintr(path, O_RDONLY);
    if (rfd < 0) return (errno == ENOENT) ? 0 : -1;

    size_t slot_bytes = hds_calc_slot_bytes(d->p.nr_zones);
    size_t total_file_bytes = slot_bytes * 2U;
    struct stat st;
    if (fstat(rfd, &st) != 0 || !S_ISREG(st.st_mode) ||
        (size_t)st.st_size != total_file_bytes) {
        close(rfd);
        return -1;
    }
    uint8_t *raw = malloc(total_file_bytes);
    if (!raw) { close(rfd); return -1; }
    if (!pread_all_bytes(rfd, raw, total_file_bytes, 0)) {
        free(raw);
        close(rfd);
        return -1;
    }
    close(rfd);

    uint64_t seq0 = 0ULL, seq1 = 0ULL;
    bool ok0 = validate_slot_image(d, raw, &seq0);
    bool ok1 = validate_slot_image(d, raw + slot_bytes, &seq1);
    if (!ok0 && !ok1) {
        free(raw);
        return -1;
    }

    uint32_t win_slot = (ok1 && (!ok0 || seq1 > seq0)) ? 1U : 0U;
    uint64_t win_seq = win_slot ? seq1 : seq0;
    const uint8_t *ep = raw + (size_t)win_slot * slot_bytes + HDS_HDR_BYTES;

    d->nr_exp_open = 0;
    d->nr_imp_open = 0;
    d->dirty_sectors512 = 0;
    d->rr_head = 0;
    d->rr_count = 0;
    for (uint32_t z = 0; z < d->p.nr_zones; z++) {
        const uint8_t *row = ep + (size_t)z * HDS_ENTRY_BYTES;
        uint64_t wp = get_le64(row + 0);
        uint64_t ve = get_le64(row + 8);
        d->zones[z].wp_reserved = wp;
        d->zones[z].wp_cache = wp;
        d->zones[z].wp_media = wp;
        d->zones[z].valid_end = ve;
        d->zones[z].pre_finish_wp = ve;
        swr_clear_committed_exts(&d->zones[z]);
        d->zones[z].type = row[16];
        d->zones[z].cond = row[17];
        d->zones[z].explicit_finish_pending = false;
        d->zones[z].explicit_finish_durable = (row[17] == HDS_ZC_FULL);
        d->zones[z].in_rr_dirty = false;
    }
    if (out_seq_no) *out_seq_no = win_seq;
    if (out_slot_idx) *out_slot_idx = win_slot;
    free(raw);
    return 0;
}

int hds_load_state(hds_disk_t *d, const char *path) {
    return hds_load_state_ex(d, path, NULL, NULL);
}

uint64_t hds_get_busy_overlap_ns(const hds_disk_t *d) {
    return d ? d->busy_overlap_ns : 0ULL;
}

void hds_get_stats(const hds_disk_t *d, hds_stats_t *out) {
    if (!out) return;
    *out = d->stats;
    out->dirty_bytes_current = d->dirty_sectors512 * 512ULL;
}

void hds_get_tstats_at(const hds_disk_t *d, hds_ns_t query_now, hds_tstats_t *out) {
    if (!out) return;
    *out = d->tstats;
    hds_ns_t eff_now = (query_now > d->now_ns) ? query_now : d->now_ns;
    /* Subtract any future unelapsed legs of an in-flight actuator pass beyond eff_now! */
    if (d->cur_op.busy) {
        for (uint32_t i = 0; i < d->cur_op.nr_legs; i++) {
            const hds_busy_leg_t *l = &d->cur_op.legs[i];
            if (l->e > eff_now) {
                hds_ns_t cut = (l->s > eff_now) ? l->s : eff_now;
                hds_ns_t rem = l->e - cut;
                sub_comp_ns(out, l->comp, rem);
                out->media_busy_ns = (out->media_busy_ns >= rem) ? (out->media_busy_ns - rem) : 0ULL;
            }
        }
    }
    if (d->ra.live) {
        hds_ns_t cap_t = (eff_now < d->ra.limit_ns) ? eff_now : d->ra.limit_ns;
        if (d->ra.frozen_ns < cap_t) cap_t = d->ra.frozen_ns;
        if (cap_t > d->ra.charged_until_ns) {
            hds_ns_t delta = cap_t - d->ra.charged_until_ns;
            out->media_rd_ns += delta;
            out->media_busy_ns += delta;
        }
    }
}

void hds_get_tstats(const hds_disk_t *d, hds_tstats_t *out) {
    hds_get_tstats_at(d, d ? d->now_ns : 0ULL, out);
}

void hds_reset_stats(hds_disk_t *d) {
    charge_ra_busy_up_to(d, d->now_ns);
    uint64_t cur_dirty = d->dirty_sectors512 * 512ULL;
    memset(&d->stats, 0, sizeof(d->stats));
    memset(&d->tstats, 0, sizeof(d->tstats));
    d->stats.dirty_bytes_current = cur_dirty;
    d->stats.dirty_bytes_peak = cur_dirty;
    d->busy_cursor_ns = d->now_ns;
    d->busy_overlap_ns = 0ULL;

    /* Partition any in-flight actuator operation cleanly at d->now_ns into the new epoch! */
    if (d->cur_op.busy) {
        for (uint32_t i = 0; i < d->cur_op.nr_legs; i++) {
            const hds_busy_leg_t *l = &d->cur_op.legs[i];
            if (l->e > d->now_ns) {
                hds_ns_t cut = (l->s > d->now_ns) ? l->s : d->now_ns;
                hds_ns_t rem = l->e - cut;
                add_comp_ns(&d->tstats, l->comp, rem);
                record_media_busy(d, cut, l->e);
            }
        }
    }
}
