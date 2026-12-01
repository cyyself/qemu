/*
 * QEMU Implementation 2: scsi-hddsim-fast
 * Fast SSD / DRAM ZBC Host-Managed SMR Device with Async Hardware Busy-Time Collection
 *
 * Executes guest block I/O at full host DRAM (ram=on) or local NVMe SSD (drive=...)
 * speed without sleeping on millisecond rotational/seek delays, while advancing
 * libhddsim via a quiescence-gated event-jump virtual clock to collect exact
 * HC620 SMR HDD busy time (seek + rotation + transfer + WCE destage) and
 * simulated hardware makespan for rapid filesystem design-space evaluation.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hddsim-common.h"

#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"

#define TYPE_SCSI_HDDSIM_FAST "scsi-hddsim-fast"
OBJECT_DECLARE_SIMPLE_TYPE(SCSIHddSimFastState, SCSI_HDDSIM_FAST)

struct SCSIHddSimFastState {
    SCSIHddSimBase base;
};

static uint32_t count_backend_ready_waiters_locked(const SCSIHddSimBase *s)
{
    uint32_t n = 0;
    for (uint32_t i = 0; i < HDDSIM_MAX_ACTIVE_REQS; i++) {
        const SCSIHddSimReq *r = s->active_reqs[i];
        if (r && !r->req.io_canceled && r->backend_done && !r->sim_done) {
            n++;
        }
    }
    return n;
}

static bool has_uncommitted_write_payloads_locked(const SCSIHddSimBase *s)
{
    const SCSIHddSimReq *w;
    QTAILQ_FOREACH(w, &s->inflight_writes, wr_next) {
        /* Writes parked in deferred_writes (e.g. waiting on RESET zmeta or an older read)
         * have not started backend payload transfer and depend on simulator progress! */
        if (!w->in_deferred_writes) {
            return true;
        }
    }
    return false;
}

static hds_ns_t fast_query_now_locked(SCSIHddSimBase *s)
{
    int64_t g = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    /* Exclude host BlockBackend / .zmeta worker I/O service time from guest think time! */
    if (s->host_io_inflight > 0) {
        s->vc.g_anchor_ns = g;
        return s->vc.v_now;
    }
    int64_t raw_dt = g - s->vc.g_anchor_ns;
    uint64_t cap_ns = (uint64_t)s->think_cap_ms * 1000000ULL;
    uint64_t think = (raw_dt > 0) ? MIN((uint64_t)raw_dt, cap_ns) : 0ULL;
    uint64_t credit = MIN(think, s->vc.think_credit_ns);
    think -= credit;
    s->vc.think_credit_ns -= credit;
    s->vc.g_anchor_ns = g;

    if (think > 0 && s->hds) {
        s->vc.v_think_ns += think;
        s->vc.v_now += think;
        hds_advance(s->hds, s->vc.v_now);
    }
    return s->vc.v_now;
}

static void fast_schedule_jump_locked(SCSIHddSimBase *s, bool immediate)
{
    if (immediate) {
        s->vc.burst_start_ns = 0;
        if (s->vc.gate_timer) {
            timer_del(s->vc.gate_timer);
        }
        if (s->vc.jump_bh && !s->vc.jump_bh_scheduled) {
            s->vc.jump_bh_scheduled = true;
            qemu_bh_schedule(s->vc.jump_bh);
        }
    } else if (s->vc.gate_timer && !s->vc.jump_bh_scheduled) {
        int64_t now_g = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        if (s->vc.burst_start_ns == 0) {
            s->vc.burst_start_ns = now_g;
        }
        int64_t max_dl = s->vc.burst_start_ns + (int64_t)s->gate_burst_us * 2000LL;
        int64_t step_dl = now_g + (int64_t)s->gate_burst_us * 1000LL;
        int64_t deadline = MIN(step_dl, max_dl);
        if (deadline <= now_g) {
            deadline = now_g + 1000LL;
        }
        timer_mod_ns(s->vc.gate_timer, deadline);
    }
}

static void fast_after_submit_locked(SCSIHddSimBase *s)
{
    /* Re-evaluate jump if a cancel or payload commit just cleared inflight_writes! */
    if (!has_uncommitted_write_payloads_locked(s) &&
        count_backend_ready_waiters_locked(s) > 0) {
        bool imm = (s->gate_burst_us == 0) || (s->vc.outstanding >= s->guest_qd);
        fast_schedule_jump_locked(s, imm);
    }
}

static void fast_on_backend_ready_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    /* Hold virtual-clock jump while any accepted write payload is still in flight on RAM/SSD,
     * so libhddsim forms the exact same combined & journal-batch passes as real-time mode! */
    if (has_uncommitted_write_payloads_locked(s)) {
        return;
    }
    uint32_t ready = count_backend_ready_waiters_locked(s);
    if (ready == 0) {
        return;
    }
    bool imm = (s->gate_burst_us == 0) ||
               r->is_flush_cmd ||
               (s->vc.outstanding >= s->guest_qd);
    fast_schedule_jump_locked(s, imm);
}

/* Jump virtual time directly to the next simulated completion without host sleeping! */
static void fast_jump_step_locked(SCSIHddSimBase *s)
{
    if (!s->hds || has_uncommitted_write_payloads_locked(s)) {
        return;
    }
    uint32_t ready_before = count_backend_ready_waiters_locked(s);
    if (ready_before == 0) {
        s->vc.burst_start_ns = 0;
        return;
    }

    uint32_t completed_before = (uint32_t)s->total_completed_ios;
    uint32_t guard_steps = 0;

    while ((uint32_t)s->total_completed_ios == completed_before &&
           !has_uncommitted_write_payloads_locked(s) &&
           count_backend_ready_waiters_locked(s) > 0 &&
           guard_steps++ < 4096U) {
        hds_ns_t nx = hds_next_event(s->hds);
        if (nx == HDS_NEVER) {
            break;
        }
        if (nx > s->vc.v_now) {
            s->vc.v_skip_ns += (nx - s->vc.v_now);
            s->vc.v_now = nx;
        }
        hds_advance(s->hds, s->vc.v_now);
    }

    /* Advance tiny SDB FIS co-completion window (e.g. 10 us) for combined multi-tag passes */
    uint64_t coal_ns = (uint64_t)s->coalesce_us * 1000ULL;
    if (coal_ns > 0) {
        hds_ns_t v1 = s->vc.v_now + coal_ns;
        hds_advance(s->hds, v1);
        s->vc.think_credit_ns = coal_ns;
        s->vc.v_now = v1;
    }
    s->vc.n_skips++;
    s->vc.burst_start_ns = 0;
    s->vc.g_anchor_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!has_uncommitted_write_payloads_locked(s) &&
        count_backend_ready_waiters_locked(s) > 0 && s->vc.gate_timer) {
        int64_t react_dl = s->vc.g_anchor_ns + (int64_t)s->gate_react_us * 1000LL;
        timer_mod_ns(s->vc.gate_timer, react_dl);
    }
}

static void fast_jump_bh_cb(void *opaque)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    qemu_mutex_lock(&s->lock);
    s->vc.jump_bh_scheduled = false;
    fast_jump_step_locked(s);
    qemu_mutex_unlock(&s->lock);
    hddsim_common_flush_deferred_unlocked();
}

static void fast_gate_timer_cb(void *opaque)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    qemu_mutex_lock(&s->lock);
    fast_jump_step_locked(s);
    qemu_mutex_unlock(&s->lock);
    hddsim_common_flush_deferred_unlocked();
}

static void fast_attach_ctx(SCSIHddSimBase *s, AioContext *ctx)
{
    s->vc.gate_timer = aio_timer_new(ctx, QEMU_CLOCK_VIRTUAL, SCALE_NS,
                                     fast_gate_timer_cb, s);
    s->vc.jump_bh = aio_bh_new(ctx, fast_jump_bh_cb, s);
    if (!has_uncommitted_write_payloads_locked(s) &&
        count_backend_ready_waiters_locked(s) > 0) {
        fast_schedule_jump_locked(s, false);
    }
}

static void fast_detach_ctx(SCSIHddSimBase *s)
{
    if (s->vc.gate_timer) {
        timer_free(s->vc.gate_timer);
        s->vc.gate_timer = NULL;
    }
    if (s->vc.jump_bh) {
        qemu_bh_delete(s->vc.jump_bh);
        s->vc.jump_bh = NULL;
        s->vc.jump_bh_scheduled = false;
    }
}

static const HddSimModeOps fast_mode_ops = {
    .query_now_locked        = fast_query_now_locked,
    .after_submit_locked     = fast_after_submit_locked,
    .on_backend_ready_locked = fast_on_backend_ready_locked,
    .attach_ctx              = fast_attach_ctx,
    .detach_ctx              = fast_detach_ctx,
};

static void scsi_hddsim_fast_realize(SCSIDevice *dev, Error **errp)
{
    SCSIHddSimFastState *s = SCSI_HDDSIM_FAST(dev);
    /* If drive= was omitted, default automatically to pure-DRAM backing (ram=on)! */
    if (!s->base.qdev.conf.blk) {
        s->base.use_ram = true;
    }
    hddsim_common_realize(&s->base, &fast_mode_ops, true, errp);
}

static void scsi_hddsim_fast_unrealize(SCSIDevice *dev)
{
    SCSIHddSimFastState *s = SCSI_HDDSIM_FAST(dev);
    hddsim_common_unrealize(&s->base);
}

static void scsi_hddsim_fast_reset(DeviceState *dev)
{
    SCSIHddSimFastState *s = SCSI_HDDSIM_FAST(dev);
    hddsim_common_reset(&s->base);
}

static const Property scsi_hddsim_fast_properties[] = {
    DEFINE_PROP_DRIVE_IOTHREAD("drive", SCSIHddSimFastState, base.qdev.conf.blk),
    DEFINE_BLOCK_PROPERTIES_BASE(SCSIHddSimFastState, base.qdev.conf),
    DEFINE_PROP_BOOL("ram", SCSIHddSimFastState, base.use_ram, false),
    DEFINE_PROP_UINT32("nr_zones", SCSIHddSimFastState, base.nr_zones, 256),
    DEFINE_PROP_UINT32("pmr_zones", SCSIHddSimFastState, base.pmr_zones, 16),
    DEFINE_PROP_UINT32("zone_size_mb", SCSIHddSimFastState, base.zone_size_mb, 256),
    DEFINE_PROP_UINT32("max_open_zones", SCSIHddSimFastState, base.max_open_zones, 128),
    DEFINE_PROP_UINT32("ncq_depth", SCSIHddSimFastState, base.ncq_depth, 32),
    DEFINE_PROP_UINT32("guest_qd", SCSIHddSimFastState, base.guest_qd, 32),
    DEFINE_PROP_UINT32("gate_burst_us", SCSIHddSimFastState, base.gate_burst_us, 180),
    DEFINE_PROP_UINT32("gate_react_us", SCSIHddSimFastState, base.gate_react_us, 250),
    DEFINE_PROP_UINT32("coalesce_us", SCSIHddSimFastState, base.coalesce_us, 10),
    DEFINE_PROP_UINT32("think_cap_ms", SCSIHddSimFastState, base.think_cap_ms, 5000),
    DEFINE_PROP_BOOL("wce", SCSIHddSimFastState, base.wce, true),
    DEFINE_PROP_BOOL("rcd", SCSIHddSimFastState, base.rcd, false),
    DEFINE_PROP_BOOL("urswrz", SCSIHddSimFastState, base.urswrz, true),
    DEFINE_PROP_BOOL("head_profile", SCSIHddSimFastState, base.head_profile, false),
    DEFINE_PROP_UINT64("wwn", SCSIHddSimFastState, base.qdev.wwn, 0),
    DEFINE_PROP_INT32("scsi_version", SCSIHddSimFastState, base.qdev.default_scsi_version, 6),
    DEFINE_PROP_STRING("vendor", SCSIHddSimFastState, base.vendor),
    DEFINE_PROP_STRING("product", SCSIHddSimFastState, base.product),
    DEFINE_PROP_STRING("ver", SCSIHddSimFastState, base.version),
    DEFINE_PROP_STRING("serial", SCSIHddSimFastState, base.serial),
    DEFINE_PROP_STRING("zmeta", SCSIHddSimFastState, base.zmeta_path),
    DEFINE_PROP_STRING("telemetry", SCSIHddSimFastState, base.telemetry_path),
};

static const VMStateDescription vmstate_scsi_hddsim_fast = {
    .name         = "scsi-hddsim-fast",
    .unmigratable = 1,
};

static void scsi_hddsim_fast_class_init(ObjectClass *klass, const void *data)
{
    (void)data;
    DeviceClass *dc = DEVICE_CLASS(klass);
    SCSIDeviceClass *sc = SCSI_DEVICE_CLASS(klass);

    sc->realize   = scsi_hddsim_fast_realize;
    sc->unrealize = scsi_hddsim_fast_unrealize;
    sc->alloc_req = hddsim_common_alloc_req;
    dc->fw_name   = "disk";
    dc->desc      = "HGST HC620 Fast SSD/DRAM ZBC SMR Device with Busy-Time Collector";
    dc->vmsd      = &vmstate_scsi_hddsim_fast;
    device_class_set_legacy_reset(dc, scsi_hddsim_fast_reset);
    device_class_set_props(dc, scsi_hddsim_fast_properties);
}

static const TypeInfo scsi_hddsim_fast_info = {
    .name          = TYPE_SCSI_HDDSIM_FAST,
    .parent        = TYPE_SCSI_DEVICE,
    .instance_size = sizeof(SCSIHddSimFastState),
    .class_init    = scsi_hddsim_fast_class_init,
};

static void scsi_hddsim_fast_register_types(void)
{
    type_register_static(&scsi_hddsim_fast_info);
}

type_init(scsi_hddsim_fast_register_types)
