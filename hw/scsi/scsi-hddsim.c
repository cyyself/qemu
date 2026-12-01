/*
 * QEMU Implementation 1: scsi-hddsim
 * Real-Time Physics-Accurate ZBC Host-Managed SMR HDD Emulator (HGST Ultrastar DC HC620)
 *
 * Paces every SCSI command (READ, WRITE, FUA, SYNCHRONIZE CACHE, ZBC_IN, ZBC_OUT)
 * in real virtual-clock time via QEMUTimer + libhddsim so guest filesystems and
 * workloads experience the exact real-time latency, queue scheduling, and ZBR
 * throughput of the real HSH721414ALE6M0 hardware.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "hddsim-common.h"

#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"

#define TYPE_SCSI_HDDSIM "scsi-hddsim"
OBJECT_DECLARE_SIMPLE_TYPE(SCSIHddSimState, SCSI_HDDSIM)

struct SCSIHddSimState {
    SCSIHddSimBase base;
};

static hds_ns_t rt_query_now_locked(SCSIHddSimBase *s)
{
    (void)s;
    int64_t v = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    return (v > 0) ? (hds_ns_t)v : 1ULL;
}

static void rt_rearm_timer_locked(SCSIHddSimBase *s)
{
    if (!s->sim_timer || !s->hds) {
        return;
    }
    hds_ns_t nxt = hds_next_event(s->hds);
    if (nxt == HDS_NEVER) {
        timer_del(s->sim_timer);
    } else {
        timer_mod_ns(s->sim_timer, (int64_t)nxt);
    }
}

static void rt_after_submit_locked(SCSIHddSimBase *s)
{
    rt_rearm_timer_locked(s);
}

static void rt_on_backend_ready_locked(SCSIHddSimBase *s, SCSIHddSimReq *r)
{
    (void)r;
    rt_rearm_timer_locked(s);
}

static void rt_timer_cb(void *opaque)
{
    SCSIHddSimBase *s = (SCSIHddSimBase *)opaque;
    qemu_mutex_lock(&s->lock);
    if (s->hds) {
        hds_ns_t now = rt_query_now_locked(s);
        hds_advance(s->hds, now);
        rt_rearm_timer_locked(s);
    }
    qemu_mutex_unlock(&s->lock);
    hddsim_common_flush_deferred_unlocked();
}

static void rt_attach_ctx(SCSIHddSimBase *s, AioContext *ctx)
{
    s->sim_timer = aio_timer_new(ctx, QEMU_CLOCK_VIRTUAL, SCALE_NS,
                                 rt_timer_cb, s);
    rt_rearm_timer_locked(s);
}

static void rt_detach_ctx(SCSIHddSimBase *s)
{
    if (s->sim_timer) {
        timer_free(s->sim_timer);
        s->sim_timer = NULL;
    }
}

static const HddSimModeOps rt_mode_ops = {
    .query_now_locked        = rt_query_now_locked,
    .after_submit_locked     = rt_after_submit_locked,
    .on_backend_ready_locked = rt_on_backend_ready_locked,
    .attach_ctx              = rt_attach_ctx,
    .detach_ctx              = rt_detach_ctx,
};

static void scsi_hddsim_realize(SCSIDevice *dev, Error **errp)
{
    SCSIHddSimState *s = SCSI_HDDSIM(dev);
    hddsim_common_realize(&s->base, &rt_mode_ops, false, errp);
}

static void scsi_hddsim_unrealize(SCSIDevice *dev)
{
    SCSIHddSimState *s = SCSI_HDDSIM(dev);
    hddsim_common_unrealize(&s->base);
}

static void scsi_hddsim_reset(DeviceState *dev)
{
    SCSIHddSimState *s = SCSI_HDDSIM(dev);
    hddsim_common_reset(&s->base);
}

static const Property scsi_hddsim_properties[] = {
    DEFINE_PROP_DRIVE_IOTHREAD("drive", SCSIHddSimState, base.qdev.conf.blk),
    DEFINE_BLOCK_PROPERTIES_BASE(SCSIHddSimState, base.qdev.conf),
    DEFINE_PROP_BOOL("ram", SCSIHddSimState, base.use_ram, false),
    DEFINE_PROP_UINT32("nr_zones", SCSIHddSimState, base.nr_zones, 256),
    DEFINE_PROP_UINT32("pmr_zones", SCSIHddSimState, base.pmr_zones, 16),
    DEFINE_PROP_UINT32("zone_size_mb", SCSIHddSimState, base.zone_size_mb, 256),
    DEFINE_PROP_UINT32("max_open_zones", SCSIHddSimState, base.max_open_zones, 128),
    DEFINE_PROP_UINT32("ncq_depth", SCSIHddSimState, base.ncq_depth, 32),
    DEFINE_PROP_BOOL("wce", SCSIHddSimState, base.wce, true),
    DEFINE_PROP_BOOL("rcd", SCSIHddSimState, base.rcd, false),
    DEFINE_PROP_BOOL("urswrz", SCSIHddSimState, base.urswrz, true),
    DEFINE_PROP_BOOL("head_profile", SCSIHddSimState, base.head_profile, false),
    DEFINE_PROP_UINT64("wwn", SCSIHddSimState, base.qdev.wwn, 0),
    DEFINE_PROP_INT32("scsi_version", SCSIHddSimState, base.qdev.default_scsi_version, 6),
    DEFINE_PROP_STRING("vendor", SCSIHddSimState, base.vendor),
    DEFINE_PROP_STRING("product", SCSIHddSimState, base.product),
    DEFINE_PROP_STRING("ver", SCSIHddSimState, base.version),
    DEFINE_PROP_STRING("serial", SCSIHddSimState, base.serial),
    DEFINE_PROP_STRING("zmeta", SCSIHddSimState, base.zmeta_path),
    DEFINE_PROP_STRING("telemetry", SCSIHddSimState, base.telemetry_path),
};

static const VMStateDescription vmstate_scsi_hddsim = {
    .name         = "scsi-hddsim",
    .unmigratable = 1,
};

static void scsi_hddsim_class_init(ObjectClass *klass, const void *data)
{
    (void)data;
    DeviceClass *dc = DEVICE_CLASS(klass);
    SCSIDeviceClass *sc = SCSI_DEVICE_CLASS(klass);

    sc->realize   = scsi_hddsim_realize;
    sc->unrealize = scsi_hddsim_unrealize;
    sc->alloc_req = hddsim_common_alloc_req;
    dc->fw_name   = "disk";
    dc->desc      = "HGST HC620 Real-Time Physics-Accurate ZBC SMR HDD";
    dc->vmsd      = &vmstate_scsi_hddsim;
    device_class_set_legacy_reset(dc, scsi_hddsim_reset);
    device_class_set_props(dc, scsi_hddsim_properties);
}

static const TypeInfo scsi_hddsim_info = {
    .name          = TYPE_SCSI_HDDSIM,
    .parent        = TYPE_SCSI_DEVICE,
    .instance_size = sizeof(SCSIHddSimState),
    .class_init    = scsi_hddsim_class_init,
};

static void scsi_hddsim_register_types(void)
{
    type_register_static(&scsi_hddsim_info);
}

type_init(scsi_hddsim_register_types)
