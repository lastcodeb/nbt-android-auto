/* nbt_carplay: the iPhone on the car's USB port (QNX usbdi), as nbt_carplay_probe found it on the car (2026-11-23).
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Valentin Radu
 *
 * 1. wait for an Apple device; attach to one of its interfaces (the stock iPod stack may hold others)
 * 2. if no configuration has both the USB multiplexor (ff/fe/02) and CDC NCM (02/0d): vendor request 0x52 (IN, value
 *    0, index 4, 1 byte); the iPhone re-connects with more configurations (iPhone 15 Pro Max: 6; the 6th = PTP +
 *    Apple Mobile Device + Apple USB Ethernet + NCM)
 * 3. select that configuration. The USB stack reported its interfaces only to the next connection on the car (the
 *    probe had to be run again): when they do not come within 3 s, connect to the USB stack again
 * 4. attach to the multiplexor's interface and open its pipes there (through another interface's attachment every
 *    transfer failed with ENOENT); attach to the first NCM function's data interface, select its alternate setting 1
 *    and open its bulk pipes; the MAC address: the NCM function's iMACAddress string
 * Transfers wait for their completion callback (usbd_io returns at once). An unplug is seen by the removal callback.
 *
 * The car's own iPod handlers: for every Apple device vdev-medialaunch starts "io-fs-media -dipod,transport=usb:
 * busno=B:devno=D..." and "io-audio -dipod busno=B,devno=D,..." (umass-enum.cfg, car 2026-11-24). With the iPhone
 * plugged in at boot they hold all three interfaces of its configuration 2 ("Resource busy"), so not even the CarPlay
 * request can go out; plugged in later, interface 2 stays free. When nothing can be attached, the two handlers of this
 * one device are ended (pidin arg, SIGTERM, then SIGKILL) and the attachment is tried again. After the CarPlay request
 * the iPhone re-connects and the launcher starts new handlers, which leave the multiplexor and NCM interfaces to us
 * (as on every run so far).
 *
 * Wireless (--wireless, docs/WIRELESS-BRIDGE.md): instead of an iPhone the bridge board's USB gadget 1d6b:0104, one
 * configuration with one NCM function and nothing else; its NCM function is opened the same way.
 */
#include <sys/usbdi.h>
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "cp.h"
#include "cp_clock.h"
#include "cp_shutdown.h"
#include "cp_usb.h"

#define APPLE 0x05ac
#define BRIDGE_VENDOR 0x1d6b   /* the board's gadget (Linux Foundation, multifunction composite gadget) */
#define BRIDGE_PRODUCT 0x0104

/* How long usb_close waits for the completion of one aborted transfer, per pipe and round. Not a deadline for the close:
 * what is still not complete after the rounds keeps the connection open (see usb_close). Tests shorten it. */
#ifndef CP_USB_ABORT_WAIT_MS
#define CP_USB_ABORT_WAIT_MS 2000
#endif

static pthread_mutex_t g_m = PTHREAD_MUTEX_INITIALIZER;
static usbd_device_instance_t g_inst[64];
static unsigned g_count;
static unsigned g_devno = 0xffff, g_path = 0xffff;
static unsigned g_cfg;         /* the configuration of the session (valid once g_armed; under g_m) */
static volatile int g_gone;
static volatile int g_armed;   /* the iPhone is set up: from now on its removal is an unplug */
static int g_quiet;            /* attach failures not logged (while trying again) */

static void inserted(struct usbd_connection* c, usbd_device_instance_t* d)
{
    (void)c;
    pthread_mutex_lock(&g_m);
    if (g_count < sizeof(g_inst) / sizeof(g_inst[0]))
        g_inst[g_count++] = *d;
    pthread_mutex_unlock(&g_m);
    say("usb: %04x:%04x device %u configuration %u interface %u", (unsigned)d->ident.vendor,
        (unsigned)d->ident.device, (unsigned)d->devno, (unsigned)d->config, (unsigned)d->iface);
}

/* Is a removal the unplug of the iPhone? Only that of an interface of the configuration the session runs on: after the
 * configuration change the stack also reports the OLD configuration's interfaces gone, which can be after the session
 * is armed (the stack's reports about the old configuration come at times of its own, seen on a car: configuration 1
 * instances after "select configuration 6: OK"). An unplug removes the session's own interfaces too. */
static void removed(struct usbd_connection* c, usbd_device_instance_t* d)
{
    int unplug = 0;
    (void)c;
    pthread_mutex_lock(&g_m);
    /* not while setting it up: after the CarPlay request and the configuration change it re-connects (car
     * 2026-11-23: that removal was taken as an unplug and everything stopped) */
    if (g_armed && d->devno == g_devno && d->path == g_path && d->config == g_cfg && !g_gone) {
        g_gone = 1;
        unplug = 1;
    }
    pthread_mutex_unlock(&g_m);
    if (unplug)
        say("usb: the iPhone was unplugged");
}

int usb_gone(void)
{
    int g;
    pthread_mutex_lock(&g_m);
    g = g_gone;
    pthread_mutex_unlock(&g_m);
    return g;
}

/* ---- what native_service may assume about our USB resources (cp_shutdown.h): the state file ---- */

static const char* g_owner_path;   /* 0: not supervised, nothing is written */
static int g_owner_required;       /* the file could not be written: no connection is made */
static pthread_mutex_t g_om = PTHREAD_MUTEX_INITIALIZER;

/* "<state> <pid>", replaced as a whole. 0 = written. */
static int owner_mark(int state)
{
    char tmp[300], text[48];
    FILE* f;
    int r = 0;
    pthread_mutex_lock(&g_om);
    if (g_owner_path) {
        snprintf(tmp, sizeof(tmp), "%s.%ld", g_owner_path, (long)getpid());
        snprintf(text, sizeof(text), "%s %ld\n", cp_usb_state_name(state), (long)getpid());
        f = fopen(tmp, "w");
        if (!f)
            r = -1;
        else {
            if (fputs(text, f) < 0 || fflush(f))
                r = -1;
            if (fclose(f))
                r = -1;
            if (!r && rename(tmp, g_owner_path))
                r = -1;
            if (r)
                unlink(tmp);
            else
                chmod(g_owner_path, 0644);
        }
    }
    pthread_mutex_unlock(&g_om);
    if (r)
        say("usb: the state file %s could not be written", g_owner_path);
    return r;
}

int usb_set_owner_file(const char* path, int required)
{
    g_owner_path = path;
    g_owner_required = required;
    return path ? owner_mark(CP_USB_NONE) : 0;
}

static unsigned count(void)
{
    unsigned n;
    pthread_mutex_lock(&g_m);
    n = g_count;
    pthread_mutex_unlock(&g_m);
    return n;
}

static int connect_stack(struct usb* u)
{
    usbd_connect_parm_t parm;
    static usbd_funcs_t funcs;
    static usbd_device_ident_t ident;
    int rc;
    memset(&parm, 0, sizeof(parm));
    memset(&funcs, 0, sizeof(funcs));
    ident.vendor = g_opt.wireless ? BRIDGE_VENDOR : APPLE;
    ident.device = ident.dclass = ident.subclass = ident.protocol = USBD_CONNECT_WILDCARD;
    if (g_opt.wireless)
        ident.device = BRIDGE_PRODUCT;
    funcs.nentries = _USBDI_NFUNCS;
    funcs.insertion = inserted;
    funcs.removal = removed;
    parm.vusb = USB_VERSION;
    parm.vusbd = USBD_VERSION;
    parm.ident = &ident;
    parm.funcs = &funcs;
    parm.connect_wait = 1;
    pthread_mutex_lock(&g_m);
    g_count = 0;
    pthread_mutex_unlock(&g_m);
    rc = usbd_connect(&parm, &u->conn);
    if (rc != EOK) {
        say("usb: connection to the USB stack failed: %s", strerror(rc));
        u->conn = 0;
        return -1;
    }
    return 0;
}

/* the connection is over: its pipes go with it (usbd_disconnect), after usb_close has seen to the transfers */
static void drop_conn(struct usb* u)
{
    struct usbd_connection* c = u->conn;
    u->conn = 0;
    if (c)
        usbd_disconnect(c);
}

/* more than `after` instances within `seconds`, then 1 s for the rest */
static int wait_for(unsigned after, unsigned seconds)
{
    unsigned t;
    for (t = 0; t < seconds * 10 && !CP_STOPPING(); ++t) {
        if (count() > after) {
            sleep(1);
            return 0;
        }
        usleep(100000);
    }
    return -1;
}

/* has an instance of configuration cfg, interface ifc been reported at index `first` or later? */
static int reported(unsigned first, unsigned cfg, unsigned ifc)
{
    unsigned i;
    int found = 0;
    pthread_mutex_lock(&g_m);
    for (i = first; i < g_count && !found; ++i)
        found = g_inst[i].config == cfg && g_inst[i].iface == ifc;
    pthread_mutex_unlock(&g_m);
    return found;
}

/* like wait_for, but only for an instance of configuration cfg / interface ifc: after a configuration change the stack
 * also reports the interfaces of the OLD configuration (seen on a car: "select configuration 6: OK",
 * then an instance of configuration 1), which wait_for takes as the new ones. Same polling, same time budget. */
static int wait_for_instance(unsigned first, unsigned cfg, unsigned ifc, unsigned seconds)
{
    unsigned t;
    for (t = 0; t < seconds * 10 && !CP_STOPPING(); ++t) {
        if (reported(first, cfg, ifc)) {
            sleep(1);
            return 0;
        }
        usleep(100000);
    }
    return -1;
}

/* one line: what was reported (configuration/interface) from index `first` on, when the expected one is missing */
static void log_reported(unsigned first, unsigned cfg, unsigned ifc)
{
    char list[256];
    size_t len = 0;
    unsigned i, n;
    list[0] = 0;
    pthread_mutex_lock(&g_m);
    n = g_count;
    for (i = first; i < n && len + 12 < sizeof(list); ++i)
        len += (size_t)snprintf(list + len, sizeof(list) - len, " %u/%u", (unsigned)g_inst[i].config,
                                (unsigned)g_inst[i].iface);
    pthread_mutex_unlock(&g_m);
    say("usb: configuration %u interface %u not reported; reported (configuration/interface):%s", cfg, ifc,
        list[0] ? list : " none");
}

/* the first instance (from `first` on) matching cfg / ifc (any: ~0u) we can attach to */
static struct usbd_device* attach(struct usb* u, unsigned first, unsigned cfg, unsigned ifc, usbd_device_instance_t* used)
{
    unsigned i;
    const unsigned n = count();
    for (i = first; i < n; ++i) {
        struct usbd_device* dev = 0;
        usbd_device_instance_t inst;
        int rc;
        pthread_mutex_lock(&g_m);
        inst = g_inst[i];
        pthread_mutex_unlock(&g_m);
        if ((cfg != ~0u && inst.config != cfg) || (ifc != ~0u && inst.iface != ifc))
            continue;
        rc = usbd_attach(u->conn, &inst, 0, &dev);
        if (rc == EOK) {
            if (used)
                *used = inst;
            pthread_mutex_lock(&g_m);
            g_devno = inst.devno;
            g_path = inst.path;
            pthread_mutex_unlock(&g_m);
            return dev;
        }
        if (!g_quiet)
            say("usb: attach to configuration %u interface %u: %s", (unsigned)inst.config, (unsigned)inst.iface,
            strerror(rc));
    }
    return 0;
}

/* the number after "key" in s (0 if not there) */
static int number_after(const char* s, const char* key, unsigned* v)
{
    const char* p = strstr(s, key);
    return p && sscanf(p + strlen(key), "%u", v) == 1;
}

/* end the car's iPod handlers of this bus / device: number of processes ended */
static int end_ipod_handlers(unsigned bus, unsigned devno)
{
    FILE* f = popen("pidin arg", "r");
    char line[1024];
    pid_t pids[8];
    int n = 0, i, t;
    if (!f) {
        say("usb: pidin did not run");
        return 0;
    }
    while (fgets(line, sizeof(line), f) && n < 8) {
        unsigned pid, b, d;
        if (!strstr(line, "-dipod") || sscanf(line, "%u", &pid) != 1 || !number_after(line, "busno=", &b) ||
            !number_after(line, "devno=", &d) || b != bus || d != devno || (pid_t)pid == getpid())
            continue;
        line[strcspn(line, "\n")] = 0;
        say("usb: ending the car's iPod handler: %.160s", line);
        pids[n++] = (pid_t)pid;
        kill((pid_t)pid, SIGTERM);
    }
    pclose(f);
    for (t = 0; t < 30 && n; ++t) {   /* up to 3 s, then SIGKILL */
        int alive = 0;
        for (i = 0; i < n; ++i)
            alive |= kill(pids[i], 0) == 0;
        if (!alive)
            break;
        usleep(100000);
    }
    for (i = 0; i < n; ++i)
        if (kill(pids[i], 0) == 0) {
            say("usb: process %d still there: SIGKILL", (int)pids[i]);
            kill(pids[i], SIGKILL);
        }
    return n;
}

static int carplay_request(struct usbd_device* dev)
{
    struct usbd_desc_node* node;
    usbd_descriptors_t* d = usbd_parse_descriptors(dev, 0, USB_DESC_DEVICE, 0, &node);
    struct usbd_pipe* pipe = 0;
    struct usbd_urb* urb = usbd_alloc_urb(0);
    unsigned char* buf = (unsigned char*)usbd_alloc(8);
    _Uint32t status = 0, actual = 0;
    int rc = -1;
    if (!d || !urb || !buf || usbd_open_pipe(dev, d, &pipe) != EOK) {
        say("usb: no control pipe");
        goto out;
    }
    memset(buf, 0, 8);
    usbd_setup_vendor(urb, URB_DIR_IN | URB_SHORT_XFER_OK, 0x52, USB_TYPE_VENDOR | USB_RECIPIENT_DEVICE | USB_DIRECTION_HOST,
                      0, 4, buf, 1);
    rc = usbd_io(urb, pipe, 0, 0, 1000);
    usbd_urb_status(urb, &status, &actual);
    say("usb: CarPlay request (vendor 0x52): result %d, %u byte(s) back", rc, (unsigned)actual);
out:
    if (pipe)
        usbd_close_pipe(pipe);
    if (urb)
        usbd_free_urb(urb);
    if (buf)
        usbd_free(buf);
    return rc;
}

/* the highest configuration with the multiplexor and NCM: its number, the multiplexor's interface, the first NCM
 * function's control and data interfaces */
static int find_carplay(struct usb* u, struct usbd_device* dev)
{
    struct usbd_desc_node* node;
    unsigned cfg, ifc, found = 0;
    for (cfg = 1; cfg <= 16; ++cfg) {
        unsigned mux = 99, ctrl = 99, data = 99;
        if (!usbd_configuration_descriptor(dev, (unsigned char)cfg, &node))
            continue;
        for (ifc = 0; ifc < 16; ++ifc) {
            usbd_interface_descriptor_t* i = usbd_interface_descriptor(dev, (unsigned char)cfg, (unsigned char)ifc, 0, &node);
            if (!i)
                continue;
            if (i->bInterfaceClass == 0xff && i->bInterfaceSubClass == 0xfe && i->bInterfaceProtocol == 0x02)
                mux = ifc;
            if (i->bInterfaceClass == 0x02 && i->bInterfaceSubClass == 0x0d && ctrl == 99)
                ctrl = ifc;
            if (i->bInterfaceClass == 0x0a && ctrl != 99 && data == 99 && ifc == ctrl + 1)
                data = ifc;
        }
        if (mux != 99 && ctrl != 99 && data != 99) {
            u->cfg = cfg;
            u->mux_ifc = mux;
            u->ncm_ctrl = ctrl;
            u->ncm_data = data;
            found = 1;
        }
    }
    return found ? 0 : -1;
}

/* the bridge board: the first configuration with an NCM function, its control and data interfaces */
static int find_ncm(struct usb* u, struct usbd_device* dev)
{
    struct usbd_desc_node* node;
    unsigned cfg, ifc;
    for (cfg = 1; cfg <= 4; ++cfg) {
        unsigned ctrl = 99, data = 99;
        if (!usbd_configuration_descriptor(dev, (unsigned char)cfg, &node))
            continue;
        for (ifc = 0; ifc < 8; ++ifc) {
            usbd_interface_descriptor_t* i = usbd_interface_descriptor(dev, (unsigned char)cfg, (unsigned char)ifc, 0, &node);
            if (!i)
                continue;
            if (i->bInterfaceClass == 0x02 && i->bInterfaceSubClass == 0x0d && ctrl == 99)
                ctrl = ifc;
            if (i->bInterfaceClass == 0x0a && ctrl != 99 && data == 99 && ifc == ctrl + 1)
                data = ifc;
        }
        if (ctrl != 99 && data != 99) {
            u->cfg = cfg;
            u->ncm_ctrl = ctrl;
            u->ncm_data = data;
            return 0;
        }
    }
    return -1;
}

/* the bulk endpoints of an interface's alternate setting into p_in / p_out */
static int open_bulk(struct usbd_device* dev, unsigned cfg, unsigned ifc, unsigned alt, struct usb_pipe* p_in,
                     struct usb_pipe* p_out, unsigned size)
{
    struct usbd_desc_node *in_node, *ep_node;
    usbd_descriptors_t *e, *bin = 0, *bout = 0;
    int k, rc;
    if (!usbd_interface_descriptor(dev, (unsigned char)cfg, (unsigned char)ifc, (unsigned char)alt, &in_node))
        return -1;
    for (k = 0; (e = usbd_parse_descriptors(dev, in_node, USB_DESC_ENDPOINT, k, &ep_node)) != 0; ++k)
        if ((e->endpoint.bmAttributes & 3) == 2) {
            if (e->endpoint.bEndpointAddress & 0x80)
                bin = e;
            else
                bout = e;
        }
    if (!bin || !bout) {
        say("usb: interface %u alternate %u has no bulk pipes", ifc, alt);
        return -1;
    }
    rc = usbd_open_pipe(dev, bin, &p_in->pipe);
    if (rc == EOK)
        rc = usbd_open_pipe(dev, bout, &p_out->pipe);
    say("usb: interface %u pipes %02x in / %02x out: %s", ifc, bin->endpoint.bEndpointAddress,
        bout->endpoint.bEndpointAddress, rc == EOK ? "open" : strerror(rc));
    if (rc != EOK)
        return -1;
    p_in->in = 1;
    p_out->in = 0;
    p_in->size = p_out->size = size;
    p_in->urb = usbd_alloc_urb(0);
    p_out->urb = usbd_alloc_urb(0);
    p_in->buf = (unsigned char*)usbd_alloc(size);
    p_out->buf = (unsigned char*)usbd_alloc(size);
    pthread_mutex_init(&p_in->m, 0);
    cond_init_mono(&p_in->c);   /* wait_done waits on CLOCK_MONOTONIC */
    pthread_mutex_init(&p_out->m, 0);
    cond_init_mono(&p_out->c);
    return p_in->urb && p_out->urb && p_in->buf && p_out->buf ? 0 : -1;
}

/* a class request to the NCM control interface (bmRequestType a1 in / 21 out) on the default pipe: bytes moved, -1 */
static int ncm_request(struct usbd_device* dev, int in, unsigned request, unsigned value, unsigned index,
                       unsigned char* data, unsigned n)
{
    struct usbd_desc_node* node;
    usbd_descriptors_t* d = usbd_parse_descriptors(dev, 0, USB_DESC_DEVICE, 0, &node);
    struct usbd_pipe* pipe = 0;
    struct usbd_urb* urb = usbd_alloc_urb(0);
    unsigned char* buf = (unsigned char*)usbd_alloc(n ? n : 1);
    _Uint32t status = 0, actual = 0;
    int rc = -1;
    if (CP_STOPPING() || !d || !urb || !buf || usbd_open_pipe(dev, d, &pipe) != EOK)   /* the program is ending: no more requests */
        goto out;
    if (!in && n)
        memcpy(buf, data, n);
    usbd_setup_vendor(urb, in ? URB_DIR_IN | URB_SHORT_XFER_OK : URB_DIR_OUT, (unsigned short)request,
                      in ? 0xa1 : 0x21, (unsigned short)value, (unsigned short)index, buf, n);
    rc = usbd_io(urb, pipe, 0, 0, 1000);
    usbd_urb_status(urb, &status, &actual);
    if (rc == EOK) {
        if (in)
            memcpy(data, buf, actual);
        rc = (int)actual;
    } else {
        say("usb: NCM request %02x: %s, status %08x", request, strerror(rc), (unsigned)status);
        rc = -1;
    }
out:
    if (pipe)
        usbd_close_pipe(pipe);
    if (urb)
        usbd_free_urb(urb);
    if (buf)
        usbd_free(buf);
    return rc;
}

/* NTB parameters (GET_NTB_PARAMETERS 80) logged; the largest NTB the iPhone sends set to 16384 (SET_NTB_INPUT_SIZE
 * 86), the read size known to work on the multiplexor's pipes. Before the data interface's alternate setting 1, as
 * Linux's cdc_ncm. */
static void ncm_parameters(struct usb* u, struct usbd_device* dev)
{
    unsigned char p[28], v[4];
    unsigned in_max = 0;
    const int n = ncm_request(dev, 1, 0x80, 0, u->ncm_ctrl, p, sizeof(p));
    u->ntb_in = 16384;
    if (n >= 28) {
        in_max = get32le(p + 4);
        say("usb: NCM formats %04x, in: max %u, divisor %u, remainder %u, alignment %u; out: max %u, divisor %u, "
            "remainder %u, alignment %u, %u datagrams",
            get16le(p + 2), in_max, get16le(p + 8), get16le(p + 10), get16le(p + 12), get32le(p + 16),
            get16le(p + 20), get16le(p + 22), get16le(p + 24), get16le(p + 26));
    } else
        say("usb: no NCM parameters (%d bytes)", n);
    /* iPhone 17 Air, iOS 27.0.1 (F07, 2026-11-24): without a format chosen it sent blocks "ncmx" / "ncxr" (neither
     * NTB16 nor NTB32), which ncm_input skipped: no frame ever came in. Linux's cdc_ncm chooses the 16 bit format
     * (SET_NTB_FORMAT 84, value 0) whenever the device also offers 32 bit; with it the iPhone sends "NCMH". */
    if (n >= 28 && (get16le(p + 2) & 2))
        say("usb: NCM 16 bit format: %s", ncm_request(dev, 0, 0x84, 0, u->ncm_ctrl, v, 0) >= 0 ? "set" : "not set");
    if (in_max && in_max < u->ntb_in)
        u->ntb_in = in_max;
    put32le(v, u->ntb_in);
    say("usb: NCM input size %u: %s", u->ntb_in, ncm_request(dev, 0, 0x86, 0, u->ncm_ctrl, v, 4) >= 0 ? "set" : "not set");
}

/* the NCM control interface's interrupt endpoint (notifications), if it can be had: only read and logged */
static void ncm_notifications(struct usb* u)
{
    struct usbd_desc_node *in_node, *ep_node;
    usbd_descriptors_t* e;
    int k, rc;
    if (!u->ncm_ctrl_dev)
        u->ncm_ctrl_dev = attach(u, 0, u->cfg, u->ncm_ctrl, 0);
    if (!u->ncm_ctrl_dev ||
        !usbd_interface_descriptor(u->ncm_ctrl_dev, (unsigned char)u->cfg, (unsigned char)u->ncm_ctrl, 0, &in_node))
        return;
    for (k = 0; (e = usbd_parse_descriptors(u->ncm_ctrl_dev, in_node, USB_DESC_ENDPOINT, k, &ep_node)) != 0; ++k)
        if ((e->endpoint.bmAttributes & 3) == 3 && (e->endpoint.bEndpointAddress & 0x80))
            break;
    if (!e)
        return;
    rc = usbd_open_pipe(u->ncm_ctrl_dev, e, &u->ncm_int.pipe);
    say("usb: NCM notifications %02x: %s", e->endpoint.bEndpointAddress, rc == EOK ? "open" : strerror(rc));
    if (rc != EOK)
        return;
    u->ncm_int.in = u->ncm_int.interrupt = 1;
    u->ncm_int.size = 64;
    u->ncm_int.urb = usbd_alloc_urb(0);
    u->ncm_int.buf = (unsigned char*)usbd_alloc(64);
    pthread_mutex_init(&u->ncm_int.m, 0);
    cond_init_mono(&u->ncm_int.c);
    u->have_int = u->ncm_int.urb && u->ncm_int.buf;
}

/* the NCM function's MAC address: the CDC Ethernet functional descriptor (24 / 0F) of its control interface names a
 * string of 12 hex digits */
static void read_mac(struct usb* u, struct usbd_device* dev)
{
    struct usbd_desc_node *ifc_node, *node;
    usbd_descriptors_t* d;
    int k;
    if (!usbd_interface_descriptor(dev, (unsigned char)u->cfg, (unsigned char)u->ncm_ctrl, 0, &ifc_node))
        return;
    for (k = 0; (d = usbd_parse_descriptors(dev, ifc_node, 0x24, k, &node)) != 0; ++k) {
        const unsigned char* b = (const unsigned char*)d;
        const char* s;
        unsigned i, v;
        if (b[0] < 4 || b[2] != 0x0f || !b[3])
            continue;
        s = usbd_string(dev, b[3], 0);
        if (!s || strlen(s) < 12)
            break;
        for (i = 0; i < 6; ++i) {
            if (sscanf(s + 2 * i, "%2x", &v) != 1)
                return;
            u->mac[i] = (unsigned char)v;
        }
        u->have_mac = 1;
        say("usb: NCM MAC address %s", s);
        return;
    }
    say("usb: no NCM MAC address in the descriptors");
}

/* the NCM data interface's alternate setting 1 and its pipes, our MAC address; the device is ours from now on */
static int ncm_open(struct usb* u)
{
    int rc;
    u->ncm_alt = 1;
    rc = usbd_select_interface(u->ncm_dev, (unsigned char)u->ncm_data, (unsigned char)u->ncm_alt);
    say("usb: NCM data interface %u alternate %u: %s", u->ncm_data, u->ncm_alt, rc == EOK ? "OK" : strerror(rc));
    if (rc != EOK || open_bulk(u->ncm_dev, u->cfg, u->ncm_data, u->ncm_alt, &u->ncm_in, &u->ncm_out, u->ntb_in + 2048))
        return -1;
    if (!u->have_mac) {   /* our own, locally administered */
        cp_random(u->mac, 6);
        u->mac[0] = (unsigned char)((u->mac[0] & 0xfe) | 0x02);
    }
    pthread_mutex_lock(&g_m);
    g_cfg = u->cfg;
    g_armed = 1;
    pthread_mutex_unlock(&g_m);
    return 0;
}

static int usb_open_bridge(struct usb* u, unsigned wait_s)
{
    struct usbd_device* dev = 0;
    usbd_device_instance_t used;
    unsigned before, tries;
    int rc;
    say("usb: waiting up to %u s for the bridge board", wait_s);
    if (wait_for(0, wait_s)) {
        say("usb: no bridge board");
        return -1;
    }
    for (tries = 0; tries < 30 && !CP_STOPPING() && !(dev = attach(u, 0, ~0u, ~0u, &used)); ++tries)
        usleep(200000);
    if (!dev) {
        say("usb: every interface of the bridge board is held");
        return -1;
    }
    if (find_ncm(u, dev)) {
        say("usb: the bridge board has no NCM function");
        return -1;
    }
    say("usb: bridge board: configuration %u, NCM interfaces %u / %u", u->cfg, u->ncm_ctrl, u->ncm_data);
    read_mac(u, dev);
    if (used.config != u->cfg) {
        before = count();
        rc = usbd_select_config(dev, (unsigned char)u->cfg);
        say("usb: select configuration %u: %s", u->cfg, rc == EOK ? "OK" : strerror(rc));
        if (wait_for_instance(before, u->cfg, u->ncm_data, 3)) {   /* the NCM data interface of the new configuration */
            log_reported(before, u->cfg, u->ncm_data);
            drop_conn(u);
            dev = 0;
            if (CP_STOPPING() || connect_stack(u) || wait_for_instance(0, u->cfg, u->ncm_data, 5))
                return -1;
        }
    }
    if (dev && used.config == u->cfg && used.iface == u->ncm_data)
        u->ncm_dev = dev;
    else if (dev && used.config == u->cfg && used.iface == u->ncm_ctrl)
        u->ncm_ctrl_dev = dev;
    for (tries = 0; tries < 30 && !CP_STOPPING() && !u->ncm_dev && !(u->ncm_dev = attach(u, 0, u->cfg, u->ncm_data, 0));
         ++tries)
        usleep(200000);
    if (!u->ncm_dev) {
        if (CP_STOPPING())
            say("usb: stopped while waiting for the NCM data interface");
        else
            say("usb: the NCM data interface %u is not there (held by another driver?)", u->ncm_data);
        return -1;
    }
    ncm_parameters(u, u->ncm_dev);
    ncm_notifications(u);
    return ncm_open(u);
}

int usb_open(struct usb* u, unsigned wait_s)
{
    struct usbd_device* dev;
    usbd_device_instance_t used;
    unsigned before, tries;
    int rc;
    memset(u, 0, sizeof(*u));
    /* "owned" is written BEFORE the connection is made, and the program's end is looked at after it: once native_service
     * has asked us to end, it takes "none" in the file as "no USB resources, ever" (cp_shutdown.h) */
    if (owner_mark(CP_USB_OWNED) && g_owner_required)
        return -1;
    if (CP_STOPPING()) {
        owner_mark(CP_USB_NONE);
        return -1;
    }
    if (connect_stack(u))
        return -1;
    if (g_opt.wireless)
        return usb_open_bridge(u, wait_s);
    say("usb: waiting up to %u s for an iPhone", wait_s);
    if (wait_for(0, wait_s)) {
        say("usb: no iPhone");
        return -1;
    }
    if (!(dev = attach(u, 0, ~0u, ~0u, &used))) {   /* held by the car's iPod handlers (plugged in at boot) */
        usbd_device_instance_t first;
        pthread_mutex_lock(&g_m);
        first = g_inst[0];
        pthread_mutex_unlock(&g_m);
        g_quiet = 1;
        if (end_ipod_handlers(first.path, first.devno))
            for (tries = 0; tries < 50 && !CP_STOPPING() && !(dev = attach(u, 0, ~0u, ~0u, &used)); ++tries)
                usleep(100000);
        g_quiet = 0;
        if (!dev) {
            say("usb: every interface of the iPhone is held");
            return -1;
        }
        say("usb: interface %u free now", (unsigned)used.iface);
    }
    if (find_carplay(u, dev)) {   /* not yet: the CarPlay configurations */
        before = count();
        carplay_request(dev);
        usbd_detach(dev);
        if (wait_for(before, 15) || !(dev = attach(u, before, ~0u, ~0u, &used)) || find_carplay(u, dev)) {
            say("usb: no CarPlay configuration (multiplexor + NCM) after the request");
            return -1;
        }
    }
    say("usb: CarPlay configuration %u: multiplexor interface %u, NCM interfaces %u / %u", u->cfg, u->mux_ifc,
        u->ncm_ctrl, u->ncm_data);
    read_mac(u, dev);
    if (used.config != u->cfg) {
        before = count();
        rc = usbd_select_config(dev, (unsigned char)u->cfg);   /* dev stays attached, as in the probe */
        say("usb: select configuration %u: %s", u->cfg, rc == EOK ? "OK" : strerror(rc));
        /* the multiplexor of the NEW configuration, not just any new instance (the stack at times reports the old
         * configuration's interfaces here and the new ones not at all: seen on a car, "the multiplexor interface N is
         * not there" after 6 s) */
        if (wait_for_instance(before, u->cfg, u->mux_ifc, 3)) {   /* not reported to this connection: a new one */
            log_reported(before, u->cfg, u->mux_ifc);
            say("usb: the new interfaces were not reported: connecting to the USB stack again");
            drop_conn(u);
            dev = 0;
            if (CP_STOPPING() || connect_stack(u))
                return -1;
            if (wait_for_instance(0, u->cfg, u->mux_ifc, 5)) {
                log_reported(0, u->cfg, u->mux_ifc);
                if (!count())   /* nothing at all: as before; otherwise the attachment below tries for its own 6 s */
                    return -1;
            }
        }
    }
    /* the first attachment is kept; if it is already one of the interfaces we need, it is used for it */
    if (dev && used.config == u->cfg && used.iface == u->mux_ifc)
        u->mux_dev = dev;
    else if (dev && used.config == u->cfg && used.iface == u->ncm_data)
        u->ncm_dev = dev;
    for (tries = 0; tries < 30 && !CP_STOPPING() && !u->mux_dev && !(u->mux_dev = attach(u, 0, u->cfg, u->mux_ifc, 0));
         ++tries)
        usleep(200000);
    if (!u->mux_dev) {
        if (CP_STOPPING())
            say("usb: stopped while waiting for the multiplexor interface");
        else
            say("usb: the multiplexor interface %u is not there", u->mux_ifc);
        return -1;
    }
    if (open_bulk(u->mux_dev, u->cfg, u->mux_ifc, 0, &u->mux_in, &u->mux_out, 16384))
        return -1;
    for (tries = 0; tries < 30 && !CP_STOPPING() && !u->ncm_dev && !(u->ncm_dev = attach(u, 0, u->cfg, u->ncm_data, 0));
         ++tries)
        usleep(200000);
    if (!u->ncm_dev) {
        if (CP_STOPPING())
            say("usb: stopped while waiting for the NCM data interface");
        else
            say("usb: the NCM data interface %u is not there (held by another driver?)", u->ncm_data);
        return -1;
    }
    ncm_parameters(u, u->mux_dev);
    ncm_notifications(u);
    return ncm_open(u);
}

static void done(struct usbd_urb* urb, struct usbd_pipe* pipe, void* arg)
{
    struct usb_pipe* p = (struct usb_pipe*)arg;
    _Uint32t status = 0, actual = 0;
    (void)pipe;
    usbd_urb_status(urb, &status, &actual);
    pthread_mutex_lock(&p->m);
    p->status = (unsigned)status;
    p->actual = (unsigned)actual;
    p->done = 1;
    pthread_cond_broadcast(&p->c);
    pthread_mutex_unlock(&p->m);
}

static int wait_done(struct usb_pipe* p, unsigned ms)
{
    struct timespec t;
    int r = 0, d;
    /* CLOCK_MONOTONIC (2026-12-03): the car sets its wall clock while running; against CLOCK_REALTIME a jump ended a
     * healthy transfer's wait at once or stretched it */
    deadline_mono(&t, ms);
    pthread_mutex_lock(&p->m);
    while (!p->done && (r == 0 || r == EINTR))
        r = pthread_cond_timedwait(&p->c, &p->m, &t);
    d = p->done;
    pthread_mutex_unlock(&p->m);
    return d;
}

/* Transfers are given to the USB stack WITHOUT a time limit, and the waiting is done here. With a limit the stack
 * (io-usb) keeps a timer inside the transfer's memory; when this program ended while such transfers were still
 * running (three readers with 1 s limits, always), the stack at times kept the timer of a transfer whose memory it
 * had already released and crashed on its next timer tick - and with it the whole head unit restarted (car
 * 2026-11-26 17:32: io-usb core, SIGSEGV in its timer list on an unmapped transfer page). So: no timers in the
 * stack; a read that brings nothing in time stays with the stack and the next call goes on waiting for it; only a
 * write that does not finish is aborted; usb_close() ends everything that is still running before it disconnects. */
/* g_xm: closing, the submission of a transfer (and p->pending) and the count of usb_xfer calls under way. A call that
 * checked g_closing has submitted (p->pending set) before usb_close can set g_closing, so usb_close sees every
 * transfer there is, and no reader starts one after it (before, a reader between its check of the flag and the
 * submission could hand the stack a transfer after usb_close had looked at the pipes: it was then still with the stack
 * when the connection went). usbd_io is called under g_xm; the completion callback only takes p->m, never g_xm. */
static pthread_mutex_t g_xm = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_xc;
static pthread_once_t g_xonce = PTHREAD_ONCE_INIT;
static int g_closing;
static unsigned g_inflight;   /* usb_xfer calls between entry and return */

static void xinit(void)
{
    cond_init_mono(&g_xc);
}

unsigned usb_status(struct usb_pipe* p)
{
    unsigned s;
    pthread_mutex_lock(&p->m);
    s = p->status;
    pthread_mutex_unlock(&p->m);
    return s;
}

static int pipe_done(struct usb_pipe* p)
{
    int d;
    pthread_mutex_lock(&p->m);
    d = p->done;
    pthread_mutex_unlock(&p->m);
    return d;
}

static int closing(void)
{
    int c;
    pthread_mutex_lock(&g_xm);
    c = g_closing;
    pthread_mutex_unlock(&g_xm);
    return c;
}

static void xfer_left(void)
{
    pthread_mutex_lock(&g_xm);
    if (--g_inflight == 0)
        pthread_cond_broadcast(&g_xc);
    pthread_mutex_unlock(&g_xm);
}

int usb_xfer(struct usb_pipe* p, void* data, unsigned n, unsigned ms, unsigned* actual)
{
    int rc = EOK;
    *actual = 0;
    pthread_once(&g_xonce, xinit);
    pthread_mutex_lock(&g_xm);
    if (n > p->size || g_closing || (usb_gone() && !p->pending)) {
        pthread_mutex_unlock(&g_xm);
        return EINVAL;
    }
    ++g_inflight;
    if (p->pending && !p->in) {
        /* an OUT transfer a failed abort left with the stack: its buffer is not ours. Until its completion has come
         * nothing new is submitted (and its result is not the result of this call: before, the next write was
         * reported as sent with the old transfer's byte count and its data never left); when it has come, it is over. */
        if (!pipe_done(p)) {
            pthread_mutex_unlock(&g_xm);
            xfer_left();
            return EIO;
        }
        p->pending = 0;
    }
    if (!p->pending) {
        if (!p->in)
            memcpy(p->buf, data, n);
        pthread_mutex_lock(&p->m);
        p->done = 0;
        pthread_mutex_unlock(&p->m);
        if (p->interrupt)
            usbd_setup_interrupt(p->urb, URB_DIR_IN | URB_SHORT_XFER_OK, p->buf, n);
        else
            usbd_setup_bulk(p->urb, p->in ? URB_DIR_IN | URB_SHORT_XFER_OK : URB_DIR_OUT, p->buf, n);
        rc = usbd_io(p->urb, p->pipe, done, p, USBD_TIME_INFINITY);
        if (rc == EOK)
            p->pending = 1;
    }
    pthread_mutex_unlock(&g_xm);
    if (rc != EOK) {
        xfer_left();
        return rc;
    }
    if (!wait_done(p, ms)) {
        if (p->in) {
            xfer_left();
            return ETIMEDOUT;   /* still with the stack: the next call waits for the same transfer */
        }
        rc = usbd_abort_pipe(p->pipe);
        if (rc != EOK)
            say("usb: abort of an out pipe: %s", strerror(rc));
        if (!wait_done(p, 2000)) {   /* the stack still owns the buffer: no further transfer on this pipe */
            say("usb: a transfer did not end after its abort");
            xfer_left();
            return EIO;
        }
        rc = ETIMEDOUT;
    }
    pthread_mutex_lock(&g_xm);
    p->pending = 0;
    pthread_mutex_unlock(&g_xm);
    *actual = p->actual;
    if (p->in && p->actual)
        memcpy(data, p->buf, p->actual < n ? p->actual : n);
    if (rc == EOK && p->status && !p->actual && p->in) {
        rc = ETIMEDOUT;   /* a read that ends with a status and nothing in it: as "nothing came" */
        if ((p->status & 0x0a000000u) && !closing())   /* ended with an error or aborted: the callers try again at once */
            usleep(50000);
    }
    xfer_left();
    return rc;
}

/* transfers given to the stack whose completion callback has not run (under g_xm for p->pending) */
static unsigned stuck_pipes(struct usb_pipe* const* all, unsigned n)
{
    unsigned i, stuck = 0;
    for (i = 0; i < n; ++i) {
        int pending;
        pthread_mutex_lock(&g_xm);
        pending = all[i]->pipe && all[i]->pending;
        pthread_mutex_unlock(&g_xm);
        if (pending && !pipe_done(all[i]))
            ++stuck;
    }
    return stuck;
}

/* The end of the USB side, in this order (each step only once the one before it has established its condition):
 *   1. no new transfer is started (g_closing)
 *   2. every transfer still with the stack is aborted and its completion waited for: pipe after pipe, two rounds, as
 *      before (usbd_abort_pipe is documented as "aborts all requests on the specified pipe"; a time within which the
 *      completion callback runs is not documented)
 *   3. a transfer whose callback has still not run is NOT given up: the connection is kept, nothing is disconnected or
 *      freed, the state file says "unresolved", and we wait for the completion without a limit. If it never comes, the
 *      process stays (native_service does not kill it either, cp_shutdown.h): a stuck USB stack is not made worse by
 *      ending the client behind its back. Before, the connection was dropped after the two rounds whatever was left
 *      (cp_usb.c "did not end before the disconnect"), which is the state the 2026-11-26 crash came from.
 *   4. every usb_xfer caller has left (they only look at their own data by then)
 *   5. usbd_disconnect, then "released" in the state file
 * A completion callback sets p->done under p->m as its last access to our memory, and every waiter takes p->m: when
 * step 3 is over no callback of a transfer of ours touches our memory any more. */
void usb_close(struct usb* u)
{
    struct usb_pipe* all[5];
    unsigned i, round, stuck;
    all[0] = &u->mux_in;
    all[1] = &u->mux_out;
    all[2] = &u->ncm_in;
    all[3] = &u->ncm_out;
    all[4] = &u->ncm_int;
    pthread_once(&g_xonce, xinit);
    pthread_mutex_lock(&g_xm);
    g_closing = 1;   /* no new transfers */
    pthread_mutex_unlock(&g_xm);
    for (round = 0; round < 2 && u->conn; ++round) {
        for (i = 0; i < 5; ++i) {
            struct usb_pipe* p = all[i];
            int pending, rc;
            pthread_mutex_lock(&g_xm);
            pending = p->pipe && p->pending;
            pthread_mutex_unlock(&g_xm);
            if (!pending || pipe_done(p))
                continue;
            rc = usbd_abort_pipe(p->pipe);
            if (rc != EOK)
                say("usb: abort of a pipe: %s", strerror(rc));
            wait_done(p, CP_USB_ABORT_WAIT_MS);
        }
        usleep(100000);
    }
    stuck = u->conn ? stuck_pipes(all, 5) : 0;
    if (stuck) {
        const long long t0 = ms_now();
        long long logged = t0;
        owner_mark(CP_USB_UNRESOLVED);
        say("usb: %u transfer(s) did not end after the abort: the connection stays open until the stack ends them", stuck);
        while ((stuck = stuck_pipes(all, 5)) != 0) {
            for (i = 0; i < 5; ++i)
                if (stuck_pipes(all + i, 1)) {   /* pending is read under g_xm, as everywhere else */
                    wait_done(all[i], 500);
                    break;
                }
            if (ms_now() - logged >= 60000) {
                logged = ms_now();
                say("usb: still %u transfer(s) with the stack after %lld s", stuck, (logged - t0) / 1000);
            }
        }
        say("usb: the transfers ended after %lld ms", ms_now() - t0);
        owner_mark(CP_USB_OWNED);
    }
    {   /* the readers that were waiting for those completions leave usb_xfer: each is bounded by its own limits (1 s,
         * a write 1 s + the abort wait); one that does not leave is inside the stack's API, and the connection stays */
        struct timespec t;
        int r;
        long long first = ms_now();
        pthread_mutex_lock(&g_xm);
        while (g_inflight) {
            r = 0;
            deadline_mono(&t, 500);
            while (g_inflight && (r == 0 || r == EINTR))
                r = pthread_cond_timedwait(&g_xc, &g_xm, &t);
            if (g_inflight && ms_now() - first >= 5000) {
                first = ms_now();
                say("usb: %u transfer call(s) have not returned: the connection stays open", g_inflight);
            }
        }
        pthread_mutex_unlock(&g_xm);
    }
    if (u->conn)
        drop_conn(u);
    owner_mark(CP_USB_RELEASED);
}
