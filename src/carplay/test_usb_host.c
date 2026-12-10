/* SPDX-License-Identifier: GPL-3.0-only */
/* Copyright (C) 2026 JayJay3071 and the NBT Android Auto contributors */
/* Host test of the CarPlay USB layer (cp_usb.c) against the test-only usbdi stand-in (test/fake_usbdi.c).
 *
 * This mock tests code paths only. It does not reproduce the QNX io-usb stack, the EHCI controller or the cable
 * behaviour; a passing run says nothing about the car.
 *
 * Build and run (WSL, from the repository root):
 *   gcc -std=gnu99 -Wall -Wextra -I src/carplay/test/usbdi_shim -I src/carplay src/carplay/test_usb_host.c src/carplay/test/fake_usbdi.c -o <tmp>/t -lpthread
 *   <tmp>/t
 * Runtime: about 40 s, mostly the fixed sleeps of cp_usb.c (1 s per wait that succeeds, 3 s / 5 s / 6 s on the failing
 * paths). alarm(120) is the guard.
 *
 * This file includes cp_usb.c and uses its static helpers (reported, wait_for_instance, log_reported, g_cfg, g_armed,
 * g_closing, pending). It does not compile against a cp_usb.c without them, so it cannot be run against the unmodified
 * upstream file; test_usb_lifecycle.c is the test that runs against both (public API only).
 *
 * T-B (configuration 1 instances after "select configuration 6: OK") is the case upstream's wait_for takes as "new
 * interfaces": no reconnect, "the multiplexor interface N is not there" after 6 s. T-K (a removal of the OLD configuration
 * after the session is armed is not an unplug; the session's own is) and T-OUT (a write left with the stack by a failed
 * abort is not reported as the next write's result) are the other two defects of the upstream file that this file pins.
 *
 * T-G: an OUT transfer that is aborted at its timeout returns ETIMEDOUT (EIO only if the abort's completion does not
 * come); the test asserts the code as it is.
 * The held connection with pending pipes is tested in test_usb_lifecycle.c.
 * Not tested here: the real stock handlers (end_ipod_handlers is never reached: attach succeeds in every scenario), the
 * lwIP side, nbt_carplay.c.
 */
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "cp.h"
#include "cp_usb.c"   /* the unit under test, with its static helpers */

/* ---- stubs: cp_util.c is not linked (it pulls in files and the state directory) ---- */

struct cp_options g_opt;
volatile int g_stop;

/* the stop primitive of nbt_carplay.c, single-threaded stand-ins: this file calls usb_open / usb_xfer / usb_close from
 * one thread. The real one is exercised by test_usb_lifecycle.c (SIGTERM through the handler, in a process of its own). */
int cp_stopping(void)
{
    return g_stop;
}

void cp_stop_request(void)
{
    g_stop = 1;
}

static char g_log[32768];
static size_t g_log_len;
static long long g_now_ms;

void say(const char* fmt, ...)
{
    char line[512];
    va_list ap;
    size_t n;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    n = strlen(line);
    if (g_log_len + n + 2 < sizeof(g_log)) {
        memcpy(g_log + g_log_len, line, n);
        g_log_len += n;
        g_log[g_log_len++] = '\n';
        g_log[g_log_len] = 0;
    }
    printf("%s\n", line);
}

long long ms_now(void)
{
    return g_now_ms;
}

void cp_random(void* out, size_t n)
{
    memset(out, 0x5a, n);
}

unsigned get16le(const unsigned char* p)
{
    return (unsigned)p[0] | ((unsigned)p[1] << 8);
}

unsigned get32le(const unsigned char* p)
{
    return (unsigned)p[0] | ((unsigned)p[1] << 8) | ((unsigned)p[2] << 16) | ((unsigned)p[3] << 24);
}

void put32le(unsigned char* p, unsigned v)
{
    p[0] = (unsigned char)v;
    p[1] = (unsigned char)(v >> 8);
    p[2] = (unsigned char)(v >> 16);
    p[3] = (unsigned char)(v >> 24);
}

/* ---- fake_usbdi.c API ---- */

enum { FK_OK, FK_NEVER, FK_ERR };   /* same values as in fake_usbdi.c */
enum { FKA_NOW, FKA_LATE, FKA_NEVER };

void fk_reset(void);
void fk_set_round(unsigned round, const usbd_device_instance_t* insts, unsigned n);
void fk_set_select(unsigned index, const usbd_device_instance_t* insts, unsigned n);
void fk_set_post_carplay(const usbd_device_instance_t* insts, unsigned n);
void fk_set_mode(int in, int mode);
void fk_set_error_status(unsigned status);
void fk_set_payload(const unsigned char* p, unsigned n);
void fk_set_remove_on_select(int on);
unsigned fk_connects(void);
unsigned fk_disconnects(void);
unsigned fk_aborts(void);
int fk_opened(unsigned char addr);
unsigned fk_pipe_io(struct usbd_pipe* p);
unsigned fk_pipe_aborts(struct usbd_pipe* p);
struct usbd_pipe* fk_make_pipe(unsigned char addr);
void fk_redeliver(struct usbd_urb* u);
void fk_set_abort(int mode, int rc, unsigned delay_ms);
void fk_complete_pipe(unsigned char addr, unsigned status, unsigned actual);

/* ---- harness ---- */

static int g_pass, g_fail;

#define CHECK(c)                                                       \
    do {                                                               \
        if (c)                                                         \
            ++g_pass;                                                  \
        else {                                                         \
            ++g_fail;                                                  \
            printf("  FAIL line %d: %s\n", __LINE__, #c);              \
        }                                                              \
    } while (0)

static void scenario(const char* name)
{
    printf("== %s\n", name);
}

static int logged(const char* s)
{
    return strstr(g_log, s) != 0;
}


static usbd_device_instance_t mk_inst(unsigned cfg, unsigned ifc, unsigned devno, unsigned path)
{
    usbd_device_instance_t i;
    memset(&i, 0, sizeof(i));
    i.ident.vendor = APPLE;
    i.ident.device = 0x12a8;
    i.devno = devno;
    i.path = path;
    i.config = cfg;
    i.iface = ifc;
    return i;
}

/* configuration 6: multiplexor (1), NCM control (3), NCM data (4) and the others, all on one device */
static unsigned fill_cfg6(usbd_device_instance_t* o, unsigned devno, unsigned path)
{
    o[0] = mk_inst(6, 0, devno, path);
    o[1] = mk_inst(6, 1, devno, path);
    o[2] = mk_inst(6, 2, devno, path);
    o[3] = mk_inst(6, 3, devno, path);
    o[4] = mk_inst(6, 4, devno, path);
    return 5;
}

/* all cp_usb.c state back to a fresh process */
static void reset_all(void)
{
    fk_reset();
    g_log[0] = 0;
    g_log_len = 0;
    g_count = 0;
    g_cfg = 0;
    g_devno = g_path = 0xffff;
    g_gone = 0;
    g_armed = 0;
    g_quiet = 0;
    g_closing = 0;
    g_inflight = 0;
    g_stop = 0;
    g_now_ms = 0;
    memset(&g_opt, 0, sizeof(g_opt));
    memset(g_inst, 0, sizeof(g_inst));
}

/* the iPhone as the stack reports it before the CarPlay request (configuration 2), after the request (a re-enumerated
 * instance, device 3), and the configuration-6 interfaces after "select configuration 6" */
static void setup_common(void)
{
    usbd_device_instance_t r0 = mk_inst(2, 0, 2, 1);
    usbd_device_instance_t post = mk_inst(2, 0, 3, 1);
    usbd_device_instance_t sel[5];
    fk_set_round(0, &r0, 1);
    fk_set_post_carplay(&post, 1);
    fk_set_select(0, sel, fill_cfg6(sel, 3, 1));
}

/* a bare connection, for the usb_close tests */
static int raw_connect(struct usb* u)
{
    static usbd_funcs_t funcs;
    usbd_connect_parm_t parm;
    memset(&parm, 0, sizeof(parm));
    memset(&funcs, 0, sizeof(funcs));
    parm.funcs = &funcs;
    return usbd_connect(&parm, &u->conn) != EOK;
}

/* ---- scenarios ---- */

/* T-A: happy path. Expected to pass on both. */
static void t_a(void)
{
    struct usb u;
    int rc;
    scenario("T-A happy path: usb_open, multiplexor and NCM pipes, armed");
    reset_all();
    setup_common();
    rc = usb_open(&u, 60);
    CHECK(rc == 0);
    CHECK(u.cfg == 6 && u.mux_ifc == 1 && u.ncm_ctrl == 3 && u.ncm_data == 4);
    CHECK(u.mux_in.pipe && u.mux_out.pipe && u.ncm_in.pipe && u.ncm_out.pipe);
    CHECK(fk_opened(0x82) && fk_opened(0x02) && fk_opened(0x81) && fk_opened(0x01) && fk_opened(0x83));
    CHECK(g_armed == 1);
    CHECK(u.have_mac && u.mac[0] == 0x02 && u.mac[5] == 0xee);
    CHECK(!logged("not reported"));
    CHECK(fk_connects() == 1);
    usb_close(&u);
    CHECK(fk_disconnects() == 1);
}

/* T-B2: normal case, configuration 6 multiplexor reported after the select: no reconnect. Expected to pass on both. */
static void t_b2(void)
{
    struct usb u;
    int rc;
    scenario("T-B2 normal: configuration 6 reported after select, no reconnect");
    reset_all();
    setup_common();
    rc = usb_open(&u, 60);
    CHECK(rc == 0);
    CHECK(fk_connects() == 1);
    CHECK(fk_disconnects() == 0);
    CHECK(!logged("not reported"));
    CHECK(!logged("connecting to the USB stack again"));
    usb_close(&u);
}

/* T-B (evidence case): after "select configuration 6" the stack reports configuration 1 only. Expected to FAIL on the
 * unpatched base (counted as "new interfaces", no reconnect, "not there" after 6 s). reconnect_finds_cfg6 = 1: the
 * second connection reports configuration 6 and the open succeeds; 0: nothing usable, the open fails. Exactly one
 * reconnect in both. */
static void t_b(int reconnect_finds_cfg6)
{
    struct usb u;
    usbd_device_instance_t one, sel[5];
    int rc;
    scenario(reconnect_finds_cfg6 ? "T-B configuration 1 after select 6; reconnect reports configuration 6"
                                  : "T-B configuration 1 after select 6; reconnect reports nothing usable");
    reset_all();
    setup_common();
    one = mk_inst(1, 0, 3, 1);
    fk_set_select(0, &one, 1);
    if (reconnect_finds_cfg6) {
        fk_set_round(1, sel, fill_cfg6(sel, 4, 1));
    } else {
        one = mk_inst(1, 0, 4, 1);
        fk_set_round(1, &one, 1);
    }
    rc = usb_open(&u, 60);
    CHECK(logged("configuration 6 interface 1 not reported"));
    CHECK(logged(" 1/0"));
    CHECK(logged("connecting to the USB stack again"));
    CHECK(fk_connects() == 2);
    CHECK(fk_disconnects() == 1);
    if (reconnect_finds_cfg6) {
        CHECK(rc == 0);
        CHECK(u.mux_in.pipe != 0);
    } else {
        CHECK(rc == -1);
        CHECK(logged("the multiplexor interface 1 is not there"));
    }
    usb_close(&u);
}

/* T-C: a removal during setup (before g_armed) is not an unplug (the iPhone re-connects after the CarPlay
 * request and the configuration change). Passes on both. */
static void t_c(void)
{
    struct usb u;
    int rc;
    scenario("T-C removal during setup is not an unplug");
    reset_all();
    setup_common();
    fk_set_remove_on_select(1);
    rc = usb_open(&u, 60);
    CHECK(rc == 0);
    CHECK(usb_gone() == 0);
    CHECK(g_armed == 1);
    usb_close(&u);
}

/* T-K: after the session is armed, only the removal of an interface of the session's configuration (6) is an unplug; the
 * stack's late report that the old configuration's interface went does not end the session. */
static void t_k(void)
{
    struct usb u;
    usbd_device_instance_t old = mk_inst(1, 0, 3, 1), mine = mk_inst(6, 4, 3, 1), other = mk_inst(6, 4, 9, 7);
    scenario("T-K unplug = removal of the session configuration's interface of this device");
    reset_all();
    setup_common();
    CHECK(usb_open(&u, 60) == 0);
    CHECK(g_armed == 1 && g_cfg == 6);
    removed(u.conn, &old);      /* old configuration, same device and port */
    CHECK(usb_gone() == 0);
    removed(u.conn, &other);    /* another device */
    CHECK(usb_gone() == 0);
    removed(u.conn, &mine);
    CHECK(usb_gone() == 1);
    CHECK(logged("the iPhone was unplugged"));
    usb_close(&u);
}

/* pure helpers: reported (first offset), wait_for_instance and wait_for with the stop flag. */
static void t_helpers(void)
{
    usbd_device_instance_t a = mk_inst(6, 1, 1, 1);
    scenario("pure helpers: reported, wait_for_instance, the stop flag");
    reset_all();
    g_inst[0] = a;
    g_inst[1] = mk_inst(1, 0, 1, 1);
    g_count = 2;
    CHECK(reported(0, 6, 1) == 1);
    CHECK(reported(1, 6, 1) == 0);   /* the match is before `first` */
    CHECK(reported(1, 1, 0) == 1);
    CHECK(reported(2, 1, 0) == 0);
    CHECK(wait_for_instance(0, 6, 1, 3) == 0);   /* present: returns after its 1 s */
    CHECK(wait_for_instance(1, 6, 1, 1) == -1);  /* not from index 1: the 1 s budget runs out */
    g_stop = 1;
    CHECK(wait_for_instance(1, 6, 1, 30) == -1); /* stop flag set: returns at once */
    CHECK(wait_for(5, 30) == -1);
    g_stop = 0;
}

/* T-G: an OUT transfer that never completes is aborted at its timeout; no second submit on that call. Expected to pass
 * on both (the timeout result is ETIMEDOUT; see the header about EIO). */
static void t_g(void)
{
    struct usb_pipe p;
    unsigned char buf[16];
    unsigned actual = 99;
    int rc;
    scenario("T-G OUT never completes: abort at the timeout, one submit");
    reset_all();
    memset(&p, 0, sizeof(p));
    memset(buf, 0x33, sizeof(buf));
    p.pipe = fk_make_pipe(0x02);
    p.urb = usbd_alloc_urb(0);
    p.buf = (unsigned char*)usbd_alloc(16);
    p.size = 16;
    p.in = 0;
    pthread_mutex_init(&p.m, 0);
    cond_init_mono(&p.c);
    fk_set_mode(0, FK_NEVER);
    rc = usb_xfer(&p, buf, 16, 50, &actual);
    CHECK(rc == ETIMEDOUT);
    CHECK(actual == 0);
    CHECK(p.pending == 0);
    CHECK(fk_pipe_aborts(p.pipe) == 1);
    CHECK(fk_pipe_io(p.pipe) == 1);
    fk_set_mode(0, FK_OK);
    rc = usb_xfer(&p, buf, 16, 50, &actual);
    CHECK(rc == 0);
    CHECK(fk_pipe_io(p.pipe) == 2);
}

/* T-J: a completion that arrives after usb_close: no crash, nothing written, no new transfer. Expected to pass. */
static void t_j(void)
{
    struct usb u;
    unsigned char buf[16];
    unsigned actual = 0;
    int rc;
    scenario("T-J late completion after usb_close");
    reset_all();
    memset(&u, 0, sizeof(u));
    CHECK(raw_connect(&u) == 0);
    u.ncm_in.pipe = fk_make_pipe(0x81);
    u.ncm_in.urb = usbd_alloc_urb(0);
    u.ncm_in.buf = (unsigned char*)usbd_alloc(16);
    u.ncm_in.size = 16;
    u.ncm_in.in = 1;
    pthread_mutex_init(&u.ncm_in.m, 0);
    cond_init_mono(&u.ncm_in.c);
    memset(buf, 0, sizeof(buf));
    fk_set_mode(1, FK_NEVER);
    rc = usb_xfer(&u.ncm_in, buf, 16, 20, &actual);
    CHECK(rc == ETIMEDOUT);
    CHECK(u.ncm_in.pending == 1);
    usb_close(&u);   /* aborts the pending read (its completion comes at once), then disconnects */
    CHECK(u.conn == 0);
    CHECK(fk_disconnects() == 1);
    CHECK(fk_aborts() == 1);
    memset(u.ncm_in.buf, 0x77, 16);
    fk_redeliver(u.ncm_in.urb);
    CHECK(u.ncm_in.buf[0] == 0x77 && u.ncm_in.buf[15] == 0x77);
    CHECK(usb_xfer(&u.ncm_in, buf, 16, 20, &actual) == EINVAL);
    CHECK(fk_disconnects() == 1);
    CHECK(fk_aborts() == 1);
}

/* teardown of a partial open: usb_close on a zeroed struct, and after a usb_open that failed after the connection. */
static void t_partial(void)
{
    struct usb u;
    scenario("teardown: zeroed struct, and usb_open failed after the connection");
    reset_all();
    memset(&u, 0, sizeof(u));
    usb_close(&u);
    CHECK(fk_aborts() == 0);
    CHECK(fk_disconnects() == 0);
    CHECK(u.conn == 0);

    reset_all();
    memset(&u, 0, sizeof(u));
    CHECK(usb_open(&u, 1) == -1);   /* no instance at all: "no iPhone" after the 1 s wait */
    CHECK(u.conn != 0);
    CHECK(fk_connects() == 1);
    usb_close(&u);
    CHECK(fk_aborts() == 0);        /* no pipe was opened: nothing to abort */
    CHECK(fk_disconnects() == 1);
    CHECK(u.conn == 0);
    usb_close(&u);                  /* already closed: no second disconnect */
    CHECK(fk_disconnects() == 1);
}

/* T-OUT: a write the stack still holds after a failed abort (the abort's completion comes late): the next write is not
 * reported as sent with that transfer's byte count (upstream returned success for it and the new data never left); it
 * is refused (EIO) until the old transfer's completion has come, and then goes out as a new transfer. */
static void t_out(void)
{
    struct usb_pipe p;
    unsigned char buf[16];
    unsigned actual = 99;
    scenario("T-OUT pending write after a failed abort is not the next write's result");
    reset_all();
    memset(&p, 0, sizeof(p));
    memset(buf, 0x33, sizeof(buf));
    p.pipe = fk_make_pipe(0x02);
    p.urb = usbd_alloc_urb(0);
    p.buf = (unsigned char*)usbd_alloc(16);
    p.size = 16;
    p.in = 0;
    pthread_mutex_init(&p.m, 0);
    cond_init_mono(&p.c);
    fk_set_mode(0, FK_NEVER);
    fk_set_abort(FKA_NEVER, 0, 0);   /* the abort returns 0 and never completes the transfer */
    CHECK(usb_xfer(&p, buf, 16, 20, &actual) == EIO);
    CHECK(p.pending == 1);
    CHECK(usb_xfer(&p, buf, 16, 20, &actual) == EIO);   /* still with the stack: refused, not resubmitted */
    CHECK(actual == 0);
    CHECK(fk_pipe_io(p.pipe) == 1);
    fk_complete_pipe(0x02, 0, 16);   /* the stack ends it */
    fk_set_mode(0, FK_OK);
    fk_set_abort(FKA_NOW, 0, 0);
    CHECK(usb_xfer(&p, buf, 16, 20, &actual) == 0);     /* a new transfer, its own result */
    CHECK(fk_pipe_io(p.pipe) == 2);
}

int main(void)
{
    alarm(120);
    setvbuf(stdout, 0, _IOLBF, 0);
    t_helpers();
    t_a();
    t_b2();
    t_b(1);
    t_b(0);
    t_c();
    t_k();
    t_g();
    t_j();
    t_partial();
    t_out();
    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
