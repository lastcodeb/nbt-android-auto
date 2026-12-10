/* SPDX-License-Identifier: GPL-3.0-only */
/* Copyright (C) 2026 JayJay3071 and the NBT Android Auto contributors */
/* Host test of how native_service ends nbt_carplay (cp_shutdown.h): the decision table, the loop against a simulated
 * process table (no real time: a simulated clock), and the same loop against real processes (fork, SIGTERM, SIGKILL,
 * waitpid) with a shortened grace time. native_service itself is not compiled here: its callbacks are thin wrappers of
 * kill / waitpid / the state file (nbt_native_service.c, carplay_end); what is tested is the logic they are driven by.
 *
 * Build (WSL, repository root):
 *   gcc -std=gnu99 -Wall -Wextra -I src/carplay src/carplay/test_cp_shutdown.c -o <tmp>/t -lpthread && <tmp>/t
 */
#include <errno.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "cp_shutdown.h"

static int g_pass, g_fail;
static const char* g_scenario = "";

#define CHECK(c)                                                                          \
    do {                                                                                  \
        if (c)                                                                            \
            ++g_pass;                                                                     \
        else {                                                                            \
            ++g_fail;                                                                     \
            fprintf(stderr, "  FAIL [%s] line %d: %s\n", g_scenario, __LINE__, #c);        \
        }                                                                                 \
    } while (0)

static void scenario(const char* name)
{
    g_scenario = name;
    printf("  %s\n", name);
}

/* ---- the file format ---- */

static void t_state_file(void)
{
    int i;
    scenario("state text: only the named state of this pid counts");
    CHECK(cp_usb_state_parse("owned 100\n", 100) == CP_USB_OWNED);
    CHECK(cp_usb_state_parse("released 100\n", 100) == CP_USB_RELEASED);
    CHECK(cp_usb_state_parse("none 100\n", 100) == CP_USB_NONE);
    CHECK(cp_usb_state_parse("unresolved 100\n", 100) == CP_USB_UNRESOLVED);
    CHECK(cp_usb_state_parse("released 101\n", 100) == CP_USB_UNKNOWN);   /* a file of another process */
    CHECK(cp_usb_state_parse("released\n", 100) == CP_USB_UNKNOWN);
    CHECK(cp_usb_state_parse("", 100) == CP_USB_UNKNOWN);
    CHECK(cp_usb_state_parse("garbage 100\n", 100) == CP_USB_UNKNOWN);
    CHECK(cp_usb_state_parse(0, 100) == CP_USB_UNKNOWN);
    for (i = 0; i < CP_USB_STATE_COUNT; ++i)
        CHECK(cp_usb_kill_safe(i) == (i == CP_USB_NONE || i == CP_USB_RELEASED));
    CHECK(cp_usb_state_read("/nonexistent/dir/state", 1) == CP_USB_UNKNOWN);
}

static void t_step(void)
{
    int s;
    scenario("decision table: SIGKILL only after the grace time and only when nothing of USB is held");
    for (s = 0; s < CP_USB_STATE_COUNT; ++s) {
        CHECK(cp_end_step(0, 0, 0, s, 5000, 5000) == CP_END_WAIT);
        CHECK(cp_end_step(0, 4999, 0, s, 5000, 5000) == CP_END_WAIT);
        CHECK(cp_end_step(0, 5000, 0, s, 5000, 5000) == (cp_usb_kill_safe(s) ? CP_END_SIGKILL : CP_END_HOLD));
        CHECK(cp_end_step(0, 3600000, 0, s, 5000, 5000) == (cp_usb_kill_safe(s) ? CP_END_SIGKILL : CP_END_HOLD));
        CHECK(cp_end_step(1, 9000, 4999, s, 5000, 5000) == CP_END_WAIT);   /* killed: the reaping is polled */
        CHECK(cp_end_step(1, 9000, 5000, s, 5000, 5000) == CP_END_HOLD);    /* and then reported as stuck */
    }
}

/* ---- the loop against a simulated process ---- */

struct sim {
    long long now;           /* ms */
    long long exit_at;       /* the child exits this many ms after SIGTERM (-1: never; -2: not on SIGTERM) */
    long long exit_on_kill;  /* 1: SIGKILL ends it at once; 0: it survives SIGKILL (stuck in the kernel) */
    long long term_at, kill_at;
    int termed, killed, exited, reaped;
    int state;               /* what the state file would say (a function of time below) */
    long long state_at;      /* from this time on: state2 */
    int state2;
    int stop_at_ms;          /* the service is asked to end at this time (-1: never) */
    int signals[8], nsig, bad_signal;
    long long idle_calls, max_now;
};

static int sim_alive(void* x)
{
    struct sim* s = (struct sim*)x;
    if (s->reaped)
        return 0;
    if (s->termed && s->exit_at >= 0 && s->now >= s->term_at + s->exit_at)
        s->exited = 1;
    if (s->killed && s->exit_on_kill)
        s->exited = 1;
    if (s->exited) {
        s->reaped = 1;   /* the pid is free from here: a signal now would hit a stranger */
        return 0;
    }
    return 1;
}

static int sim_state(void* x)
{
    struct sim* s = (struct sim*)x;
    return s->state_at >= 0 && s->now >= s->state_at ? s->state2 : s->state;
}

static void sim_signal(void* x, int sig)
{
    struct sim* s = (struct sim*)x;
    if (s->reaped)
        s->bad_signal = 1;
    if (s->nsig < 8)
        s->signals[s->nsig++] = sig;
    if (sig == SIGTERM) {
        s->termed = 1;
        s->term_at = s->now;
    } else if (sig == SIGKILL) {
        s->killed = 1;
        s->kill_at = s->now;
    }
}

static long long sim_now(void* x)
{
    return ((struct sim*)x)->now;
}

static int sim_stopping(void* x)
{
    struct sim* s = (struct sim*)x;
    return s->stop_at_ms >= 0 && s->now >= s->stop_at_ms;
}

static void sim_idle(void* x, int action)
{
    struct sim* s = (struct sim*)x;
    (void)action;
    s->now += 20;
    ++s->idle_calls;
    if (s->now > s->max_now)
        s->max_now = s->now;
}

static struct cp_end_ops sim_ops(struct sim* s)
{
    struct cp_end_ops o;
    o.ctx = s;
    o.alive = sim_alive;
    o.usb_state = sim_state;
    o.signal_group = sim_signal;
    o.now = sim_now;
    o.stopping = sim_stopping;
    o.idle = sim_idle;
    return o;
}

static void sim_init(struct sim* s)
{
    memset(s, 0, sizeof(*s));
    s->exit_at = -1;
    s->exit_on_kill = 1;
    s->state_at = -1;
    s->stop_at_ms = -1;
    s->state = CP_USB_OWNED;
}

static int count_sig(const struct sim* s, int sig)
{
    int i, n = 0;
    for (i = 0; i < s->nsig; ++i)
        n += s->signals[i] == sig;
    return n;
}

static void t_healthy(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("healthy child: SIGTERM, ends in 2 s, no SIGKILL");
    sim_init(&s);
    s.exit_at = 2000;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);
    CHECK(count_sig(&s, SIGTERM) == 1 && count_sig(&s, SIGKILL) == 0);
    CHECK(s.max_now < 2200);
    CHECK(!s.bad_signal);
}

static void t_already_gone(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("child already reaped: no signal at all (a reused pid is not touched)");
    sim_init(&s);
    s.reaped = s.exited = 1;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);
    CHECK(s.nsig == 0);
}

static void t_hold_owned(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("child holds USB resources and does not end: never killed; the loop ends when the service ends");
    sim_init(&s);
    s.exit_at = -2;          /* does not react to SIGTERM */
    s.state = CP_USB_OWNED;
    s.stop_at_ms = 3600000;  /* an hour of simulated time */
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 0);
    CHECK(count_sig(&s, SIGTERM) == 1 && count_sig(&s, SIGKILL) == 0);
    CHECK(s.max_now >= 3600000);
    CHECK(s.idle_calls > 1000);   /* it kept polling (and so reporting): not one blocking wait */
    CHECK(!s.bad_signal);
}

static void t_hold_states(void)
{
    static const int held[] = {CP_USB_UNKNOWN, CP_USB_OWNED, CP_USB_UNRESOLVED};
    unsigned i;
    scenario("unknown / owned / unresolved: no SIGKILL (a stale or foreign state file counts as owned)");
    for (i = 0; i < sizeof(held) / sizeof(held[0]); ++i) {
        struct sim s;
        struct cp_end_state st;
        struct cp_end_ops o;
        sim_init(&s);
        s.exit_at = -2;
        s.state = held[i];
        s.stop_at_ms = 60000;
        memset(&st, 0, sizeof(st));
        o = sim_ops(&s);
        CHECK(cp_end_run(&o, &st, 5000, 5000) == 0);
        CHECK(count_sig(&s, SIGKILL) == 0);
    }
}

static void t_kill_none(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("child hung before it touched USB (state none): SIGKILL after the grace time, once");
    sim_init(&s);
    s.exit_at = -2;
    s.state = CP_USB_NONE;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);
    CHECK(count_sig(&s, SIGTERM) == 1 && count_sig(&s, SIGKILL) == 1);
    CHECK(s.max_now >= 5000 && s.max_now < 5100);
}

static void t_kill_after_release(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("owned for 12 s (aborts slow), then released while the process hangs on: killed only after the release");
    sim_init(&s);
    s.exit_at = -2;
    s.state = CP_USB_OWNED;
    s.state_at = 12000;
    s.state2 = CP_USB_RELEASED;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);
    CHECK(count_sig(&s, SIGKILL) == 1);
    CHECK(s.kill_at >= 12000 && s.kill_at < 12100);
}

static void t_exit_while_held(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("owned past the grace time, then it finishes by itself (23 s): no SIGKILL, reaped");
    sim_init(&s);
    s.exit_at = 23000;
    s.state = CP_USB_OWNED;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);
    CHECK(s.nsig == 1 && s.signals[0] == SIGTERM);
}

static void t_kill_stuck(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("SIGKILL does not end it (stuck in the kernel): polled, never a blocking wait, reported, not killed twice");
    sim_init(&s);
    s.exit_at = -2;
    s.exit_on_kill = 0;
    s.state = CP_USB_RELEASED;
    s.stop_at_ms = 600000;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 0);
    CHECK(count_sig(&s, SIGKILL) == 1);
    CHECK(s.idle_calls > 1000);
}

static void t_repeated(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("repeated stop requests: one SIGTERM, the timer is not restarted");
    sim_init(&s);
    s.exit_at = -2;
    s.state = CP_USB_OWNED;
    s.stop_at_ms = 7000;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 0);   /* the service ends while it is on hold */
    CHECK(st.termed == 1 && st.term_at == 0);
    s.stop_at_ms = 9000;
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 0);   /* the end of the service asks again */
    CHECK(count_sig(&s, SIGTERM) == 1);
    CHECK(st.term_at == 0);
    s.state = CP_USB_RELEASED;
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);   /* released: the timer is long over: killed at once */
    CHECK(count_sig(&s, SIGKILL) == 1);
}

static void t_pid_reuse(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("the child ends on its own between two polls: nothing is signalled once it is reaped");
    sim_init(&s);
    s.exit_at = 100;
    s.state = CP_USB_OWNED;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);
    CHECK(s.reaped && !s.bad_signal);
    /* the pid is now someone else's: a second end request does nothing */
    memset(&st, 0, sizeof(st));
    s.nsig = 0;
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 1);
    CHECK(s.nsig == 0 && !s.bad_signal);
}

/* ---- an earlier service run's child: the pid file ---- */

struct old {
    long pid_alive;   /* the one pid that is an nbt_carplay */
    int asked;
};

static int old_is_ours(long pid, void* x)
{
    struct old* o = (struct old*)x;
    ++o->asked;
    return pid == o->pid_alive;
}

static void write_file(const char* path, const char* text)
{
    FILE* f = fopen(path, "w");
    if (f) {
        fputs(text, f);
        fclose(f);
    }
}

static int exists(const char* path)
{
    FILE* f = fopen(path, "r");
    if (f)
        fclose(f);
    return f != 0;
}

static void t_old_child(void)
{
    struct old o;
    const char* pf = "./test_cp_shutdown.pid";
    scenario("an earlier service run's nbt_carplay: no new one while it is there; a reused pid is not waited for");
    remove(pf);
    o.pid_alive = 4242;
    o.asked = 0;
    CHECK(cp_old_child_alive(pf, old_is_ours, &o) == 0);   /* no file: nothing there */
    CHECK(o.asked == 0);
    write_file(pf, "4242\n");
    CHECK(cp_old_child_alive(pf, old_is_ours, &o) == 1);   /* it is there: no new nbt_carplay */
    CHECK(exists(pf));
    CHECK(cp_old_child_alive(pf, old_is_ours, &o) == 1);
    o.pid_alive = 0;                                       /* it ended: another process has the pid, or none */
    CHECK(cp_old_child_alive(pf, old_is_ours, &o) == 0);
    CHECK(!exists(pf));                                    /* the file is removed: it is not asked again */
    write_file(pf, "not a pid\n");
    CHECK(cp_old_child_alive(pf, old_is_ours, &o) == 0);
    CHECK(!exists(pf));
    write_file(pf, "-5\n");
    CHECK(cp_old_child_alive(pf, old_is_ours, &o) == 0);
    CHECK(!exists(pf));
}

/* ---- the loop against real processes ---- */

struct real {
    pid_t pid;
    const char* state_file;
    int idle_count;
    int release_after;   /* idle rounds after which the state file says released (0: never) */
    int stop_after;      /* idle rounds after which the service is asked to end (0: never) */
    int sigs[4], nsig;
};

static int real_alive(void* x)
{
    struct real* r = (struct real*)x;
    int st;
    pid_t w;
    if (!r->pid)
        return 0;
    w = waitpid(r->pid, &st, WNOHANG);
    if (w == r->pid) {
        r->pid = 0;
        return 0;
    }
    return 1;
}

static int real_state(void* x)
{
    struct real* r = (struct real*)x;
    return cp_usb_state_read(r->state_file, (long)r->pid);
}

static void real_signal(void* x, int sig)
{
    struct real* r = (struct real*)x;
    if (r->nsig < 4)
        r->sigs[r->nsig++] = sig;
    kill(-r->pid, sig);
}

static long long real_now(void* x)
{
    struct timespec t;
    (void)x;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (long long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static int real_stopping(void* x)
{
    struct real* r = (struct real*)x;
    return r->stop_after && r->idle_count >= r->stop_after;
}

static void real_idle(void* x, int action)
{
    struct real* r = (struct real*)x;
    (void)action;
    ++r->idle_count;
    if (r->release_after && r->idle_count == r->release_after) {
        char text[48];
        snprintf(text, sizeof(text), "released %ld\n", (long)r->pid);
        write_file(r->state_file, text);
    }
    usleep(10000);
}

/* a stand-in for nbt_carplay: own process group, writes its state, ignores SIGTERM (mode 0) or ends on it (mode 1) */
static pid_t spawn_child(const char* state_file, const char* state, int mode)
{
    pid_t pid = fork();
    if (pid == 0) {
        char text[48];
        setpgid(0, 0);
        snprintf(text, sizeof(text), "%s %ld\n", state, (long)getpid());
        write_file(state_file, text);
        if (mode == 0)
            signal(SIGTERM, SIG_IGN);
        else
            signal(SIGTERM, SIG_DFL);
        alarm(30);
        for (;;)
            pause();
    }
    setpgid(pid, pid);
    return pid;
}

static void wait_state(const char* f, pid_t pid)
{
    int i;
    for (i = 0; i < 500 && cp_usb_state_read(f, (long)pid) == CP_USB_UNKNOWN; ++i)
        usleep(2000);
}

static void t_real(void)
{
    struct real r;
    struct cp_end_state st;
    struct cp_end_ops o;
    int status = 0;
    long long t0;
    const char* f = "./test_cp_shutdown.state";
    pid_t pid;
    scenario("real processes: a child that ignores SIGTERM and holds USB is not killed; killed once it has released");
    remove(f);
    pid = spawn_child(f, "owned", 0);
    wait_state(f, pid);
    memset(&r, 0, sizeof(r));
    r.pid = pid;
    r.state_file = f;
    r.release_after = 150;   /* about 1.5 s of polling */
    memset(&st, 0, sizeof(st));
    o.ctx = &r;
    o.alive = real_alive;
    o.usb_state = real_state;
    o.signal_group = real_signal;
    o.now = real_now;
    o.stopping = real_stopping;
    o.idle = real_idle;
    t0 = real_now(0);
    CHECK(cp_end_run(&o, &st, 300, 2000) == 1);   /* grace 0.3 s */
    t0 = real_now(0) - t0;
    printf("    ended after %lld ms, signals: %d x %s\n", t0, r.nsig, r.nsig ? (r.sigs[r.nsig - 1] == SIGKILL ? "..., SIGKILL" : "?") : "-");
    CHECK(r.nsig == 2 && r.sigs[0] == SIGTERM && r.sigs[1] == SIGKILL);
    CHECK(t0 >= 1400);   /* it was held until the state said released, long after the grace time */
    CHECK(waitpid(pid, &status, WNOHANG) < 0);   /* already reaped by real_alive */

    scenario("real processes: held and never released: the loop returns only because the service ends; child still there");
    remove(f);
    pid = spawn_child(f, "owned", 0);
    wait_state(f, pid);
    memset(&r, 0, sizeof(r));
    r.pid = pid;
    r.state_file = f;
    r.stop_after = 120;
    memset(&st, 0, sizeof(st));
    o.ctx = &r;
    CHECK(cp_end_run(&o, &st, 300, 2000) == 0);
    CHECK(r.nsig == 1 && r.sigs[0] == SIGTERM);
    CHECK(kill(pid, 0) == 0);           /* not killed */
    kill(-pid, SIGKILL);                /* the test cleans up */
    waitpid(pid, &status, 0);
    CHECK(WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL);

    scenario("real processes: a child that ends on SIGTERM: one signal, exit status taken");
    remove(f);
    pid = spawn_child(f, "owned", 1);
    wait_state(f, pid);
    memset(&r, 0, sizeof(r));
    r.pid = pid;
    r.state_file = f;
    memset(&st, 0, sizeof(st));
    o.ctx = &r;
    CHECK(cp_end_run(&o, &st, 5000, 2000) == 1);
    CHECK(r.nsig == 1 && r.sigs[0] == SIGTERM);
    remove(f);
}

/* the service is killed while its child is held: the next service run finds the pid file and starts no second one */
static int real_is_ours(long pid, void* x)
{
    (void)x;
    return kill((pid_t)pid, 0) == 0;
}

static void t_parent_restart(void)
{
    const char* pf = "./test_cp_shutdown2.pid";
    const char* f = "./test_cp_shutdown2.state";
    int fds[2], st = 0;
    pid_t service, child = 0;
    char buf[32];
    scenario("service killed while its child holds USB: the next run starts no second child until it is gone");
    remove(pf);
    remove(f);
    prctl(PR_SET_CHILD_SUBREAPER, 1);   /* so that the orphan can be reaped here, as init would */
    CHECK(pipe(fds) == 0);
    service = fork();
    if (service == 0) {   /* the first service run: starts the child, records it, then is killed */
        child = spawn_child(f, "owned", 0);
        wait_state(f, child);
        snprintf(buf, sizeof(buf), "%ld\n", (long)child);
        write_file(pf, buf);
        if (write(fds[1], buf, strlen(buf)) < 0)
            _exit(1);
        alarm(30);
        for (;;)
            pause();
    }
    close(fds[1]);
    CHECK(read(fds[0], buf, sizeof(buf)) > 0);
    child = (pid_t)atol(buf);
    kill(service, SIGKILL);
    waitpid(service, &st, 0);
    CHECK(kill(child, 0) == 0);                                        /* the child outlived the service */
    CHECK(cp_old_child_alive(pf, real_is_ours, 0) == 1);               /* the new run: not starting another one */
    CHECK(cp_usb_state_read(f, (long)child) == CP_USB_OWNED);          /* and the state file is still the child's */
    kill(-child, SIGKILL);   /* the test ends it (the car does not) */
    waitpid(child, &st, 0);
    CHECK(cp_old_child_alive(pf, real_is_ours, 0) == 0);               /* gone: the next one may start */
    CHECK(!exists(pf));
    remove(f);
}

/* ---- the non-blocking step: the control loop of native_service calls it once per pass and does its other work ---- */

/* a child that holds USB for ever: 20000 passes (400 s simulated), the other work of the loop runs in every one, poll
 * never sleeps or waits (idle is not called), nothing is killed; then it exits and the next pass reaps it */
static void t_poll_hold(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    int pass, action = -1, gone = 0, other = 0, holds = 0;
    scenario("poll: a child on hold does not hold the loop (other work in every pass, no SIGKILL, no wait)");
    sim_init(&s);
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    for (pass = 0; pass < 20000 && !gone; ++pass) {
        gone = cp_end_poll(&o, &st, 5000, 5000, &action);
        ++other;   /* status, other phones, the service's own end: all of it ran in this pass */
        holds += action == CP_END_HOLD;
        s.now += 20;
        if (pass == 19990)
            s.exited = 1;   /* the stack finally lets it go: the child exits */
    }
    CHECK(gone == 1);
    CHECK(other == 19992);   /* every pass did its other work, the one that reaped it as well */
    CHECK(holds > 19000);
    CHECK(s.idle_calls == 0);
    CHECK(count_sig(&s, SIGTERM) == 1 && count_sig(&s, SIGKILL) == 0);
    CHECK(!s.bad_signal);
}

static void t_poll_kill_safe(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    int pass, action = -1, gone = 0, first_kill = -1;
    scenario("poll: nothing held, SIGKILL after the grace time, once, and the next pass reaps");
    sim_init(&s);
    s.state = CP_USB_NONE;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    for (pass = 0; pass < 1000 && !gone; ++pass) {
        gone = cp_end_poll(&o, &st, 5000, 5000, &action);
        if (action == CP_END_SIGKILL && first_kill < 0)
            first_kill = pass;
        s.now += 20;
    }
    CHECK(gone == 1);
    CHECK(first_kill == 250);   /* 5000 ms / 20 ms */
    CHECK(count_sig(&s, SIGTERM) == 1 && count_sig(&s, SIGKILL) == 1);
}

static void t_poll_gone(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    int action = -1;
    scenario("poll: a child that is already reaped is not signalled");
    sim_init(&s);
    s.reaped = s.exited = 1;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_poll(&o, &st, 5000, 5000, &action) == 1);
    CHECK(s.nsig == 0);
}

static void t_supervisor(void)
{
    scenario("supervisor liveness: parent change, vanished pid; zombie and reuse are the accepted limits");
    /* started by pid 50, still its child, kill(50, 0) works */
    CHECK(!cp_supervisor_gone(50, 50, 50, 0, 0));
    CHECK(!cp_supervisor_gone(50, 0, 50, 0, 0));   /* no pid given: only the parent is looked at */
    /* reparented (to init): the parent changed */
    CHECK(cp_supervisor_gone(50, 50, 1, 0, 0));
    CHECK(cp_supervisor_gone(50, 0, 1, 0, 0));
    /* no reparenting (not verified on QNX), the supervisor's pid is gone */
    CHECK(cp_supervisor_gone(50, 50, 50, -1, ESRCH));
    /* EPERM: the process exists */
    CHECK(!cp_supervisor_gone(50, 50, 50, -1, EPERM));
    /* the pid on the command line is not the parent we found at the start: the service that started us is gone already */
    CHECK(cp_supervisor_gone(77, 50, 77, 0, 0));
    /* zombie nobody reaps and pid reused: not detected (documented) */
    CHECK(!cp_supervisor_gone(50, 50, 50, 0, 0));
}

static void t_unclean_pause(void)
{
    scenario("unclean end and the persisted pause");
    CHECK(cp_unclean_end(CP_USB_OWNED) && cp_unclean_end(CP_USB_UNRESOLVED) && cp_unclean_end(CP_USB_UNKNOWN));
    CHECK(!cp_unclean_end(CP_USB_NONE) && !cp_unclean_end(CP_USB_RELEASED));
    CHECK(cp_pause_active("15000\n", 14999));
    CHECK(!cp_pause_active("15000\n", 15000));
    CHECK(!cp_pause_active("junk", 0) && !cp_pause_active("", 0) && !cp_pause_active(0, 0));
}

/* native_service ends without a signal (the lease program died): its stopping() says yes at once, so a held child is left
 * after one poll instead of being waited for for ever */
static void t_end_unsignalled(void)
{
    struct sim s;
    struct cp_end_state st;
    struct cp_end_ops o;
    scenario("service ends without a signal: held child is left after one poll, never killed");
    sim_init(&s);
    s.exit_at = -2;
    s.state = CP_USB_OWNED;
    s.stop_at_ms = 0;
    memset(&st, 0, sizeof(st));
    o = sim_ops(&s);
    CHECK(cp_end_run(&o, &st, 5000, 5000) == 0);
    CHECK(count_sig(&s, SIGKILL) == 0);
    CHECK(s.idle_calls < 100000 && s.max_now < 60000);
}

int main(void)
{
    setvbuf(stdout, 0, _IOLBF, 0);
    alarm(120);
    t_state_file();
    t_step();
    t_healthy();
    t_already_gone();
    t_hold_owned();
    t_hold_states();
    t_kill_none();
    t_kill_after_release();
    t_exit_while_held();
    t_kill_stuck();
    t_repeated();
    t_pid_reuse();
    t_old_child();
    t_real();
    t_parent_restart();
    t_poll_hold();
    t_poll_kill_safe();
    t_poll_gone();
    t_supervisor();
    t_unclean_pause();
    t_end_unsignalled();
    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
