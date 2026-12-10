/* nbt_carplay: how native_service ends the nbt_carplay process, and what it may assume about the USB stack when it does.
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 JayJay3071 and the NBT Android Auto contributors
 *
 * Pure decisions, one step function and one small loop. The only I/O is reading the state file and the pid file; process
 * handling, time and sleeping are supplied by the caller, so the logic that native_service runs on the car is the logic
 * the host tests run. C89 / C++98 (native_service is gnu89).
 *
 * The problem: nbt_carplay holds a connection to the USB stack (io-usb) with transfers that the stack may still be
 * working on. The QNX documentation describes usbd_abort_pipe() ("aborts all requests on the specified pipe") and
 * usbd_disconnect() ("closes any pipes opened through usbd_attach()"), but states no time within which an aborted
 * transfer is completed and no guarantee about what io-usb does with a transfer whose client has died. A process that is
 * killed with transfers outstanding is therefore not known to be safe (car 2026-11-26 17:32: io-usb crashed on a
 * transfer of an ended program, and with it the whole head unit restarted).
 *
 * So native_service does not kill nbt_carplay on a clock. nbt_carplay says (in CP_USB_STATE_FILE) whether it owns USB
 * resources, and SIGKILL, the only thing that does not depend on the child's cooperation, is only used when it does not.
 *
 *   none        nbt_carplay has not touched the USB stack (and, once it was asked to end, never will)
 *   owned       it holds a connection: transfers may be with the stack
 *   unresolved  it tried to end its transfers and the stack did not complete them: it keeps its connection and waits
 *   released    usbd_disconnect() has returned: nothing is left with the stack
 */
#ifndef NBT_CARPLAY_CP_SHUTDOWN_H
#define NBT_CARPLAY_CP_SHUTDOWN_H

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>

#define CP_USB_STATE_FILE "/fs/ram3/nbt-aa-native/carplay.usb"

enum cp_usb_state {
    CP_USB_UNKNOWN = 0,   /* no file, not readable, not written by this pid: treated like owned */
    CP_USB_NONE,
    CP_USB_OWNED,
    CP_USB_UNRESOLVED,
    CP_USB_RELEASED,
    CP_USB_STATE_COUNT
};

static inline const char* cp_usb_state_name(int state)
{
    static const char* const names[CP_USB_STATE_COUNT] = {"unknown", "none", "owned", "unresolved", "released"};
    return state >= 0 && state < CP_USB_STATE_COUNT ? names[state] : "unknown";
}

/* the file's text "<state> <pid>" as state of process pid; anything else (other pid, other text) is unknown */
static inline int cp_usb_state_parse(const char* text, long pid)
{
    char name[16];
    long p = 0;
    int i;
    if (!text || sscanf(text, "%15s %ld", name, &p) != 2 || p != pid)
        return CP_USB_UNKNOWN;
    for (i = CP_USB_NONE; i < CP_USB_STATE_COUNT; ++i)
        if (!strcmp(name, cp_usb_state_name(i)))
            return i;
    return CP_USB_UNKNOWN;
}

/* may the process be killed without leaving transfers with the USB stack? */
static inline int cp_usb_kill_safe(int state)
{
    return state == CP_USB_NONE || state == CP_USB_RELEASED;
}

/* read the state of process pid from the file at path */
static inline int cp_usb_state_read(const char* path, long pid)
{
    char text[48];
    size_t n;
    FILE* f = fopen(path, "r");
    if (!f)
        return CP_USB_UNKNOWN;
    n = fread(text, 1, sizeof(text) - 1, f);
    fclose(f);
    text[n] = 0;
    return cp_usb_state_parse(text, pid);
}

enum cp_end_action {
    CP_END_WAIT = 0,    /* keep polling */
    CP_END_SIGKILL = 1, /* send SIGKILL (once): the child holds nothing of the USB stack */
    CP_END_HOLD = 2     /* nothing may be done: the child stays; the state is unresolved */
};

/* what to do now about a child that was sent SIGTERM since_term_ms ago (grace_ms: the time it is given for a clean
 * end; the rest is not a deadline, it is the condition under which SIGKILL is allowed). After SIGKILL: the reaping is
 * polled for kill_wait_ms and then reported as stuck (never waited for in a blocking call). */
static inline int cp_end_step(int killed, long long since_term_ms, long long since_kill_ms, int usb_state,
                              long grace_ms, long kill_wait_ms)
{
    if (killed)
        return since_kill_ms < kill_wait_ms ? CP_END_WAIT : CP_END_HOLD;
    if (since_term_ms < grace_ms)
        return CP_END_WAIT;
    return cp_usb_kill_safe(usb_state) ? CP_END_SIGKILL : CP_END_HOLD;
}

struct cp_end_ops {
    void* ctx;
    int (*alive)(void* ctx);                       /* 1 while the child is there; reaps it when it has ended */
    int (*usb_state)(void* ctx);                   /* enum cp_usb_state */
    void (*signal_group)(void* ctx, int sig);      /* only called while alive() said 1 (an unreaped pid is not reused) */
    long long (*now)(void* ctx);                   /* ms, monotonic */
    int (*stopping)(void* ctx);                    /* the service itself is asked to end */
    void (*idle)(void* ctx, int action);           /* between two polls: sleep, status; action = CP_END_* */
};

struct cp_end_state {
    int termed, killed;
    long long term_at, kill_at;
};

/* One step of ending the child; never blocks. 1 = the child is gone (reaped). 0 = it is still there, *action says what
 * the step did or what is being waited for (CP_END_WAIT, CP_END_SIGKILL: sent now, CP_END_HOLD: nothing may be done).
 * The first call sends SIGTERM. SIGKILL is only sent when cp_usb_kill_safe (see cp_end_step). The caller keeps calling
 * it, from a loop that does its other work in between: a child that holds USB resources does not hold the caller. */
static inline int cp_end_poll(const struct cp_end_ops* o, struct cp_end_state* st, long grace_ms, long kill_wait_ms,
                              int* action)
{
    int a;
    long long t;
    *action = CP_END_WAIT;
    if (!o->alive(o->ctx))
        return 1;
    if (!st->termed) {
        o->signal_group(o->ctx, SIGTERM);
        st->termed = 1;
        st->term_at = o->now(o->ctx);
    }
    t = o->now(o->ctx);
    a = cp_end_step(st->killed, t - st->term_at, t - st->kill_at, o->usb_state(o->ctx), grace_ms, kill_wait_ms);
    if (a == CP_END_SIGKILL) {
        o->signal_group(o->ctx, SIGKILL);
        st->killed = 1;
        st->kill_at = t;
    }
    *action = a;
    return 0;
}

/* The blocking form, for the one place that has nothing else to do (the service itself is ending): polls until the
 * child is gone (1), or it is on hold while the service is ending (0: it is left, the next service run finds it by its
 * pid file and does not start another one). */
static inline int cp_end_run(const struct cp_end_ops* o, struct cp_end_state* st, long grace_ms, long kill_wait_ms)
{
    int action;
    for (;;) {
        if (cp_end_poll(o, st, grace_ms, kill_wait_ms, &action))
            return 1;
        if (action == CP_END_HOLD && o->stopping(o->ctx))
            return 0;
        o->idle(o->ctx, action);
    }
}

/* Has the supervisor (native_service) gone? For a child that ends itself when nobody looks after it any more.
 * parent_at_start: getppid() when the child started; supervisor: the pid it was told on its command line (0 = none);
 * ppid_now: getppid() now; kill_rc / kill_errno: the result of kill(supervisor, 0).
 * Two independent signs: the parent changed (reparenting, which is assumed from POSIX and not verified on QNX 6.5), or
 * the supervisor's pid no longer exists (ESRCH; EPERM means it exists). Not detected: a supervisor that is a zombie
 * nobody reaps (kill succeeds), and its pid reused by another process; both are accepted limits. */
static inline int cp_supervisor_gone(long parent_at_start, long supervisor, long ppid_now, int kill_rc, int kill_errno)
{
    if (ppid_now != parent_at_start)
        return 1;
    if (supervisor > 0 && (ppid_now != supervisor || (kill_rc != 0 && kill_errno == ESRCH)))
        return 1;
    return 0;
}

/* The previous service run's nbt_carplay (its pid in pidfile; is_ours: that pid is such a process now, by its command
 * line). 1 = it is still there: no new nbt_carplay may be started. 0 = it is gone (a pid file of a process that is not
 * ours any more is removed: a reused pid is not waited for, and never signalled by the caller). */
static inline int cp_old_child_alive(const char* pidfile, int (*is_ours)(long pid, void* ctx), void* ctx)
{
    long pid = 0;
    FILE* f = fopen(pidfile, "r");
    if (!f)
        return 0;
    if (fscanf(f, "%ld", &pid) != 1)
        pid = 0;
    fclose(f);
    if (pid > 0 && is_ours(pid, ctx))
        return 1;
    remove(pidfile);
    return 0;
}

/* Did a process that has ended leave USB transfers possibly outstanding? Its last state was owned, unresolved, or not known
 * (no file, not its pid): only none and released are a clean end. */
static inline int cp_unclean_end(int state)
{
    return !cp_usb_kill_safe(state);
}

/* The pause after an unclean end is kept in a file (RAM: a reboot clears io-usb too), as "<until_ms>" on the monotonic clock
 * (the same clock in every service run). Still on at now_ms? Text that is not a number: not on (the caller removes it). */
static inline int cp_pause_active(const char* text, long long now_ms)
{
    long long until = 0;
    if (!text || sscanf(text, "%lld", &until) != 1)
        return 0;
    return now_ms < until;
}

#endif
