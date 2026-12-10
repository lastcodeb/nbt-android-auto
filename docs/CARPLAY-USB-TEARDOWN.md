# nbt_carplay: ending the process, and what is not known about the USB stack

`nbt_carplay` holds a connection to the head unit's USB stack (`io-usb`) with transfers that the stack may still be
working on. With `--wireless` the same holds for the bridge board's USB gadget; the relay and AirPlay side are not
involved in this lifecycle.

**Status: a proposal with an open release blocker (see the last section). It has been exercised only against a fake
usbdi on a host, not on the QNX stack and not in a car.**

## What is known and what is not

- On a car, `io-usb` once crashed in its timer list on a transfer of an ended program, and the head unit restarted.
  The code already takes the answer to that: transfers get no time limit inside the stack (`usb_xfer` waits itself), and
  `usb_close` ends running transfers before it disconnects.
- The QNX documentation of `usbd_abort_pipe()`, `usbd_disconnect()` and `usbd_io()` states no time within which an
  aborted transfer is completed, and nothing about transfers outstanding when the client goes. So the case "the stack never
  completes an aborted transfer" has **no known safe terminal action**.

## What the change does

| Step | Where |
|---|---|
| stop requested | SIGTERM/SIGINT handler writes one byte to a pipe (`cp_stop_signal`); a thread sets the flag |
| no new transfer | `usb_close` sets `g_closing` under `g_xm`; submission, `pending` and the count of callers are under the same lock |
| abort and drain | per pipe `usbd_abort_pipe` + wait for the completion callback, two rounds |
| not completed | **the connection is kept**, state file `unresolved`, wait without a limit; nothing is disconnected or freed |
| callers gone | `usb_close` waits for every `usb_xfer` caller to leave |
| disconnect | `usbd_disconnect`, then state `released`; workers are joined; only then `tel_stop` / `audio_stop` |

`--supervised` makes `nbt_carplay` write `none`, `owned`, `unresolved` or `released` (with its pid) to
`/fs/ram3/nbt-aa-native/carplay.usb` (`src/carplay/cp_shutdown.h`).

## What native_service does

- SIGTERM, 5 s grace; SIGKILL only if the file says `none` or `released` (or never: no timed SIGKILL while it may own
  transfers, no override). A missing or foreign state counts as `owned`.
- One non-blocking step per pass of the control loop; status `draining`.
- **Neither another nbt_carplay nor an Android Auto session starts** while the old one is being ended, is still there
  from an earlier service run (`carplay.pid`, checked with `pidin`), or ended without releasing USB (10 s pause:
  experimental, not a proven bound; it is kept in `carplay.pause` so a service restart does not lose it).
- `nbt_carplay` ends itself when the service is gone (`--supervisor <pid>`), so a SIGKILL of the service leaves no
  unsupervised child.
- When the service itself ends it waits at most the grace period and leaves a child that may own USB.

## Not solved (release blocker)

If the stack never completes an aborted transfer, the process stays (idle: CPU, memory, USB connection and the iPhone's
interfaces held), nothing new can start, and the head unit has to be restarted. Teardown **always** has IN transfers with
the stack (`ncm_rx`, `ncm_notify`, the multiplexor read), so this is reached on every normal stop unless `io-usb`
completes aborted IN transfers (for a removed device in particular). To be checked on a car: that `carplay.usb` reaches
`released` after a normal stop and after pulling the iPhone mid-session. Nothing has been measured of what a retained
process does to the vehicle's sleep sequence.

## Tests

`src/carplay/test_usb_lifecycle.c`, `test_usb_host.c`, `test_cp_shutdown.c` (the decisions the service takes), against a
fake usbdi (`src/carplay/test/fake_usbdi.c`; not the QNX stack).
