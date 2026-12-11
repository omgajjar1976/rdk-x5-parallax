# Board recovery (RDK X5)

Keeps the board reachable under load, so that its power never has to be cut (a power cut can damage the SD card).

```
sudo ./install.sh            # install; safe to run again
sudo ./install.sh remove     # take it out again
sudo ./status.sh             # is every part really in force?
```

| Layer | Effect |
|---|---|
| `user.slice` memory limit (80 % of RAM) | the kernel stops the largest program started from a login before the board stalls |
| reserved memory for the system, ssh and the serial console | logins keep working under load |
| watchdog service + `parallax-alive` | no SSH greeting for 2 minutes: clean shutdown and restart |
| hardware watchdog (21 s) | the chip resets the board if the watchdog service stops |
| all SysRq keys on the serial console | by hand: BREAK then `m` (memory), `f` (stop largest), `s` `u` `b` (sync, read-only, restart) |

**Care:** with this installed, stopping or disabling the SSH server restarts the board after 2 minutes. Remove the
protection first. Services started by systemd itself are outside the login memory limit.

This kernel has real-time group scheduling: do not turn on the CPU controller (`CPUWeight=`, `CPUQuota=`), it takes
real-time priority away from the watchdog and every other program.
