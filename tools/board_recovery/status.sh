#!/usr/bin/env bash
# Is the recovery protection really in force? Run on the board with sudo. Exit 1 if anything is off.
bad=0
check() { if [[ "$2" == $3 ]]; then echo "ok    $1: $2"; else echo "FAIL  $1: \"$2\" (want $3)"; bad=1; fi; }
cg=/sys/fs/cgroup
check "memory limit for logins" "$(cat $cg/user.slice/memory.max 2>/dev/null)" "[0-9]*"
check "memory kept for the system" "$(cat $cg/system.slice/memory.min 2>/dev/null)" "268435456"
check "memory kept for ssh" "$(cat $cg/system.slice/ssh.service/memory.min 2>/dev/null)" "67108864"
check "emergency keys" "$(cat /proc/sys/kernel/sysrq)" "1"
check "kernel reserve (kB)" "$(cat /proc/sys/vm/min_free_kbytes)" "65536"
check "watchdog service" "$(systemctl is-active watchdog)" "active"
pid=$(pgrep -x watchdog | head -1)
check "real-time priority works" "$(chrt -f 1 true 2>/dev/null && echo yes || echo no)" "yes"
check "watchdog priority" "$(ps -o rtprio= -p "${pid:-0}" 2>/dev/null | tr -d ' ')" "1"
check "hardware watchdog held" "$(ls -l /proc/${pid:-0}/fd 2>/dev/null | grep -o '/dev/watchdog0\?' | head -1)" "/dev/watchdog*"
check "alive check" "$(/usr/local/sbin/parallax-alive && echo passes || echo fails)" "passes"
exit $bad
