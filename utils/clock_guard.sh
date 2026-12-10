#!/bin/bash
#
# Keep the system clock sane on a Jetson whose RTC has no backup battery.
#
# After a long power-off the RTC reads 1970, and its driver loads after
# systemd-timesyncd has restored the saved time, so the clock is reset to 1970
# anyway. Containers started then break in two ways: PostgREST rejects every JWT
# as issued in the future, and when NTP later steps the clock 56 years forward,
# Kong's timer wheel spins through the gap (~15 min at full CPU, serving nothing).
#
# Usage:
#   clock_guard.sh boot   # clock_guard.service, once, before docker.service
#   clock_guard.sh save   # clock_save.timer, every minute
#
# boot restores the last saved time, gives NTP SYNC_BUDGET seconds to correct it,
# then stops timesyncd so the clock never jumps while the stack is running. Without
# internet the robot runs on the saved time until the next boot.
#
set -u

STAMP=/var/lib/botbrain/clock
TIMESYNCD_STAMP=/var/lib/systemd/timesync/clock
RTC_WAIT=5
SYNC_BUDGET=30

# Whole seconds since boot. Unlike bash's $SECONDS it does not jump when the clock
# is set, as it is right below when the saved time is restored.
uptime_s() {
    cut -d. -f1 /proc/uptime
}

save() {
    mkdir -p "$(dirname "$STAMP")"
    touch "$STAMP"
}

boot() {
    local start
    start=$(uptime_s)

    # The RTC driver is a module; wait until it has set the clock (hctosys).
    for _ in $(seq $((RTC_WAIT * 10))); do
        [ "$(cat /sys/class/rtc/rtc0/hctosys 2>/dev/null)" = 1 ] && break
        sleep 0.1
    done

    local last=0 t f
    for f in "$STAMP" "$TIMESYNCD_STAMP"; do
        t=$(stat -c %Y "$f" 2>/dev/null) && [ "$t" -gt "$last" ] && last=$t
    done
    if [ "$(date +%s)" -lt "$last" ]; then
        date -s "@$last" >/dev/null
        echo "Clock restored to the last saved time: $(date)"
    fi

    # timesyncd is not told when NetworkManager brings the network up and retries
    # only every ~30 s, so restart it once there is a route.
    local synced=no
    while [ $(($(uptime_s) - start)) -lt $SYNC_BUDGET ]; do
        if ip route | grep -q "default via"; then
            systemctl restart systemd-timesyncd
            while [ $(($(uptime_s) - start)) -lt $SYNC_BUDGET ]; do
                if [ "$(timedatectl show -p NTPSynchronized --value)" = yes ]; then
                    synced=yes
                    break
                fi
                sleep 0.5
            done
            break
        fi
        sleep 0.5
    done

    systemctl stop systemd-timesyncd
    save

    if [ "$synced" = yes ]; then
        echo "Clock synchronized by NTP after $(($(uptime_s) - start)) s: $(date)"
    else
        echo "No NTP within ${SYNC_BUDGET} s; running on the saved time until the next boot: $(date)"
    fi
}

case "${1:-}" in
    boot) boot ;;
    save) save ;;
    *) echo "Usage: $0 boot|save" >&2; exit 2 ;;
esac
