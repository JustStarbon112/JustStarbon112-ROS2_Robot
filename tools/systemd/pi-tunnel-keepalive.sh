#!/bin/bash
# ============================================================================
# pi-tunnel-keepalive.sh — periodically checks and repairs the tunnel/DDS path.
#
# pi-tunnel.service (systemd) co Restart=always nen tu phuc hoi khi tien trinh
# chet.  Nhung no KHONG phuc hoi duoc khi service bi `systemctl stop` (co
# tinh) — do "pi-tunnel down" goi dung nhu vay, va do app.py cu co the goi.
#
# Script nay chay MOT LAN (oneshot) moi 30s (nhan ra timer):
#   - duong TUN con song  -> khong lam gi.
#   - duong TUN chet     -> bat lai pi-tunnel.service.
#
# Nho: KHONG dat `pi-tunnel down` vao chu ky cua service nay - no se
# restart chinh service dang chay. Muon dung thu cong: `systemctl stop
# pi-tunnel-keepalive.timer` truoc.
# ============================================================================
set -u

TUN_REMOTE="10.200.0.2"
SERVICE="pi-tunnel.service"
DISCOVERY_SERVICE="fastdds-discovery.service"
STARTING_FILE="/run/pi-tunnel-starting"

# Avoid overlapping probes if a reconnect takes longer than expected.
exec 9>/run/lock/pi-tunnel-keepalive.lock
flock -n 9 || exit 0

log() { echo "[keepalive] $*"; }

tunnel_alive() {
    # Interface + route phai ton tai...
    ip link show tun0 >/dev/null 2>&1 || return 1
    ip route get "${TUN_REMOTE}" 2>/dev/null | grep -q "dev tun0" || return 1
    # ...va duong TUN phai thong suot (TCP, khong phai ICMP: ICMP bi treo
    # khi DDS discovery lam burst).
    timeout 4 bash -c "exec 3<>/dev/tcp/${TUN_REMOTE}/22" 2>/dev/null || return 1
    return 0
}

# Startup has its own bounded bootstrap/route checks. Do not race it with a
# second systemctl restart from the 30-second timer.
if [[ -e "${STARTING_FILE}" ]]; then
    marker_pid="$(cat "${STARTING_FILE}" 2>/dev/null || true)"
    service_pid="$(systemctl show -p MainPID --value "${SERVICE}" 2>/dev/null || true)"
    if [[ "${marker_pid}" =~ ^[0-9]+$ && "${marker_pid}" == "${service_pid}" ]] \
        && kill -0 "${marker_pid}" 2>/dev/null; then
        log "Tunnel service PID ${marker_pid} is initializing; defer health action."
        exit 0
    fi
    log "Removing stale tunnel startup marker; checking transport."
    rm -f "${STARTING_FILE}"
fi

discovery_alive() {
    systemctl is-active --quiet "${DISCOVERY_SERVICE}" || return 1
    local unit_cgroup sockets pid command_line process_cgroup
    unit_cgroup="$(systemctl show -p ControlGroup --value "${DISCOVERY_SERVICE}" 2>/dev/null)"
    [[ -n "${unit_cgroup}" ]] || return 1
    sockets="$(ss -H -lunp 'sport = :11812' 2>/dev/null)"
    while IFS= read -r pid; do
        [[ -r "/proc/${pid}/cmdline" && -r "/proc/${pid}/cgroup" ]] || continue
        command_line="$(tr '\0' ' ' < "/proc/${pid}/cmdline" 2>/dev/null)"
        process_cgroup="$(cat "/proc/${pid}/cgroup" 2>/dev/null)"
        [[ "${command_line}" == *"fast-discovery-server -i 0 -l 10.200.0.1 -p 11812"* ]] || continue
        [[ "${process_cgroup}" == *"${unit_cgroup}"* ]] || continue
        return 0
    done < <(grep -oE 'pid=[0-9]+' <<<"${sockets}" | cut -d= -f2)
    return 1
}

if tunnel_alive; then
    log "Tunnel SSH còn sống."
else
    log "TCP probe failed; confirming before restarting ${SERVICE}."
    recovered=0
    for attempt in 1 2 3; do
        sleep 2
        if tunnel_alive; then
            recovered=1
            break
        fi
    done
    if [[ -e "${STARTING_FILE}" ]]; then
        log "Tunnel service entered startup during confirmation; defer restart."
        exit 0
    fi
    if (( recovered )); then
        log "Tunnel recovered during confirmation; no restart."
        exit 0
    fi
    log "Three TCP probes failed; restarting ${SERVICE}."
    systemctl restart "${SERVICE}" >/dev/null 2>&1 || true
    for _ in $(seq 1 15); do
        tunnel_alive && break
        sleep 1
    done
fi

if ! tunnel_alive; then
    log "Tunnel chưa hồi phục; sẽ thử lại ở chu kỳ tiếp theo."
    exit 1
fi

# TCP/SSH can stay healthy while the DDS server is missing or listening on an
# obsolete port. Repair that independently so all hardware topics recover.
if ! discovery_alive; then
    log "Fast DDS discovery endpoint 10.200.0.1:11812 is missing; restarting ${DISCOVERY_SERVICE}."
    systemctl restart "${DISCOVERY_SERVICE}" >/dev/null 2>&1 || true
    for _ in $(seq 1 10); do
        discovery_alive && break
        sleep 1
    done
fi

if ! discovery_alive; then
    log "Fast DDS discovery endpoint is still unavailable; will retry next cycle."
    exit 1
fi
exit 0
