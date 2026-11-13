#!/bin/bash
# Persistent SSH TUN to the Raspberry Pi. Installed as
# /usr/local/sbin/pi-tunnel-run.sh and supervised by pi-tunnel.service.
set -u

PI_IP="192.168.137.67"
TUN_LOCAL="10.200.0.1"
TUN_REMOTE="10.200.0.2"
PI_USER="quan"
BOOTSTRAP_PORT="2222"
GUARD="/usr/local/bin/pi-tun-guard.sh"
STARTING_FILE="/run/pi-tunnel-starting"
MAX_ATTEMPTS="${PI_TUNNEL_MAX_ATTEMPTS:-6}"
HEALTH_INTERVAL_S="${PI_TUNNEL_HEALTH_INTERVAL_S:-10}"
HEALTH_FAIL_LIMIT="${PI_TUNNEL_HEALTH_FAIL_LIMIT:-8}"

SSH_PID=""
SSH_HOST=""
GATEWAY="$(ip route show default | awk '{print $3; exit}')"
BOOTSTRAP_CANDIDATES=("127.0.0.1")
[ -n "${GATEWAY}" ] && BOOTSTRAP_CANDIDATES+=("${GATEWAY}")

echo "[pi-tunnel] Starting Raspberry Pi tunnel..."
echo "[pi-tunnel] Target Pi: ${PI_IP}"
# Keep the 30 s keepalive timer from restarting a tunnel while this instance
# is still bringing tun0 and its SSH transport up.
printf '%s\n' "$$" >"${STARTING_FILE}"

cleanup_ssh() {
    if [ -n "${SSH_PID}" ] && kill -0 "${SSH_PID}" 2>/dev/null; then
        kill -TERM "${SSH_PID}" 2>/dev/null || true
        for _ in $(seq 1 20); do
            kill -0 "${SSH_PID}" 2>/dev/null || break
            sleep 0.1
        done
        kill -KILL "${SSH_PID}" 2>/dev/null || true
        wait "${SSH_PID}" 2>/dev/null || true
    fi
    SSH_PID=""
}

cleanup_local() {
    # Stop only our TUN SSH client, never every SSH connection to this host.
    pkill -TERM -f "ssh -NT .* -w 0:0 .*${PI_USER}@" 2>/dev/null || true
    # Deleting tun0 also removes its Pi host route. Recreate it once the new
    # tunnel is up: SSH management/gateway traffic reaches Pi through tun0,
    # while camera MJPEG uses the separate Windows Wi-Fi port proxy.
    /usr/sbin/ip link delete tun0 2>/dev/null || true
}

on_exit() {
    cleanup_ssh
    cleanup_local
    rm -f "${STARTING_FILE}"
}

# A signal must terminate this script. Previously the signal trap only cleaned
# up and returned, allowing the script to create a new SSH tunnel while
# systemd was stopping the old unit; systemd then waited 90 seconds and SIGKILLed
# the service and its child SSH process.
trap on_exit EXIT
trap 'exit 143' INT TERM

tcp_probe() {
    local host="$1" port="$2" timeout_s="${3:-3}"
    timeout "${timeout_s}" bash -c "exec 3<>/dev/tcp/${host}/${port}" 2>/dev/null
}

probe_bootstrap() {
    local host="$1"
    timeout 12 ssh -o BatchMode=yes -o ConnectTimeout=6 \
        -o StrictHostKeyChecking=accept-new \
        -i /root/.ssh/wsl_pi_tunnel -p "${BOOTSTRAP_PORT}" \
        "${PI_USER}@${host}" "echo READY" 2>/dev/null | grep -q READY
}

pi_guard() {
    local host="$1"
    echo "[pi-tunnel] [L1] cleaning the Pi TUN state via ${host}..."
    timeout 12 ssh -o BatchMode=yes -o ConnectTimeout=8 \
        -o StrictHostKeyChecking=accept-new \
        -i /root/.ssh/wsl_pi_tunnel -p "${BOOTSTRAP_PORT}" \
        "${PI_USER}@${host}" "sudo -n bash ${GUARD}" 2>&1 | sed 's/^/[pi-tunnel]   /'
}

start_tunnel() {
    local host="$1"
    echo "[pi-tunnel] [L2] opening SSH TUN via ${host}:${BOOTSTRAP_PORT}..."
    /usr/bin/ssh -NT \
        -i /root/.ssh/wsl_pi_tunnel \
        -o BatchMode=yes \
        -o Tunnel=point-to-point \
        -o ExitOnForwardFailure=yes \
        -o ConnectTimeout=10 \
        -o ServerAliveInterval=10 \
        -o ServerAliveCountMax=3 \
        -o TCPKeepAlive=yes \
        -o StrictHostKeyChecking=accept-new \
        -o UserKnownHostsFile=/root/.ssh/known_hosts \
        -w 0:0 -p "${BOOTSTRAP_PORT}" "${PI_USER}@${host}" \
        >/tmp/pi-tunnel-ssh.log 2>&1 &
    SSH_PID=$!
    SSH_HOST="${host}"

    for _ in $(seq 1 40); do
        kill -0 "${SSH_PID}" 2>/dev/null || {
            echo "[pi-tunnel] [L2] SSH exited: $(tail -1 /tmp/pi-tunnel-ssh.log 2>/dev/null)"
            return 1
        }
        /usr/sbin/ip link show tun0 >/dev/null 2>&1 && break
        sleep 0.25
    done
    /usr/sbin/ip link show tun0 >/dev/null 2>&1 || return 1

    /usr/sbin/ip addr replace "${TUN_LOCAL}/30" dev tun0
    /usr/sbin/ip link set tun0 up
    /usr/sbin/ip route replace "${PI_IP}/32" via "${TUN_REMOTE}" dev tun0

    for _ in $(seq 1 12); do
        kill -0 "${SSH_PID}" 2>/dev/null || return 1
        tcp_probe "${TUN_REMOTE}" 22 3 && return 0
        sleep 1
    done
    echo "[pi-tunnel] TCP ${TUN_REMOTE}:22 did not respond through TUN."
    return 1
}

watch_tunnel() {
    local fails=0 rc
    while true; do
        if ! kill -0 "${SSH_PID}" 2>/dev/null; then
            wait "${SSH_PID}" 2>/dev/null || rc=$?
            echo "[pi-tunnel] SSH session exited (rc=${rc:-1})." >&2
            return "${rc:-1}"
        fi
        sleep "${HEALTH_INTERVAL_S}"
        if ! tcp_probe "${TUN_REMOTE}" 22; then
            fails=$((fails + 1))
            echo "[pi-tunnel] TCP probe failed ${fails}/${HEALTH_FAIL_LIMIT}." >&2
            [ "${fails}" -lt "${HEALTH_FAIL_LIMIT}" ] || return 1
        else
            [ "${fails}" -eq 0 ] || echo "[pi-tunnel] TUN path recovered."
            fails=0
        fi
    done
}

for attempt in $(seq 1 "${MAX_ATTEMPTS}"); do
    echo "[pi-tunnel] === attempt ${attempt}/${MAX_ATTEMPTS} ==="
    cleanup_local
    for host in "${BOOTSTRAP_CANDIDATES[@]}"; do
        probe_bootstrap "${host}" || {
            echo "[pi-tunnel] ${host}:${BOOTSTRAP_PORT} is unavailable."
            continue
        }
        pi_guard "${host}"
        if start_tunnel "${host}"; then
            echo "[pi-tunnel] Tunnel ready via ${SSH_HOST}:${BOOTSTRAP_PORT}; Pi=${PI_IP}."
            rm -f "${STARTING_FILE}"
            watch_tunnel
            exit $?
        fi
        cleanup_ssh
        cleanup_local
    done
    wait_s=$((attempt * 2))
    echo "[pi-tunnel] Attempt ${attempt} failed; retrying in ${wait_s}s."
    sleep "${wait_s}"
done

echo "[pi-tunnel] ERROR: tunnel did not recover after ${MAX_ATTEMPTS} attempts." >&2
exit 1
