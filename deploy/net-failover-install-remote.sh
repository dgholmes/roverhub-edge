#!/bin/sh
# Runs AS ROOT on the edge device. Copied to /tmp and started by
# scripts/install_net_failover.sh. Plain files, nothing quoted through ssh
# (see guide 20's 2026-11-30 incident).
set -e
install -m 0755 /tmp/roverhub-net-failover /usr/local/sbin/roverhub-net-failover
install -m 0644 /tmp/roverhub-net-failover.service /etc/systemd/system/roverhub-net-failover.service
# Settings: written once, never overwritten (yours stay yours).
[ -f /etc/roverhub-net-failover.conf ] || install -m 0644 /tmp/net-failover.conf.example /etc/roverhub-net-failover.conf
# Loose reverse-path filtering, so the standby link's probe replies are not
# dropped: with strict (1) a reply arriving on LTE while WiFi is preferred
# looks spoofed to the kernel, and LTE would always look dead.
install -m 0644 /dev/null /etc/sysctl.d/60-roverhub-net-failover.conf
printf 'net.ipv4.conf.all.rp_filter=2\nnet.ipv4.conf.default.rp_filter=2\n' > /etc/sysctl.d/60-roverhub-net-failover.conf
sysctl -q -p /etc/sysctl.d/60-roverhub-net-failover.conf
for f in /proc/sys/net/ipv4/conf/*/rp_filter; do
    if [ "$(cat "$f")" = 1 ]; then echo 2 > "$f"; fi
done
systemctl daemon-reload
systemctl enable roverhub-net-failover.service
systemctl restart roverhub-net-failover.service
sleep 4
systemctl --no-pager --lines=8 status roverhub-net-failover.service || true
