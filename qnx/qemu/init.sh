# Guest only. QEMU is launched without disks, so hd0 must come from devb-ram.
[ -x /proc/boot/devb-ram ] || exit 1
[ ! -e /dev/hd0 ] || exit 1
echo QNX_RUNNING
uname -a
pipe &
slogger2 &
sleep 1
random &
sleep 1
io-sock &
sleep 1
ifconfig lo0 127.0.0.1 up
devb-ram ram capacity=65536 &
sleep 1
mkqnx6fs -q /dev/hd0 || exit 1
mount -o sync=optional -t qnx6 /dev/hd0 /var || exit 1
dumper -d /var &

export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo0" multicast="true"/></Interfaces></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
