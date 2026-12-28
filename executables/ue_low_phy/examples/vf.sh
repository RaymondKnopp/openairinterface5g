#!/bin/sh
# SPDX-License-Identifier: LicenseRef-CSSL-1.0
#
# One virtual function (VF) of a network port for the DPDK link between a UE and a remote Low-PHY, bound to vfio-pci.
# The port itself stays with the kernel. Run as root, on both machines:
#   vf.sh up <netdev> <MAC of the VF>     prints the PCI address for --ue-fd-serve / --ue-fd-remote dpdk,<address>,...
#   vf.sh down <netdev>                   restores what "up" changed
# UNSAFE_INTERRUPTS=1: for machines without interrupt remapping (vfio-pci refuses the device otherwise).
# Creating VFs can reset the link: whatever uses the port, PTP for instance, is interrupted for some seconds.
[ $# -ge 2 ] && [ -e "/sys/class/net/$2/device/sriov_numvfs" ] || { echo "usage: $0 up <netdev> <MAC> | down <netdev> (a port with SR-IOV)"; exit 1; }
DEV=/sys/class/net/$2/device
STATE=/run/ue-low-phy-vf.$2
UNSAFE=/sys/module/vfio_iommu_type1/parameters/allow_unsafe_interrupts
HUGE=/sys/kernel/mm/hugepages/hugepages-2048kB/nr_hugepages
case $1 in
up)
  [ -n "$3" ] || { echo "MAC address missing"; exit 1; }
  [ "$(cat $DEV/sriov_numvfs)" = 0 ] || { echo "$2 already has VFs: not touched"; exit 1; }
  modprobe vfio-pci 2>/dev/null
  echo "$(cat $DEV/sriov_drivers_autoprobe) $(cat $UNSAFE) $(cat $HUGE)" > $STATE
  echo 0 > $DEV/sriov_drivers_autoprobe
  echo 1 > $DEV/sriov_numvfs || exit 1
  ip link set $2 vf 0 mac $3
  ip link set $2 vf 0 spoofchk off
  # huge pages only where there are none at all
  [ "$(cat /sys/kernel/mm/hugepages/hugepages-*/nr_hugepages | sort -n | tail -1)" = 0 ] && echo 256 > $HUGE
  [ "$UNSAFE_INTERRUPTS" = 1 ] && echo 1 > $UNSAFE
  PCI=$(basename $(readlink $DEV/virtfn0))
  echo vfio-pci > /sys/bus/pci/devices/$PCI/driver_override
  echo $PCI > /sys/bus/pci/drivers_probe
  sleep 1
  echo "VF $PCI, driver $(basename $(readlink /sys/bus/pci/devices/$PCI/driver))"
  ;;
down)
  [ -f $STATE ] || { echo "nothing to restore for $2"; exit 0; }
  read autoprobe unsafe huge < $STATE
  echo 0 > $DEV/sriov_numvfs
  echo $autoprobe > $DEV/sriov_drivers_autoprobe
  echo $unsafe > $UNSAFE
  echo $huge > $HUGE
  rm $STATE
  echo "$2: VFs $(cat $DEV/sriov_numvfs)"
  ;;
*)
  echo "unknown command $1"
  exit 1
  ;;
esac
