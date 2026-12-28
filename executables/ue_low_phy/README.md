# UE Low-PHY and frequency-domain UE

With `--ue-fd`, `nr-uesoftmodem` exchanges frequency-domain symbols with a Low-PHY (OFDM, cell search, PRACH) instead of
time-domain samples with a radio. The Low-PHY runs in the same process, or on another machine that has the radio.

| | |
|---|---|
| `host.h`, `port.h` | what the UE threads (`executables/nr-ue-fd.c`) see of a Low-PHY |
| `device.h` | the software Low-PHY on a radio |
| `frontend.h`, `external.c` | a Low-PHY outside of the UE process: interface, and the port served from it |
| `remote.c`, `serve.c` | the two ends of the network link: UE, Low-PHY |
| `link.h`, `link_udp.c`, `link_dpdk.c` | packet format and transports |

## Low-PHY on another machine

```
  machine with the radio                                       UE machine
  radio or VRTSIM <-> nr-uesoftmodem --ue-fd-serve  <------->  nr-uesoftmodem --ue-fd-remote
```

Both processes get the same carrier and antenna options. One UE per server.

| option | |
|---|---|
| `--ue-fd-serve <address:port>` | run only the Low-PHY, for a UE connecting over UDP to this address |
| `--ue-fd-remote <address:port>` | UE with the Low-PHY served there |
| `--ue-fd-serve dpdk,<PCI device>[,core=<n>]` | the same over DPDK, in Ethernet frames |
| `--ue-fd-remote dpdk,<PCI device>,peer=<MAC>[,core=<n>]` | `peer`: MAC address of the server's port |
| `--ue-fd-remote-iq-width <8..15>` | downlink samples in block floating point with this width (default 16: not compressed) |
| `--ue-fd-serve-margin <symbols>` | an uplink slot is closed this long before it starts (default 3) |

At 273 PRB and 30 kHz a receive antenna takes up to 2.9 Gbit/s uncompressed, 1.9 Gbit/s with 10 bits: four antennas need
the compression on a 10 Gbit/s link.

The radio must be a real-time one (VRTSIM or an SDR), not the rfsimulator.

## Example: gNB, VRTSIM and Low-PHY server

`examples` has phy-test configurations with 273 PRB. All commands are for the build directory. Root is needed for the TUN
interface of the UE and for real-time priorities.

| | gNB antennas | UE antennas |
|---|---|---|
| `gnb.vrtsim.273prb.2x2.conf` | 2 TX, 2 RX | 2 TX, 2 RX |
| `gnb.vrtsim.273prb.4x2.conf` | 4 TX, 2 RX | 2 TX, 4 RX |

```
./build_oai -c --ninja --gNB --nrUE
EX=../../../executables/ue_low_phy/examples
CELL="-r 273 --numerology 1 --band 78 -C 3450720000 --ssb 1518 --ue-nb-ant-tx 2 --ue-nb-ant-rx 2 --ue-fd"
SIM="--device.name vrtsim --vrtsim.connection_descriptor /tmp/vrtsim_fd --vrtsim.shm_channel_name vrtsim_fd"
```

On one machine, in this order, each in its own terminal and in the same directory:

```
sudo ./nr-softmodem -O $EX/gnb.vrtsim.273prb.2x2.conf --phy-test $SIM --vrtsim.role server -l 2 -m 16 -M 273 -D 7
sudo ./nr-uesoftmodem $CELL $SIM --vrtsim.role client --ue-fd-serve 127.0.0.1:7700
sudo ./nr-uesoftmodem $CELL --phy-test --ue-fd-remote 127.0.0.1:7700
```

- `--vrtsim.timescale 0.1` on the gNB slows the air interface down, for machines that do not keep up with real time.
- `-l`, `-m`, `-M`: layers, MCS and PRB of the PDSCH; `-D`: bitmap of the downlink slots used in a TDD period;
  `-n 1`: 256QAM MCS table; `--gNBs.[0].min_rxtxtime <k1>`: more slots for the UE between PDSCH and HARQ-ACK.
- In phy-test the gNB writes `reconfig.raw` and `rbconfig.raw`, which the UE reads from its directory. With the UE on another
  machine, copy them there after each start of the gNB.
- The block errors that the gNB counts before the UE is connected are normal.

4 layers, 10-bit samples:

```
CELL="-r 273 --numerology 1 --band 78 -C 3450720000 --ssb 1518 --ue-nb-ant-tx 2 --ue-nb-ant-rx 4 --ue-fd"
CAP="--uecap_file $EX/uecap_4layers.xml"
sudo ./nr-softmodem -O $EX/gnb.vrtsim.273prb.4x2.conf --phy-test $SIM --vrtsim.role server $CAP -n 1 -l 4 -m 10 -M 273 -D 1
sudo ./nr-uesoftmodem $CELL $SIM --vrtsim.role client --ue-fd-serve 127.0.0.1:7700
sudo ./nr-uesoftmodem $CELL --phy-test $CAP --ue-fd-remote 127.0.0.1:7700 --ue-fd-remote-iq-width 10
```

## DPDK

Build with `--cmake-opt -DENABLE_UE_LOW_PHY_DPDK=ON`. `examples/vf.sh` creates a virtual function for the link on each side, so
that the kernel keeps the port. This interrupts whatever uses the port for some seconds.

```
sudo $EX/vf.sh up <netdev> 02:00:00:00:00:01    # Low-PHY machine; prints the PCI address
sudo $EX/vf.sh up <netdev> 02:00:00:00:00:02    # UE machine
... --ue-fd-serve dpdk,<PCI address>,core=<n>
... --ue-fd-remote dpdk,<PCI address>,peer=02:00:00:00:00:01,core=<n>
sudo $EX/vf.sh down <netdev>                    # both, afterwards
```

`core` is for the receiving thread, which polls: it needs a core of its own. For real time at 273 PRB, threads that share
data (gNB transmitter, Low-PHY server) should run on cores with a common L3 cache.
