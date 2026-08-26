<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# Building OAI for Qualcomm DragonWing IQ-9/X (ARM)

> Configuration only. For the DL TX datapath on this platform — how precoding and the 7.2
> BFP compression are parallelised, and which plausible optimisations measured *worse* —
> see [dragonwing-tx-path.md](dragonwing-tx-path.md).

This document covers cross-compiling OAI for the ARM cores of the Qualcomm
DragonWing IQ-9/X platform (SA9000P SoC, Kryo 780 / Cortex-A78).
The Hexagon DSP component is not covered here.

The toolchain file is `cmake_targets/cross-arm-dragonwing.cmake`, which uses the
GCC cross-compiler bundled with the Hexagon SDK rather than the Ubuntu package.
The build procedure otherwise follows the same two-step pattern as the generic
ARM64 cross-compile described in `cross-compile.md`.

> **Note on the compiler:** The Hexagon SDK includes two compilers.
> `hexagon-clang` (LLVM 19) targets the **Hexagon DSP only** and cannot produce
> ARM binaries.  The ARM cross-compiler is `aarch64-none-linux-gnu-gcc`
> (Arm GNU Toolchain 11.3.1) located under
> `tools/gcc_tools_64/bin/` in the SDK tree.

[[_TOC_]]

---

## 1 Prerequisites on the build host

### 1.1 Hexagon SDK

The SDK must be installed, defaulting to `/opt/Hexagon_SDK/6.4.0.2`.
Run the SDK's environment script once per shell session (or add to your profile):

```shell
source /opt/Hexagon_SDK/6.4.0.2/setup_sdk_env.source
```

If the SDK is installed elsewhere, pass `-DHEXAGON_SDK_ROOT=<path>` to every
`cmake` invocation in this guide.

### 1.2 OAI native build dependencies

The host machine needs OAI's standard build tools.  If not installed yet:

```shell
cmake_targets/build_oai -I
```

### 1.3 ARM64 target libraries

OAI links against several libraries that must be available for the `aarch64`
architecture at link time.  The standard way is Ubuntu multiarch.

> **Caveat:** The `dpkg --add-architecture` approach requires that your
> apt sources serve `aarch64` packages.  Ubuntu 22.04 / 24.04 on a standard
> x86 host works out of the box via `ports.ubuntu.com`.  If you are on a
> non-standard host, inside a corporate mirror, or inside a container without
> network access, you may need to adapt the sources list below — or provide
> the libraries from the DragonWing device filesystem instead (see
> [Section 4](#4-alternative-sysroot-from-device)).

#### 1.3.1 Enable the arm64 architecture in apt

**Ubuntu 24.04 (Noble)** — the sources are in `ubuntu.sources` format:

```shell
sudo dpkg --add-architecture arm64

# Restrict the existing ubuntu.sources to amd64 only
sudo sed -i '/^Components:/a Architectures: amd64' \
    /etc/apt/sources.list.d/ubuntu.sources

# Add a separate arm64 source pointing to ports.ubuntu.com
sudo tee /etc/apt/sources.list.d/arm-cross-compile-sources.list <<'EOF'
deb [arch=arm64] http://ports.ubuntu.com/ noble main restricted
deb [arch=arm64] http://ports.ubuntu.com/ noble-updates main restricted
deb [arch=arm64] http://ports.ubuntu.com/ noble universe
deb [arch=arm64] http://ports.ubuntu.com/ noble-updates universe
deb [arch=arm64] http://ports.ubuntu.com/ noble multiverse
deb [arch=arm64] http://ports.ubuntu.com/ noble-updates multiverse
deb [arch=arm64] http://ports.ubuntu.com/ noble-backports main restricted universe multiverse
EOF
```

**Ubuntu 22.04 (Jammy)** — sources are still in the old `sources.list` format:

```shell
sudo dpkg --add-architecture arm64

sudo cp /etc/apt/sources.list "/etc/apt/sources.list.$(date).backup"
sudo sed -i -E "s/(deb)\ (http:.+)/\1\ [arch=amd64]\ \2/" \
    /etc/apt/sources.list

sudo tee /etc/apt/sources.list.d/arm-cross-compile-sources.list <<'EOF'
deb [arch=arm64] http://ports.ubuntu.com/ jammy main restricted
deb [arch=arm64] http://ports.ubuntu.com/ jammy-updates main restricted
deb [arch=arm64] http://ports.ubuntu.com/ jammy universe
deb [arch=arm64] http://ports.ubuntu.com/ jammy-updates universe
deb [arch=arm64] http://ports.ubuntu.com/ jammy multiverse
deb [arch=arm64] http://ports.ubuntu.com/ jammy-updates multiverse
deb [arch=arm64] http://ports.ubuntu.com/ jammy-backports main restricted universe multiverse
EOF
```

#### 1.3.2 Install the arm64 packages

```shell
sudo apt-get update
sudo apt-get install --yes \
    libc6-dev-i386 \
    libreadline-dev:arm64 \
    libgnutls28-dev:arm64 \
    libconfig-dev:arm64 \
    libsctp-dev:arm64 \
    libssl-dev:arm64 \
    libtool:arm64 \
    zlib1g-dev:arm64 \
    libyaml-cpp-dev:arm64
```

> **Note:** `libc6-dev-i386` is for the host (code-generation tools), not the
> target.  All other packages with `:arm64` suffix are for the cross-linked
> ARM binaries.

> The list above is believed to be complete but may grow as new OAI features
> are enabled.  If cmake reports a missing package, install `<package>:arm64`
> and re-run cmake.

---

## 2 Build

Both build directories live directly under the OAI repository root.
**Each directory must be created fresh** — `CMAKE_TOOLCHAIN_FILE` is only
honoured on the very first cmake run in a directory.  If a `CMakeCache.txt`
already exists, cmake ignores the toolchain file and silently produces a
native x86 build.

### 2.1 Step 1 — native host tools

These are x86 binaries that cmake runs during the cross-compile step to
generate LDPC processing code and the T-tracer event IDs.

```shell
cd <oai-root>

mkdir build        # must not contain a prior CMakeCache.txt
cd build
cmake ..
make -j$(nproc) generate_T
cd ..
```

### 2.2 Step 2 — cross-compile for DragonWing

```shell
# Remove any previous attempt first — a stale CMakeCache.txt will cause
# CMAKE_TOOLCHAIN_FILE to be ignored with a warning but no error.
rm -rf dragonwing_build
mkdir dragonwing_build
cd dragonwing_build

cmake .. \
    -DCMAKE_TOOLCHAIN_FILE=../cmake_targets/cross-arm-dragonwing.cmake \
    -DNATIVE_DIR=../build

# Example targets — add or remove as needed
make -j$(nproc) nr-softmodem nr-cuup nr-uesoftmodem \
                params_libconfig coding rfsimulator
```

If the Hexagon SDK is not at the default path, add:

```
-DHEXAGON_SDK_ROOT=/your/path/to/Hexagon_SDK/6.4.0.2
```

The `QUALCOMM_DRAGONWING=1` flag is set automatically by the toolchain file and
causes CMake to use `-mcpu=cortex-a78` instead of the generic `-march=armv8.2-a`.

### 2.3 Deploy via adb

```shell
# Verify the device is reachable
adb devices

# Create a destination directory on the device
adb shell mkdir -p /data/oai

# Push the binaries
adb push dragonwing_build/nr-softmodem          /data/oai/
adb push dragonwing_build/nr-cuup               /data/oai/
adb push dragonwing_build/nr-uesoftmodem        /data/oai/

# Push shared libraries that OAI loads at runtime
adb push dragonwing_build/libparams_libconfig.so /data/oai/
adb push dragonwing_build/libcoding.so           /data/oai/
adb push dragonwing_build/librfsimulator.so      /data/oai/

# On the device, set LD_LIBRARY_PATH before running
adb shell "export LD_LIBRARY_PATH=/data/oai && /data/oai/nr-softmodem --help"
```

> **Warning — `adb push` dereferences symlinks.**
> Several OAI device libraries are built as *symlink aliases*: the FHI 7.2
> transport, for instance, is `liboai_transpro.so -> liboran_fhlib_5g.so`, and it
> is the **alias** name that `load_module_shlib()` actually opens at runtime.
> `adb push` copies the link *target's contents* and creates a plain file on the
> device, so the alias silently becomes a frozen snapshot. Refreshing only
> `liboran_fhlib_5g.so` after a rebuild leaves the stale copy in place and the
> loader keeps using it.
>
> The failure mode is nasty: a new `nr-softmodem` calling into an old library
> across a changed signature. When `transport_init()` lost its third
> `eth_params` argument, this produced a `SIGSEGV` in `transport_init` at a
> source line *beyond the end of* `oran_isolate.c` — the giveaway that the
> loaded object did not come from the current tree. `info symbol $pc` under gdb
> names the offending file.

Deploy by resolving symlinks and verifying checksums, rather than pushing
individual files by hand:

```shell
# Push every runtime object, dereferencing aliases (-L) and verifying
for f in nr-softmodem nr-cuup nr-uesoftmodem *.so; do
    [ -e "dragonwing_build/$f" ] || continue
    cp -L "dragonwing_build/$f" "/tmp/$f"          # collapse symlink aliases
    adb push "/tmp/$f" /data/oai/lib/"$f"
done

# Confirm nothing on the device is stale
adb shell "find /data/oai -maxdepth 2 -name '*.so' -exec md5sum {} +" | sort
md5sum dragonwing_build/*.so | sort
```

If the standard system libraries (libgnutls, libssl, libconfig, …) are not
present on the device, they must be pushed alongside the OAI binaries:

```shell
# Example: find and push the arm64 shared libs from the build host
for lib in libgnutls libssl libcrypto libconfig libsctp; do
    find /usr/lib/aarch64-linux-gnu -name "${lib}.so*" -exec \
        adb push {} /data/oai/ \;
done
```

---

## 3 Building for O-RAN FHI 7.2 (DPDK + libxran + armral)

This section covers cross-compiling the three additional libraries needed for
the O-RAN 7.2 fronthaul interface (`-DOAI_FHI72=ON`).  They must be built in
order: DPDK → libxran → armral → OAI.

All libraries are installed into a common staging directory (`~/dw-sysroot`)
so they stay isolated from the host system and can be pushed to the device
together with the OAI binaries.

```shell
export DW_TC=/opt/Hexagon_SDK/6.4.0.2/tools/gcc_tools_64/bin/aarch64-none-linux-gnu
export DW_SYSROOT=$HOME/dw-sysroot
mkdir -p $DW_SYSROOT
```

### 3.1 DPDK

OAI supports two xran release tracks:

| xran release | xran version | DPDK version |
|---|---|---|
| F | 6.1.9  | 20.11.9 |
| K | 11.1.6 | 25.11.2 (minimum 25.07 for RTL8127; xran K technically works down to 22 but see notes below) |

The K release is recommended for new deployments.  The commands below show
the K release; swap version strings for F where noted.

> **Note on DPDK 25.11 for DragonWing:** Upstream RTL8127 support first landed
> in **DPDK 25.07** ([PATCH v3 0/8 net/r8169, June 2025](https://mails.dpdk.org/archives/dev/2025-June/319584.html)).
> Earlier versions (24.11 and older) do not recognise the RTL8127 chip revision
> and fall back to the RTL8126A ops, which does not correctly initialise the
> RTL8127 TX descriptor engine.  Symptoms with older DPDK: `rte_eth_tx_burst`
> returns 0 accepted forever, xran's `xran_tx_from_ring` spin loop traps the
> timing thread, whole gNB stalls.  Use DPDK ≥ 25.07 (25.11.2 recommended).

#### 3.1.1 Build tools

```shell
sudo apt-get install -y meson ninja-build python3-pyelftools
```

#### 3.1.2 Create a meson cross-file

```shell
cat > ~/aarch64-dragonwing.ini <<'EOF'
[binaries]
c          = '/opt/Hexagon_SDK/6.4.0.2/tools/gcc_tools_64/bin/aarch64-none-linux-gnu-gcc'
cpp        = '/opt/Hexagon_SDK/6.4.0.2/tools/gcc_tools_64/bin/aarch64-none-linux-gnu-g++'
ar         = '/opt/Hexagon_SDK/6.4.0.2/tools/gcc_tools_64/bin/aarch64-none-linux-gnu-ar'
strip      = '/opt/Hexagon_SDK/6.4.0.2/tools/gcc_tools_64/bin/aarch64-none-linux-gnu-strip'
pkg-config = 'pkg-config'

[host_machine]
system     = 'linux'
cpu_family = 'aarch64'
cpu        = 'armv8.2-a'
endian     = 'little'

[properties]
# DPDK reads this via meson.get_external_property() when cross-compiling;
# -Dplatform=generic on the command line is ignored in that path.
platform = 'generic'

[built-in options]
c_args        = ['-I/usr/include/aarch64-linux-gnu', '-I/usr/include']
cpp_args      = ['-I/usr/include/aarch64-linux-gnu', '-I/usr/include']
c_link_args   = ['-L/usr/lib/aarch64-linux-gnu']
cpp_link_args = ['-L/usr/lib/aarch64-linux-gnu']
EOF
```

#### 3.1.3 Download, build and install

```shell
cd ~
wget http://fast.dpdk.org/rel/dpdk-25.11.2.tar.xz   # K release
# wget http://fast.dpdk.org/rel/dpdk-20.11.9.tar.xz # F release
tar xf dpdk-25.11.2.tar.xz
cd dpdk-stable-25.11.2

# Always wipe the build directory — meson caches pkg-config results and will
# silently reuse x86 libelf paths if the previous setup run was bad.
rm -rf build-dragonwing

PKG_CONFIG_LIBDIR=/usr/lib/aarch64-linux-gnu/pkgconfig \
meson setup build-dragonwing \
    --cross-file ~/aarch64-dragonwing.ini \
    --prefix=$HOME/dw-sysroot \
    -Dplatform=generic \
    -Ddisable_libs=bpf \
    -Ddisable_drivers=net/ice,net/i40e,net/iavf,net/ixgbe
ninja -C build-dragonwing
ninja -C build-dragonwing install
```

DPDK 25.11 uses ABI version 26; installed libraries are named `librte_*.so.26.0`
(vs `.so.25.0` in DPDK 24.11).  Update any `LD_PRELOAD` snippets accordingly.

> **Note:** `PKG_CONFIG_LIBDIR` replaces (not appends) the pkg-config search
> path, ensuring meson finds arm64 `.pc` files rather than x86 ones.
> `-Ddisable_libs=bpf` drops the libelf dependency (only needed for eBPF
> packet filtering, not for fronthaul use), avoiding the x86/arm64 libelf
> mismatch.  The `-Ddisable_drivers` list trims x86-only NIC drivers;
> add DragonWing-specific PMDs with `-Denable_drivers=...` if needed.

Verify pkg-config can see it:

```shell
PKG_CONFIG_PATH=$DW_SYSROOT/lib/pkgconfig \
    pkg-config --modversion libdpdk
```

#### 3.1.4 RTL8127 support (upstream in DPDK 25.07+)

The DPDK r8169 PMD gained proper RTL8127 support in DPDK 25.07 (`CFG_METHOD_91`,
dedicated `rtl8127_ops`, correct MAC/PHY MCU firmware, TX descriptor engine
initialisation).  No local patches are required when using DPDK ≥ 25.11.2.

If you must build against an older DPDK (e.g. 24.11), the RTL8127 falls back
to the RTL8126A ops, which does not initialise the TX descriptor engine
correctly and produces `rte_eth_tx_burst` returning 0 forever.  The workaround
is documented at [[project_rtl8127_dpdk_tx]] in the auto-memory, but the real
fix is: **upgrade DPDK**.

### 3.2 libxran

#### 3.2.1 Clone and patch

```shell
git clone https://github.com/openairinterface/o-du-phy.git ~/phy
cd ~/phy

# K release — tag must match K_VERSION in radio/fhi_72/CMakeLists.txt exactly
# (the check is VERSION_EQUAL, so an older tag fails configure). As of
# develop 2026.w33 that is 11.1.6.
git checkout 11.1.6
# F release alternative:
# git checkout oran_f_release_v1.9
# git apply ~/openairinterface5g/cmake_targets/tools/oran_fhi_integration_patches/F/oaioran_F.patch
```

**DPDK 25.07+ `__rte_packed` compatibility patch** — required for xran K
release 11.1.1 (and probably F release too).  DPDK 25.07 deprecated the
trailing-attribute form of `__rte_packed`; libxran still uses it, so the
build fails with `error: expected identifier or '(' before ')' token` in
`rte_common.h`.  Restore the old semantics locally by adding an override
right after `#include <rte_common.h>` in `fhi_lib/lib/api/xran_pkt.h`:

```c
#include <rte_common.h>
/* DPDK 25.07+ deprecates trailing-attribute use of __rte_packed in favour
 * of __rte_packed_begin/__rte_packed_end.  Restore the old semantics
 * locally so this header keeps compiling. */
#undef __rte_packed
#define __rte_packed __attribute__((__packed__))
#include <rte_ether.h>
#include <rte_byteorder.h>
```

Not needed if you stay on DPDK 24.11.

**RTL8127 TX retry-limit patch** — required to stop xran hanging when the
RTL8127 briefly can't drain its TX ring (which happens on C-plane bursts,
particularly around PRACH slots).  Upstream `xran_tx_from_ring()` has an
unbounded `while(1) { rte_eth_tx_burst(...); }` that traps the timing
thread if the NIC returns 0 accepted.  Patch `fhi_lib/lib/ethernet/xran_ethdi.c`
to bound the retry count and drop the un-sent mbufs after a limit is
reached:

```c
static inline uint16_t xran_tx_from_ring(int port, struct rte_ring *r)
{
    struct rte_mbuf *mbufs[BURST_SIZE];
    uint16_t dequeued, sent = 0;
    uint32_t remaining;
    long t1 = MLogXRANTick();

    dequeued = rte_ring_dequeue_burst(r, (void **)mbufs, BURST_SIZE, &remaining);
    if (!dequeued)
        return 0;

    uint32_t retry = 0;
    const uint32_t retry_warn  = 0x100;    /* ~256 retries */
    const uint32_t retry_limit = 0x400;    /* ~1024 retries, ~1 ms max */
    while (1) {
        sent += rte_eth_tx_burst(port, 0, &mbufs[sent], dequeued - sent);
        if (sent == dequeued) {
            MLogXRANTask(PID_RADIO_ETH_TX_BURST, t1, MLogXRANTick());
            return remaining;
        }
        if (++retry >= retry_limit) {
            print_err("port %d: rte_eth_tx_burst wedged (sent=%u/%u), "
                      "dropping %u undelivered mbufs to avoid hang",
                      port, sent, dequeued, dequeued - sent);
            for (uint16_t k = sent; k < dequeued; k++)
                rte_pktmbuf_free(mbufs[k]);
            return remaining;
        }
        if ((retry & (retry_warn - 1)) == 0)
            print_err("port %d: rte_eth_tx_burst back-pressure retry=%u sent=%u/%u",
                      port, retry, sent, dequeued);
    }
}
```

Without this patch, RTL8127 TX backpressure hangs the whole gNB.  With the
patch, TX back-pressure produces a bounded ~1 ms timing hiccup and a small
number of dropped packets per burst.  Not a permanent fix but keeps the gNB
running.  See [[project_rtl8127_dpdk_tx]] in auto-memory for details.

#### 3.2.2 Cross-compile

```shell
sudo apt-get install -y libnuma-dev:arm64

cd ~/phy/fhi_lib/lib
make clean

CPATH=/usr/include/aarch64-linux-gnu:/usr/include \
PKG_CONFIG_PATH=$DW_SYSROOT/lib/pkgconfig \
make -j$(nproc) XRAN_LIB_SO=1 \
    CC=${DW_TC}-gcc \
    CPP=${DW_TC}-g++ \
    AR=${DW_TC}-ar \
    AS=${DW_TC}-as \
    LD=${DW_TC}-gcc \
    WIRELESS_SDK_TOOLCHAIN=gcc \
    TARGET=aarch64 \
    RTE_SDK=$DW_SYSROOT \
    XRAN_DIR=~/phy/fhi_lib
```

The output is `~/phy/fhi_lib/lib/build/libxran.so`.

> **Note:** Since o-du-phy PR #4 the Makefile derives `TARGET` from `uname -m`,
> so the value is `aarch64` (it was `armv8` up to tag 11.1.1).  The Makefile
> hardcodes `CC := gcc`,
> `CPP := g++` etc., so the cross-compiler must be passed as **make
> command-line arguments** (after `make`) — not as shell environment variables
> — so they override the Makefile assignments.  `PKG_CONFIG_PATH` and `CPATH`
> must remain shell environment variables: the Makefile invokes pkg-config via
> `$(shell ...)` which inherits the shell environment, and GCC reads `CPATH`
> independently to prepend extra include directories (bridging the gap between
> the SDK GCC's minimal built-in sysroot and the Ubuntu arm64 system headers).
> `RTE_SDK` must point at the **installed** DPDK prefix so pkg-config finds
> `libdpdk.pc` and resolves the correct arm64 include paths.

### 3.3 armral (Arm RAN Acceleration Library)

armral is required by OAI on aarch64 for BFP compression.

```shell
git clone https://git.gitlab.arm.com/networking/ral.git ~/ral
cd ~/ral
git checkout armral-25.01
mkdir build && cd build

cmake .. -GNinja \
    -DCMAKE_TOOLCHAIN_FILE=~/openairinterface5g/cmake_targets/cross-arm-dragonwing.cmake \
    -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_INSTALL_PREFIX=$DW_SYSROOT \
    -DCMAKE_C_FLAGS="-mcpu=cortex-a78+crypto" \
    -DCMAKE_CXX_FLAGS="-mcpu=cortex-a78+crypto"

ninja
ninja install
```

### 3.4 OAI gNB with FHI 7.2

```shell
cd ~/openairinterface5g

# Step 1 — native host tools (skip if already done)
mkdir -p build && cd build && cmake .. && make -j$(nproc) generate_T && cd ..

# Step 2 — DragonWing cross-compile with FHI 7.2
rm -rf dragonwing_build && mkdir dragonwing_build && cd dragonwing_build

PKG_CONFIG_PATH=$DW_SYSROOT/lib/pkgconfig \
cmake .. \
    -DCMAKE_TOOLCHAIN_FILE=../cmake_targets/cross-arm-dragonwing.cmake \
    -DNATIVE_DIR=../build \
    -DOAI_FHI72=ON \
    -Dxran_LOCATION=$HOME/phy/fhi_lib/lib \
    -Darmral_LOCATION=$DW_SYSROOT

make -j$(nproc) nr-softmodem nr-cuup params_libconfig coding oran_fhlib_5g
```

> **Note:** `PKG_CONFIG_PATH` (not `PKG_CONFIG_LIBDIR`) is used here so that
> the ARM DPDK `.pc` file is found *in addition to* the existing system arm64
> packages, rather than replacing them.

### 3.5 linuxptp (ptp4l / phc2sys)

S-plane synchronization requires `ptp4l` and `phc2sys` from linuxptp 3.1.1.
They are not present on the DragonWing by default and must be cross-compiled.

```shell
git clone https://git.code.sf.net/p/linuxptp/code ~/linuxptp
cd ~/linuxptp
git checkout v3.1.1

KBUILD_OUTPUT=/opt/Hexagon_SDK/6.4.0.2/tools/gcc_tools_64/aarch64-none-linux-gnu/libc \
CROSS_COMPILE=${DW_TC}- \
make -j$(nproc) EXTRA_CFLAGS="-mcpu=cortex-a78"
```

> **Note — two common pitfalls when cross-compiling linuxptp:**
>
> 1. Use `EXTRA_CFLAGS`, **not** `CFLAGS`, to add compiler flags.
>    The linuxptp `makefile` defines `CFLAGS = -Wall $(VER) $(incdefs) $(EXTRA_CFLAGS)`.
>    Passing `CFLAGS=...` on the make command line replaces that entire definition,
>    discarding `$(incdefs)` — which contains `-DHAVE_ONESTEP_SYNC` and `-D_GNU_SOURCE`.
>    Without `-DHAVE_ONESTEP_SYNC`, `missing.h` redeclares the enum that the system
>    `net_tstamp.h` already defines, causing a compile error.
>
> 2. Set `KBUILD_OUTPUT` to the cross-compiler sysroot so `incdefs.sh` picks up the
>    ARM `linux/net_tstamp.h` instead of the host x86 one.  `CROSS_COMPILE` must be
>    an environment variable (not a `make CC=` argument) because `incdefs.sh` calls
>    `${CROSS_COMPILE}cpp` in a subshell to discover include paths.

Deploy:

```shell
adb push ~/linuxptp/ptp4l   /usr/sbin/ptp4l
adb push ~/linuxptp/phc2sys /usr/sbin/phc2sys
adb shell chmod +x /usr/sbin/ptp4l /usr/sbin/phc2sys
```

Follow the ptp4l / phc2sys configuration in `doc/ORAN_FHI7.2_Tutorial.md`
(§ "PTP configuration") once the RTL 10G NIC is available.

### 3.6 RTL8127 kernel module

The IQ-9075 EVK uses a Realtek RTL8127A (10 GbE) NIC for the fronthaul connection.
The vendor kernel (`6.18.12-g06f8ab99cf04-dirty`) does not include any RTL8127 driver.
Two options are available, depending on whether hardware timestamping is needed:

| Option | Module | Hardware timestamping | Notes |
|--------|--------|-----------------------|-------|
| A (§ 3.6.1–3.6.5) | mainline `r8169` | **No** — software only | Simpler build |
| B (§ 3.6.6) | Realtek out-of-tree `r8127` | **Yes** — PHC registered | Required for ptp4l hardware mode |

For S-plane synchronisation with `ptp4l`, **use option B**.  Option A is adequate if
only basic connectivity is needed (e.g. rfsimulator, debug access).

Because the vendor kernel has `CONFIG_MODVERSIONS=n` and `CONFIG_MODULE_SIG=n`, the only
requirement for any module to load is that its **version magic string matches exactly**:
`6.18.12-g06f8ab99cf04-dirty SMP preempt mod_unload aarch64`

> **Note:** If QCOM provides a kernel SDK or `kernel-devsrc` package for the IQ-9075
> build, use that instead — it will produce a better-matched module.  The procedure
> below is a best-effort workaround using the mainline source.

#### 3.6.1 Download and configure the kernel source

```shell
cd ~
# Download mainline stable 6.18.12
wget https://cdn.kernel.org/pub/linux/kernel/v6.x/linux-6.18.12.tar.xz
tar xf linux-6.18.12.tar.xz
cd linux-6.18.12

# Seed config from the running device kernel
adb pull /proc/config.gz /tmp/kernel-config.gz
gunzip -f /tmp/kernel-config.gz
cp /tmp/kernel-config .config

# Enable r8169 and its Realtek PHY driver as loadable modules
scripts/config --module CONFIG_R8169
scripts/config --module CONFIG_REALTEK_PHY

# Set LOCALVERSION so vermagic matches the device exactly
scripts/config --set-str CONFIG_LOCALVERSION "-g06f8ab99cf04-dirty"
scripts/config --disable CONFIG_LOCALVERSION_AUTO

# Resolve any new Kconfig options introduced since the device config was made.
# CROSS_COMPILE must be set here so compiler/assembler capability checks (MTE,
# shadow call stack, etc.) are evaluated against the ARM toolchain, not the host.
# Omitting CROSS_COMPILE causes interactive questions during modules_prepare.
make ARCH=arm64 CROSS_COMPILE=${DW_TC}- olddefconfig
```

> **Note:** `olddefconfig` may set `CONFIG_HAVE_RUST=y` if the build host has `rustc`
> installed.  This does not affect the r8169 module build, but if `modules_prepare`
> fails with a Rust-related error, disable it and re-run olddefconfig:
> ```shell
> scripts/config --disable CONFIG_HAVE_RUST
> make ARCH=arm64 CROSS_COMPILE=${DW_TC}- olddefconfig
> ```

#### 3.6.2 Prepare the kernel build tree

```shell
# Builds host scripts (modpost etc.) and generates arch headers.
# Does NOT compile the full kernel.
make ARCH=arm64 CROSS_COMPILE=${DW_TC}- modules_prepare
```

#### 3.6.3 Build r8169.ko and realtek.ko

Two modules are needed: the MAC driver (`r8169`) and the Realtek PHY driver (`realtek`).
The r8169 probe fails with "no dedicated PHY driver found for PHY ID 0x001cc890" if
`realtek.ko` is not loaded first.

```shell
make ARCH=arm64 CROSS_COMPILE=${DW_TC}- M=drivers/net/ethernet/realtek KBUILD_MODPOST_WARN=1 modules
make ARCH=arm64 CROSS_COMPILE=${DW_TC}- M=drivers/net/phy/realtek      KBUILD_MODPOST_WARN=1 modules
```

Outputs: `drivers/net/ethernet/realtek/r8169.ko` and `drivers/net/phy/realtek/realtek.ko`.

> **Note:** `KBUILD_MODPOST_WARN=1` is required because `Module.symvers` does not exist
> (only generated by a full kernel build).  Without it, `modpost` errors on unresolved
> symbols such as `napi_alloc_skb`, `free_irq`, etc.  These are all standard kernel
> exports that are present in the running kernel; since `CONFIG_MODVERSIONS=n` on the
> device there is no CRC check at load time, so the warnings are safe to ignore.

#### 3.6.4 Prepare the firmware

The RTL8127A requires firmware `rtl_nic/rtl8127a-1.fw`.  The build host has it in
compressed form (`linux-firmware` package); decompress before pushing because the vendor
kernel does not support `CONFIG_FW_LOADER_COMPRESS`.

```shell
zstd -d /lib/firmware/rtl_nic/rtl8127a-1.fw.zst -o ~/rtl8127a-1.fw
```

#### 3.6.5 Deploy and load

The modules depend on `libphy.ko` and `mdio-bus.ko`, which are already present in the
device's module tree.  Load order matters: `libphy` → `realtek` → `r8169`.

```shell
# Push modules and firmware
adb push ~/linux-6.18.12/drivers/net/ethernet/realtek/r8169.ko /data/local/tmp/
adb push ~/linux-6.18.12/drivers/net/phy/realtek/realtek.ko    /data/local/tmp/
adb shell mkdir -p /lib/firmware/rtl_nic
adb push ~/rtl8127a-1.fw /lib/firmware/rtl_nic/

# Load in dependency order
adb shell "modprobe libphy && insmod /data/local/tmp/realtek.ko && insmod /data/local/tmp/r8169.ko"

# Verify
adb shell "dmesg | grep -i r8169"
adb shell "ip link show"
```

If the NIC is detected, assign an IP and verify link before proceeding to the DPDK /
ptp4l configuration.  To make the modules persistent across reboots, copy them into the
device module tree:

```shell
adb shell mkdir -p /lib/modules/6.18.12-g06f8ab99cf04-dirty/kernel/drivers/net/ethernet/realtek
adb shell mkdir -p /lib/modules/6.18.12-g06f8ab99cf04-dirty/kernel/drivers/net/phy/realtek
adb push ~/linux-6.18.12/drivers/net/ethernet/realtek/r8169.ko \
    /lib/modules/6.18.12-g06f8ab99cf04-dirty/kernel/drivers/net/ethernet/realtek/
adb push ~/linux-6.18.12/drivers/net/phy/realtek/realtek.ko \
    /lib/modules/6.18.12-g06f8ab99cf04-dirty/kernel/drivers/net/phy/realtek/
adb shell depmod -a
```

#### 3.6.6 Option B — Realtek out-of-tree r8127 driver (hardware timestamping)

Realtek publishes a standalone driver with full PTP/PHC support
(`ptp_clock_info`, hardware timestamp registers).  It replaces both `r8169.ko` and
`realtek.ko` from option A with a single `r8127.ko`.

The upstream Realtek source (`openwrt/rtl8127`) requires several fixes before the
driver works correctly on the DragonWing.  Use the patched fork below instead of
the upstream repo; it already contains all fixes described in the repo's `README.md`:

```shell
cd ~
# TODO: update URL once the fork is published
git clone https://github.com/rtknopp/rtl8127.git
cd rtl8127

make KERNELDIR=~/linux-6.18.12 \
     ARCH=arm64 \
     CROSS_COMPILE=${DW_TC}- \
     KBUILD_MODPOST_WARN=1 \
     ENABLE_PTP_SUPPORT=y \
     modules
```

The fork contains the following fixes relative to `openwrt/rtl8127` v11.015.00
(see `README.md` in the fork for full technical details):

| Fix | Symptom without it |
|-----|--------------------|
| **Kernel 6.15+ API** — `hrtimer_init()` + manual `.function` assignment replaced by `hrtimer_setup()` | Build fails on kernels ≥ 6.15 with "implicit declaration" error |
| **PHC clock initialisation outside spinlock** — `rtl8127_set_local_time()` moved to after `r8127_spin_unlock()` in `rtl8127_hwtstamp_enable()` | `_rtl8127_phc_settime()` re-acquires `phy_lock` while it is already held, causing an RCU stall / spinlock deadlock; PHC stays at 0 while the PTP master uses Unix time, producing ~1.8 s rms offset |
| **Capture engine arm sequence** — `rtl8127_ptp_enable_config()` (PTP_CTL = 0x103F) called *before* writing `0xA640 BIT_15` at probe time; `0xA640` removed from the `hwtstamp_enable()` path entirely | The PHY timestamp pipeline activates only when `0xA640 BIT_15` is written while `PTP_CTL != 0`; writing it with `PTP_CTL = 0` (the upstream sequence) is silently accepted but `PTP_INSR` never signals `TX_TX_INTR` or `RX_TS_INTR` — all timestamps read as zero.  Writing `0xA640` from the `hwtstamp_enable()` path (called on every `SIOCSHWTSTAMP`) causes an infinite link-drop loop: the autoneg restart drops the link, which ptp4l answers with another `SIOCSHWTSTAMP`, which drops the link again |
| **Disable path writes `PTP_CTL = 0x0000`** instead of clearing only `BIT_0` | Clearing `BIT_0` alone leaves the PHY in a partial PTP mode that causes the link partner to time out and drop the link on disable |
| **`rtl8127_ptp_link_up_init()`** — new function called from `rtl8127_link_on_patch` to re-write `PTP_CTL` and `PTP_INER` after any link recovery while hwtstamp is enabled | After a cable pull / reinsert, `PTP_CTL` was not restored; upstream only called `rtl8127_set_local_time()` on link-up, which does not restore PTP capture configuration |

If option A modules are already loaded, unload them first:

```shell
adb shell "rmmod r8169; rmmod realtek"
```

Deploy and load:

```shell
adb push ~/rtl8127/r8127.ko /data/local/tmp/
adb shell "modprobe libphy && insmod /data/local/tmp/r8127.ko"

# Verify hardware timestamping is now available
adb shell "ethtool -T enP1p1s0"
```

Expected output should include `PTP Hardware Clock: 0` and hardware transmit/receive
timestamp modes.  To make persistent across reboots:

```shell
adb shell mkdir -p /lib/modules/6.18.12-g06f8ab99cf04-dirty/kernel/drivers/net/ethernet/realtek
adb push ~/rtl8127/r8127.ko \
    /lib/modules/6.18.12-g06f8ab99cf04-dirty/kernel/drivers/net/ethernet/realtek/
adb shell depmod -a
```

### 3.7 Deploy FHI 7.2 binaries via adb

```shell
adb shell mkdir -p /data/oai/lib

# OAI executables
adb push dragonwing_build/nr-softmodem           /data/oai/
adb push dragonwing_build/liboran_fhlib_5g.so    /data/oai/lib/
adb push dragonwing_build/libparams_libconfig.so /data/oai/lib/
adb push dragonwing_build/libcoding.so           /data/oai/lib/

# DPDK shared libraries
find $DW_SYSROOT/lib -name "librte_*.so*" -exec adb push {} /data/oai/lib/ \;

# dpdk-devbind.py — needed to bind VFs to vfio-pci before starting the gNB.
# Install to /usr/local/bin to match the path used in ORAN_FHI7.2_Tutorial.md.
# Python 3 is already present on the device.
adb push $DW_SYSROOT/bin/dpdk-devbind.py /data/oai/
adb shell "cp /data/oai/dpdk-devbind.py /usr/local/bin/dpdk-devbind.py && chmod +x /usr/local/bin/dpdk-devbind.py"

# xran
adb push ~/phy/fhi_lib/lib/build/libxran.so      /data/oai/lib/

# armral
adb push $DW_SYSROOT/lib/libarmral.so            /data/oai/lib/

# Run with combined LD_LIBRARY_PATH
adb shell "export LD_LIBRARY_PATH=/data/oai/lib && /data/oai/nr-softmodem --help"
```

### 3.8 Runtime setup on the DragonWing

This section covers everything needed to actually start the gNB after the
binaries are deployed.  Run these steps on the host (via `adb shell`) each time
the device is power-cycled.

#### 3.8.1 Hugepage allocation

DPDK requires 2 MB hugepages.  Allocate 2048 pages (4 GB):

```shell
adb shell "echo 2048 > /proc/sys/vm/nr_hugepages"
adb shell "grep HugePages /proc/meminfo"   # confirm HugePages_Free >= 2048
```

To make this persistent across reboots, install a systemd one-shot service:

```shell
cat > /tmp/oai-hugepages.service <<'EOF'
[Unit]
Description=Allocate 2MB hugepages for DPDK/xRAN
DefaultDependencies=no
Before=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/bin/sh -c 'echo 2048 > /proc/sys/vm/nr_hugepages'

[Install]
WantedBy=multi-user.target
EOF

adb push /tmp/oai-hugepages.service /etc/systemd/system/oai-hugepages.service
adb shell "systemctl enable oai-hugepages && systemctl start oai-hugepages"
```

#### 3.8.2 VFIO binding

The RTL8127 must be unbound from the `r8127` kernel driver and rebound to
`vfio-pci` before DPDK can use it.  The setup script handles this along with
two required kernel-parameter tweaks:

```shell
adb push setup_vfio_rtl8127.sh /data/oai/
adb shell "sh /data/oai/setup_vfio_rtl8127.sh"
```

`setup_vfio_rtl8127.sh` content:

```sh
#!/bin/sh
IF_NAME=enP1p1s0
PCI_ADDR=0001:01:00.0
MTU=9000
DPDK_DEVBIND=/usr/local/bin/dpdk-devbind.py

# ARM SMMU has no interrupt remapping; DPDK VFIO TYPE1 requires this opt-in.
echo 1 > /sys/module/vfio_iommu_type1/parameters/allow_unsafe_interrupts

# RTL8127 has no FLR; the only reset method is a PCIe secondary bus reset,
# which drops the PCIe link and leaves the device inaccessible until power
# cycle.  Disable reset so DPDK skips VFIO_DEVICE_RESET entirely.
echo none > /sys/bus/pci/devices/$PCI_ADDR/reset_method

ip link set $IF_NAME up 2>/dev/null || true
ethtool -G $IF_NAME rx 8160 tx 8160 2>/dev/null || true
ip link set $IF_NAME mtu $MTU 2>/dev/null || true
ip link set $IF_NAME down 2>/dev/null || true

echo vfio-pci > /sys/bus/pci/devices/$PCI_ADDR/driver_override 2>/dev/null || true
$DPDK_DEVBIND --unbind $PCI_ADDR
$DPDK_DEVBIND --bind vfio-pci $PCI_ADDR

echo "RTL8127 ($PCI_ADDR) bound to vfio-pci"
$DPDK_DEVBIND --status-dev net
```

> **Why `allow_unsafe_interrupts`:** The ARM SMMU (Qualcomm SA8775P) does not
> implement x86-style interrupt remapping.  Without this flag,
> `vfio_iommu_type1_attach_group` refuses to attach the group and DPDK logs
> `"0001:01:00.0 failed to select IOMMU type"`.  The kernel dmesg shows:
> `"No interrupt remapping support. Use the module param allow_unsafe_interrupts"`.
>
> **Why `reset_method=none`:** RTL8127 has no PCIe Function Level Reset (FLR)
> capability.  DPDK calls `VFIO_DEVICE_RESET` on any device that reports reset
> support.  The kernel falls back to a PCIe secondary bus reset, which kills the
> link for >100 ms; the RTL8127 does not retrain and is left in D3cold — the
> device is inaccessible until a hardware power cycle.  Setting `reset_method=none`
> clears the reset capability flag, causing DPDK to skip `VFIO_DEVICE_RESET`.

#### 3.8.3 DPDK PMD shared-linkage workaround

DPDK was cross-compiled as shared libraries.  At startup, DPDK loads bus and
mempool PMDs from a compiled-in plugin path
(`$DW_SYSROOT/lib/dpdk/pmds-25.0`).  That host path does not exist on the
device, so no bus or mempool PMDs are loaded — DPDK cannot parse PCI address
strings and `rte_pktmbuf_pool_create` fails with no registered ops.

Workaround: preload the four required PMDs via `LD_PRELOAD` before the gNB.
Their ELF constructors register the PCI bus, vdev bus, ring mempool ops, and
r8169 NIC driver before `rte_eal_init()` is called:

```shell
export LD_PRELOAD=\
/data/oai/lib/librte_bus_pci.so.26.0:\
/data/oai/lib/librte_bus_vdev.so.26.0:\
/data/oai/lib/librte_mempool_ring.so.26.0:\
/data/oai/lib/librte_net_r8169.so.26.0
```

> **ABI note:** DPDK 25.11 uses ABI 26 (`.so.26.0`).  If you upgrade from 24.11
> (`.so.25.0`) you must update every `LD_PRELOAD` entry — the two ABIs are not
> forward/backward compatible and mixing them causes "failed to parse device"
> or "Cannot init EAL" panics.

#### 3.8.4 Running nr-softmodem

Always clean stale DPDK hugepage files from previous (especially crashed) runs
before starting — if DPDK panics or is killed, cleanup does not run and the
hugepage files remain, consuming all pages:

```shell
adb shell "cd /data/oai && \
    rm -f /dev/hugepages/fhi_72map_* && \
    rm -rf /var/run/dpdk/fhi_72 && \
    LD_PRELOAD=/data/oai/lib/librte_bus_pci.so.26.0:/data/oai/lib/librte_bus_vdev.so.26.0:/data/oai/lib/librte_mempool_ring.so.26.0:/data/oai/lib/librte_net_r8169.so.26.0 \
    LD_LIBRARY_PATH=/data/oai:/data/oai/lib \
    ./nr-softmodem -O gnb.sa.band77.273prb.fhi72.4x4-benetel550-dragonwing.conf \
        --thread-pool 0,1,2,3 2>&1 | tee /tmp/nr-softmodem.log"
```

#### 3.8.5 gNB configuration for DragonWing

Relevant `fhi_72` parameters:

```
fhi_72 = {
  dpdk_devices    = ("0001:01:00.0");   # RTL8127 PCI address (domain 0001:)
  system_core     = 6;
  io_core         = 7;
  worker_cores    = (5);
  du_addr         = ("88:c9:b3:bc:50:9c");  # DragonWing RTL8127 MAC
  ru_addr         = ("8c:1f:64:d1:11:c0");  # Benetel RAN550 MAC
  mtu             = 9000;
  dpdk_mem_size   = 4096;               # MB — 4 GB of 2 MB hugepages
  dpdk_iova_mode  = "VA";               # required for AArch64 VFIO
  file_prefix     = "fhi_72";
  ...
};
```

`dpdk_iova_mode = "VA"` is required: the ARM SMMU is configured in DMA/VA mode.
Without it DPDK defaults to PA mode, which requires physical address passthrough
and fails under VFIO TYPE1.

> **DragonWing PCI domain:** The RTL8127 is at `0001:01:00.0` (domain `0001:`),
> not the conventional `0000:`.  The xRAN library previously hardcoded
> `-a0000:00:00.0` as a dummy EAL allowlist entry; this was patched to use the
> actual device address from `io_cfg->dpdk_dev[0]` so the VFIO container has a
> real device group attached (required for hugepage IOMMU mappings to succeed).

#### 3.8.6 SR-IOV setup and real-time tuning (Broadcom BCM57414)

This supersedes § 3.8.1 and § 3.8.2 for the Broadcom NIC, which replaced the
RTL8127 (whose r8169 PMD cannot transmit — see § 5).  One PF carries all three
interfaces as VFs: U-plane and C-plane on `vfio-pci`, midhaul on `bnxt_en`.

Nothing here survives a reboot, so run it after every power cycle:

```shell
adb push setup-sriov.sh /data/oai/ && adb shell "sh /data/oai/setup-sriov.sh"
```

`setup-sriov.sh` content:

```sh
#!/bin/sh
# SR-IOV layout, Broadcom BCM57414 port 0.  Re-run after EVERY boot (nothing persists).
#
#   PF   0001:01:00.0 -> bnxt_en   (mandatory: VFs CANNOT be created with PF on vfio-pci)
#   VF0  0001:01:02.0 -> vfio-pci  U-plane   00:11:22:33:44:66   (XRAN_UP_VF = 0)
#   VF1  0001:01:02.1 -> vfio-pci  C-plane   00:11:22:33:44:67   (XRAN_CP_VF = 1)
#   VF2  0001:01:02.2 -> bnxt_en   midhaul   10.10.0.182/8, untagged
#
# MACs match the O-RU's existing /etc/ru_config.cfg (u_plane_du_mac / c_plane_du_mac)
# so NOTHING needs changing on the Benetel.
#
# NOTE: no `vlan 9` on the VFs - libxran inserts VLAN 9 in SOFTWARE on this platform
# (cp_vlan_tag/up_vlan_tag). Setting it here too would double-tag and the RU drops it.
#
# Requires the DT iommu-map fix (~/dragonwing-dt-patch on hafnium) for VF iommu_groups.
PF_PCI=0001:01:00.0
VF0=0001:01:02.0; VF1=0001:01:02.1; VF2=0001:01:02.2
UP_MAC=00:11:22:33:44:66
CP_MAC=00:11:22:33:44:67
MH_MAC=02:00:00:00:81:02; MH_IP=10.10.0.182/8
MTU=9000
CU_HOST=10.0.0.202          # host running the CU/5GC containers
CN_NET=192.168.70.128/26    # 5GC docker net behind it (CU itself is .150)
HK_CORE=0                   # housekeeping core: DPDK control threads get pinned here

# 0. boot-time prerequisites for DPDK/VFIO (neither survives a reboot)
#    - hugepages: nr-softmodem dies silently at xran_init_mbuf_pool without them
#    - allow_unsafe_interrupts: QCOM has no MSI-X remapping, so vfio_iommu_type1
#      refuses to attach a VF's IOMMU group without it (also in /etc/modprobe.d/vfio.conf)
echo 5120 > /sys/kernel/mm/hugepages/hugepages-2048kB/nr_hugepages
echo 1 > /sys/module/vfio_iommu_type1/parameters/allow_unsafe_interrupts 2>/dev/null
rm -f /dev/hugepages/*fhi_72* 2>/dev/null   # stale maps from a crashed run hold pages
rm -rf /run/dpdk/fhi_72 2>/dev/null

modprobe sctp 2>/dev/null   # N2/F1-C need SCTP; not auto-loaded before nr-softmodem

# 0b. CPU governor.  MANDATORY, not an optimisation: the vendor default `schedutil`
#     leaves cores at 1267-2016 MHz of a 2361.6 MHz max, because the DU's per-slot work
#     is short and bursty and schedutil never ramps for it.  Measured 24 TTI
#     "processing delay detected" events under schedutil vs 0 under performance.
for g in /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor; do
  echo performance > $g 2>/dev/null
done

# 0c. Disable PSCI deep idle states.  ALSO MANDATORY.  This board exposes:
#       WFI          exit latency    1 us
#       cpu-sleep-0  exit latency 1450 us
#       cpu-sleep-1  exit latency 1763 us   <- menu governor picks this constantly
#     Waking a core out of cpu-sleep-1 costs up to 1.76 ms, against 50-200 us of actual
#     per-task work, so every thread-pool dispatch (and every per-slot wake of ru_thread /
#     L1_rx / L1_tx) can pay it.  Measured with nr_dlsim -X 4,5,6 -Y1: PHY proc tx
#     2755 us with deep idle on vs 460 us with it off -- the pool went from 4.2x WORSE
#     than single-core to 1.44x better.  nr_ulsim -C3 scaling went 1.09x -> 2.61x.
#     Keep WFI (1 us); disable everything below it.
for c in /sys/devices/system/cpu/cpu[0-9]*/cpuidle; do
  for s in $c/state[1-9]; do
    [ -d "$s" ] && echo 1 > "$s"/disable 2>/dev/null
  done
done

# 1. PF onto bnxt_en
[ -e /sys/bus/pci/devices/$PF_PCI/driver ] && echo $PF_PCI > /sys/bus/pci/devices/$PF_PCI/driver/unbind
echo > /sys/bus/pci/devices/$PF_PCI/driver_override    # must be a newline, not zero-length
echo $PF_PCI > /sys/bus/pci/drivers/bnxt_en/bind 2>/dev/null
sleep 4
PF=$(ls /sys/bus/pci/devices/$PF_PCI/net/ 2>/dev/null | head -1)

# 2. three VFs, host driver kept off them
echo 0 > /sys/bus/pci/devices/$PF_PCI/sriov_drivers_autoprobe
echo 0 > /sys/bus/pci/devices/$PF_PCI/sriov_numvfs
echo 3 > /sys/bus/pci/devices/$PF_PCI/sriov_numvfs
sleep 4

# 3. pin MACs (VF MACs are random otherwise); spoofchk off so libxran may set src MAC
ip link set $PF vf 0 mac $UP_MAC spoofchk off
ip link set $PF vf 1 mac $CP_MAC spoofchk off
ip link set $PF vf 2 mac $MH_MAC spoofchk off
ip link set $PF mtu $MTU 2>/dev/null
ip link set $PF up

# 4. bind drivers.  bnxt VFs need driver_override - a plain `bind` returns ENODEV.
for V in $VF0 $VF1; do
  echo vfio-pci > /sys/bus/pci/devices/$V/driver_override
  echo $V > /sys/bus/pci/drivers/vfio-pci/bind 2>/dev/null
done
echo bnxt_en > /sys/bus/pci/devices/$VF2/driver_override
echo $VF2 > /sys/bus/pci/drivers/bnxt_en/bind 2>/dev/null
sleep 4

# 5. midhaul address via NetworkManager (NM flushes manually-added addresses, and its
#    auto-created "Wired connection N" profiles run DHCP and fight the static config)
MH=$(ls /sys/bus/pci/devices/$VF2/net/ 2>/dev/null | head -1)
ip link set $MH up 2>/dev/null
nmcli -t -f NAME connection show 2>/dev/null | grep -i '^Wired connection' \
  | while read c; do nmcli connection delete "$c" >/dev/null 2>&1; done
nmcli connection delete midhaul >/dev/null 2>&1
nmcli connection add type ethernet ifname $MH con-name midhaul \
  ipv4.method manual ipv4.addresses $MH_IP ipv6.method disabled \
  connection.autoconnect yes >/dev/null 2>&1
nmcli connection up midhaul >/dev/null 2>&1
sleep 3

# 5b. route to the 5GC docker net behind the CU host.  The DU reaches the CU at
#     192.168.70.150 (F1-C on SCTP 38472, hardcoded F1AP_PORT_NUMBER - the
#     remote_n_portc in the .conf is NOT used for F1).  Note .128 is the network
#     address of the /26, not a host.
ip route replace $CN_NET via $CU_HOST dev $MH 2>/dev/null

echo "PF=$PF  midhaul=$MH"
ip -d link show $PF 2>/dev/null | grep -E 'vf [0-2] '
for d in $VF0 $VF1 $VF2; do
  echo "  $d -> $(readlink /sys/bus/pci/devices/$d/driver 2>/dev/null | rev | cut -d/ -f1 | rev)  group $(readlink /sys/bus/pci/devices/$d/iommu_group 2>/dev/null | rev | cut -d/ -f1 | rev)"
done
ip -br addr show $MH 2>/dev/null
ip route show $CN_NET 2>/dev/null

# The DPDK control threads only exist once nr-softmodem runs, so they cannot be pinned
# from here - see pin-dpdk-ctrl.sh for why they must be moved off the ru_thread core.
echo "next: start nr-softmodem, then  /data/oai/pin-dpdk-ctrl.sh $HK_CORE"
```

##### PSCI deep idle: the thread-pool killer

If the OAI thread pool appears to give little or no speed-up on this platform — or
actively makes things *slower* — the cause is almost certainly cpuidle, not the pool.
The board exposes three idle states:

```shell
$ for s in /sys/devices/system/cpu/cpu0/cpuidle/state*; do \
      echo "$(cat $s/name) latency=$(cat $s/latency)us"; done
WFI          latency=1us
cpu-sleep-0  latency=1450us
cpu-sleep-1  latency=1763us     # the menu governor selects this constantly
```

Waking a core out of `cpu-sleep-1` costs up to **1.76 ms**, against 50–200 µs of actual
per-task work.  Every thread-pool dispatch — and every per-slot wake of `ru_thread`,
`L1_rx_thread` or `L1_tx_thread` — can pay it.  Single-core timings are unaffected, so
the symptom is specifically that parallelism fails to help.  Measured with `nr_dlsim`:

| | deep idle ON | deep idle OFF |
|---|---|---|
| `PHY proc tx`, `-X 4,5,6 -Y1` | 2755 µs | **460 µs** |
| vs single core (662 µs) | 4.2× **worse** | 1.44× better |
| `nr_ulsim -C3` 1 layer, total rx | 4323 µs (1.09× scaling) | **1780 µs** (2.61×) |
| `nr_ulsim -C3` 2 layers, total rx | 11930 µs (2.00× scaling) | **8648 µs** (2.72×) |

This is why the pool behaves well on server-class parts (Neoverse, DGX Spark — shallow or
disabled idle states) and poorly on mobile/embedded SoCs.  `setup-sriov.sh` (§ 3.8.6)
disables everything below `WFI` at boot; nothing here persists across a reboot.

> **`cpupower idle-set` does not work here.**  The usual x86 route relies on the
> `intel_idle`/`acpi_idle` drivers; this platform uses `psci_idle`
> (`/sys/devices/system/cpu/cpuidle/current_driver`), and `cpupower` isn't installed on the
> device image either.  Writing the per-state `disable` attributes in sysfs directly is the
> reliable interface on aarch64, which is what the setup script does.

A portable alternative, if you would rather not disable states permanently, is the PM QoS
interface — it works the same on x86 and aarch64 and is what `tuned`'s low-latency profiles
use.  Write a 32-bit microsecond bound to `/dev/cpu_dma_latency` and **keep the descriptor
open**; the constraint is released as soon as it is closed, so it must be held by a live
process:

```shell
# hold a 0 us latency constraint for as long as this shell lives
exec 3<> /dev/cpu_dma_latency
printf '\0\0\0\0' >&3
# ... run the gNB ...
exec 3>&-        # releases the constraint
```

That self-releasing behaviour is the advantage: nothing is left clamped if the process
dies.  The disadvantage is that something must stay alive to hold it, which is why the
setup script uses the sysfs route instead.

> Note the granularity flag interacts with this: with deep idle enabled, coarse tasks
> (`-Y14`) looked *better* because they meant fewer wake-ups.  Once wakes are cheap the
> opposite holds — `-Y1` parallelises properly (PDSCH generation 416 → 206 µs) and `-Y14`
> is no better than no pool at all.  Benchmark granularity only after disabling deep idle.

##### Core assignment

OAI runs `ru_thread`, `L1_rx_thread`, `L1_tx_thread` and the `Tpool*` workers at
**`SCHED_RR` priority 97**; libxran's poll threads run at `SCHED_FIFO` 98.  Equal
priority `SCHED_RR` threads on one core must round-robin even when CPU is
abundant, so the three L1 threads must each get their own core.  Measured with
`/proc/<pid>/task/<tid>/schedstat` over 20 s:

| layout | `ru_thread` wait | per activation |
|---|---|---|
| `ru_thread` + `L1_rx` both on core 4 | 2381 ms | ~69 µs |
| `L1_rx` moved to core 6 | 0.038 ms | ~0 µs |

Five orders of magnitude, at only ~34 % combined utilisation of that core — so
pairing `ru_thread` with `L1_rx` (which some deployments do) is a bad trade.
`schedstat` `wait` is also a far better tuning metric than counting
`processing delay detected` events, which are threshold crossings rare enough
(~0.07/min) to need 45+ minutes per configuration to compare.

The working 8-core layout, with the matching `.conf` keys:

| core | thread | set by |
|---|---|---|
| 0 | housekeeping + DPDK control threads | `pin-dpdk-ctrl.sh` |
| 1,2,3 | L1 thread pool | `--thread-pool 0,1,2` |
| 3 | `L1_tx_thread` | `L1_tx_thread_core` |
| 4 | `ru_thread` | `ru_thread_core` |
| 5 | xran worker | `worker_cores` |
| 6 | `L1_rx_thread` + `system_core` | `L1_rx_thread_core`, `system_core` |
| 7 | xran timing loop | `io_core` (the only `isolcpus` core) |

> **`system_core` is only DPDK's `--main-lcore`.**  It is declared
> `/**< reserved */` in `xran_fh_o_du.h`; libxran merely ORs it into the EAL
> coremask and passes `--main-lcore=N`.  It runs `rte_eal_init()` and then idles
> — xran launches nothing on it.  The comment in `radio/fhi_72/oran-config.c`
> calling it "absolute CPU core ID for DPDK control threads" is wrong: DPDK
> places control threads on the *complement* of the lcore coremask, so they can
> never land there.  It needs neither isolation nor a core of its own.

> **`nohz_full` does not work on the vendor kernel.**  `CONFIG_NO_HZ_FULL` is
> unset (and `CONFIG_RCU_NOCB_CPU` absent entirely), so `nohz_full=` and
> `rcu_nocbs=` on the cmdline are silently ignored — dmesg prints
> "Housekeeping: nohz unsupported. Build with CONFIG_NO_HZ_FULL" and passes them
> to userspace as unknown parameters.  Only `isolcpus=` is honoured
> (`CONFIG_CPU_ISOLATION=y`).  Verify with `/sys/devices/system/cpu/isolated` and
> `/sys/devices/system/cpu/nohz_full` rather than trusting `/proc/cmdline`.

##### Pinning the DPDK control threads

Run this *after* `nr-softmodem` starts — the threads do not exist until then:

```shell
adb shell "/data/oai/pin-dpdk-ctrl.sh 0"
```

`pin-dpdk-ctrl.sh` content:

```sh
#!/bin/sh
# Pin DPDK's control threads off the ru_thread core.
#
# Why this is needed:
#   libxran calls rte_eal_init() from OAI's ru_thread, which is already SCHED_RR
#   prio 97, so the control threads (dpdk-intr, dpdk-mp-msg, dpdk-telemet-v2)
#   INHERIT SCHED_RR 97 - the same priority as ru_thread, L1_rx_thread and
#   L1_tx_thread.  DPDK then places them on the complement of the xran lcore
#   coremask, which on this layout is core 4 - the ru_thread core.
#
#   They are normally dormant (measured 0 runtime / 0 timeslices over 20 s), so
#   this is a latent hazard rather than a live fault.  But sched_rr_timeslice_ms
#   is 100, and equal-priority SCHED_RR threads round-robin, so a single wakeup
#   can hold the core against ru_thread for up to 100 ms = 200 slots at 30 kHz.
#
# Usage:  ./pin-dpdk-ctrl.sh [housekeeping_core]      (default 0)

HK=${1:-0}
TIMEOUT=90

P=""
i=0
while [ $i -lt $TIMEOUT ]; do
    P=$(pgrep -x nr-softmodem | head -1)
    [ -n "$P" ] && break
    i=$((i + 1)); sleep 1
done
if [ -z "$P" ]; then
    echo "pin-dpdk-ctrl: no nr-softmodem process after ${TIMEOUT}s" >&2
    exit 1
fi

# EAL creates the control threads a few seconds into startup; wait for them.
while [ $i -lt $TIMEOUT ]; do
    for t in $(ls /proc/$P/task 2>/dev/null); do
        case "$(cat /proc/$P/task/$t/comm 2>/dev/null)" in
            dpdk-*) i=$TIMEOUT; break ;;
        esac
    done
    [ $i -ge $TIMEOUT ] && break
    i=$((i + 1)); sleep 1
done

n=0
for t in $(ls /proc/$P/task 2>/dev/null); do
    c=$(cat /proc/$P/task/$t/comm 2>/dev/null)
    case "$c" in
        dpdk-*)
            if taskset -pc "$HK" "$t" >/dev/null 2>&1; then
                echo "  pinned $c (tid $t) -> cpu $HK"
                n=$((n + 1))
            else
                echo "  FAILED to pin $c (tid $t)" >&2
            fi
            ;;
    esac
done

if [ "$n" -eq 0 ]; then
    echo "pin-dpdk-ctrl: no dpdk-* threads found in pid $P" >&2
    exit 1
fi
echo "pin-dpdk-ctrl: pinned $n thread(s) to cpu $HK"
```

> Verify with `taskset -pc <tid>`, **not** `ps -o psr`.  `psr` reports the CPU a
> thread last *ran* on, and these threads are dormant, so it keeps showing the
> old core long after the affinity has changed.

---

## 4 Alternative: sysroot from device

If the Ubuntu multiarch packages are not available on the build host, you can
extract the device's root filesystem and use it as a sysroot instead.

```shell
# Pull relevant library directories from the device
adb pull /usr/lib       dragonwing-sysroot/usr/lib
adb pull /usr/include   dragonwing-sysroot/usr/include
adb pull /lib           dragonwing-sysroot/lib

# Then configure cmake with an explicit sysroot (from the repo root)
rm -rf dragonwing_build && mkdir dragonwing_build && cd dragonwing_build
cmake .. \
    -DCMAKE_TOOLCHAIN_FILE=../cmake_targets/cross-arm-dragonwing.cmake \
    -DNATIVE_DIR=../build \
    -DCMAKE_SYSROOT=$(pwd)/../dragonwing-sysroot \
    -DCMAKE_FIND_ROOT_PATH=$(pwd)/../dragonwing-sysroot
```

You will also need to regenerate the pkg-config search path:

```shell
export PKG_CONFIG_LIBDIR=$(pwd)/dragonwing-sysroot/usr/lib/pkgconfig:$(pwd)/dragonwing-sysroot/usr/lib/aarch64-linux-gnu/pkgconfig
```

---

## 5 Troubleshooting

| Symptom | Likely cause | Fix |
|---------|--------------|-----|
| `Could NOT find GnuTLS` | arm64 packages not installed or wrong `PKG_CONFIG_LIBDIR` | Check Section 1.3; verify `pkg-config --list-all` finds arm64 packages |
| `cannot find -lgnutls` at link | Linker not searching `/usr/lib/aarch64-linux-gnu` | Verify that toolchain file `CMAKE_EXE_LINKER_FLAGS_INIT` is being applied |
| `Unsupported architecture` from apt | Host apt sources not configured for arm64 | Redo Section 1.3.1 |
| Binary crashes with `SIGILL` on device | Wrong `-mcpu` / `-march` flag | The toolchain defaults to `cortex-a78`; if running on a Silver (A55) core, add `-DCMAKE_C_FLAGS=-mcpu=cortex-a55` |
| `adb: error: failed to copy` | `/data/oai` directory doesn't exist or no permission | `adb shell mkdir -p /data/oai` or use a writable path like `/data/local/tmp/oai` |
| `EAL: failed to parse device "0001:01:00.0"` | DPDK shared-linkage mode: compiled-in PMD plugin path (`$DW_SYSROOT/lib/dpdk/pmds-26.0`) doesn't exist on the device; PCI bus PMD never loads.  Also fires if `LD_PRELOAD` mixes DPDK 24.11 (`.so.25`) and 25.11 (`.so.26`) libs. | Use `LD_PRELOAD` to force-load `librte_bus_pci.so.26.0` before EAL init (§ 3.8.3); ensure every preload entry matches the DPDK ABI in use |
| `EAL: 0001:01:00.0 failed to select IOMMU type` | ARM SMMU lacks x86-style interrupt remapping; `vfio_iommu_type1` refuses to attach the group | `echo 1 > /sys/module/vfio_iommu_type1/parameters/allow_unsafe_interrupts` (done by setup script, § 3.8.2) |
| `EAL: Driver cannot attach the device` / `Network port doesn't exist` | RTL8127 (0x8127) not in r8169 PMD PCI ID table | Apply the DPDK r8169 PMD patch (§ 3.1.4) |
| `EAL: Getting a vfio_dev_fd for 0001:01:00.0 failed` / device stuck in D3cold | DPDK issued `VFIO_DEVICE_RESET`; the resulting PCIe secondary bus reset dropped the link permanently | Set `reset_method=none` before binding (done by setup script, § 3.8.2); power-cycle to recover a dead device |
| `Cannot create mbuf pool: Invalid argument` (`EINVAL`) | Stale `/dev/hugepages/fhi_72map_*` files from a previous crashed run consuming all hugepages | `rm -f /dev/hugepages/fhi_72map_* && rm -rf /var/run/dpdk/fhi_72`; confirm `HugePages_Free > 0` |
| `Cannot create mbuf pool` with no mempool ops registered | `librte_mempool_ring.so.26.0` not loaded | Add it to `LD_PRELOAD` (§ 3.8.3) |
| `rte_common.h:...error: expected identifier or '(' before ')' token` (compiling libxran) | DPDK 25.07+ deprecated the trailing-attribute form of `__rte_packed`; libxran K release 11.1.1 still uses it | Add `#undef __rte_packed` + `#define __rte_packed __attribute__((__packed__))` right after `#include <rte_common.h>` in `fhi_lib/lib/api/xran_pkt.h` (see § 3.2) |
| `xran_tx_from_ring:... port 0: rte_eth_tx_burst wedged (sent=0/N)` | RTL8127 TX ring can't drain fast enough during C-plane bursts (esp. PRACH slots).  This can spin the timing thread forever if unbounded. | libxran patched to bound retries and drop excess mbufs; timing thread survives but small packet drops occur on bursts.  Investigation ongoing — likely mitigated by reducing per-slot C-plane burst size or by adding software rate-limit in xran. |
