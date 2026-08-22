# dspcaps — FastRPC domain capability probe

Answers "which DSP can I actually reach, and what can it do" without needing a DSP-side
skel or code signing: `DSPRPC_GET_DSP_INFO` is served by the FastRPC driver/library, not by
the DSP. Run it first whenever Hexagon work stops working.

## Build

    CC=/opt/Hexagon_SDK/6.4.0.2/tools/arm-gnu-toolchain-13.3.rel1-x86_64-aarch64-none-linux-gnu/bin/aarch64-none-linux-gnu-gcc
    adb pull /usr/lib/libcdsprpc.so.1.0.0 ./libcdsprpc.so
    $CC -O2 -o dspcaps dspcaps.c \
        -I/opt/Hexagon_SDK/6.4.0.2/incs -I/opt/Hexagon_SDK/6.4.0.2/incs/stddef \
        -L. -l:libcdsprpc.so -Wl,--allow-shlib-undefined -Wl,-rpath,/usr/lib

`--allow-shlib-undefined` is required: libcdsprpc pulls in libyaml/libbsd, which exist on
the target but not on the build host.

## Run

    adb push dspcaps /data/oai/
    adb shell 'cd /data/oai && LD_LIBRARY_PATH=/usr/lib ./dspcaps'

## Notes

GDSP0/GDSP1 have NO numeric domain id in remote.h -- only GDSP0_DOMAIN_NAME "gdsp0" and the
URI form "&_dom=gdsp0". Their numeric id must be obtained with
`remote_session_control(FASTRPC_GET_EFFECTIVE_DOMAIN_ID, ...)`; they come back as 5 and 6.
This is why `fastrpc_test -d 5` reports "unable to get domain struct" -- there is no
domain 5 in the static table.

## Baseline observed on IQ-9075, 2026-08-22 (kernel 6.18.21-...-sctp-nohz)

    domain          reachable   HVX   VTCM   note
    ADSP    (0)     yes         0     0      UNSIGNED_PD_SUPPORT=0 (signed only)
    CDSP    (3)     NO          -     -      DOMAIN_SUPPORT=1, all other queries 0x72
    CDSP1   (4)     NO          -     -      same
    gdsp0   (5)     no          0     0      DOMAIN_SUPPORT=0
    gdsp1   (6)     no          0     0      DOMAIN_SUPPORT=0

i.e. no reachable HVX engine. CDSP is the only path to HVX+VTCM and its glink endpoints
fail at probe: both qcom_smd_qrtr (IPCRTR) and qcom,fastrpc report "failed to create
endpoint" / -ENOMEM for 26300000 (cdsp0) and 2a300000 (cdsp1), while 20c00000/21c00000
(gpdsp) and 30000000 (adsp) succeed. The DSPs themselves boot ("remote processor cdsp is
now up") with no crash or SSR.
