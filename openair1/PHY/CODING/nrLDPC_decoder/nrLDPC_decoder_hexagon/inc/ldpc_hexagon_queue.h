// SPDX-License-Identifier: LicenseRef-CSSL-1.0
//
// ldpc_hexagon_queue.h — dspqueue packet format shared between ARM stub and
// Hexagon DSP skel.  Included by both ldpc_hexagon_arm.c and ldpc_hexagon_imp.c.
//
// Wire layout:
//   Request  (ARM→DSP): bufs[0]=llr_in (FLUSH_SENDER), bufs[1]=llr_out
//                        msg = ldpc_q_req_t (16 bytes)
//   Response (DSP→ARM): bufs[0]=llr_out (FLUSH_SENDER+INVALIDATE_RECIPIENT+DEREF)
//                        msg = ldpc_q_resp_t (48 bytes)

#ifndef LDPC_HEXAGON_QUEUE_H
#define LDPC_HEXAGON_QUEUE_H

#include <stdint.h>

#define LDPC_QMSG_DECODE  1u
#define LDPC_QMSG_RESULT  2u
#define LDPC_QMSG_STOP    3u  // ARM sends to terminate DSP spinning worker

// Request message sent ARM→DSP for each codeword decode.
// 16 bytes, two buffer references: bufs[0]=llr_in, bufs[1]=llr_out.
typedef struct __attribute__((packed)) {
    uint32_t msg_type;   // LDPC_QMSG_DECODE
    uint8_t  BG;
    uint8_t  R;
    uint8_t  numMaxIter;
    uint8_t  pad0;
    uint16_t Z;
    uint16_t numLLR;
    /* Kprime > 0 and a valid crc_type switch the DSP to CRC termination, matching
     * the reference decoder's criterion. Zero keeps the old parity-check
     * behaviour, which is what the legacy ldpctest path wants (it passes
     * check_crc = NULL and has no CRC to check against). */
    uint16_t Kprime;
    uint8_t  crc_type;
    uint8_t  pad1;
} ldpc_q_req_t;

// Response message sent DSP→ARM when decoding is complete.
// 48 bytes, one buffer reference: bufs[0]=llr_out (flushed).
typedef struct __attribute__((packed)) {
    uint32_t msg_type;      // LDPC_QMSG_RESULT
    uint32_t numIter;
    uint32_t dsp_clk_hz;
    uint32_t skel_version;  // LDPC_SKEL_VERSION — visible to ARM without FARF/logcat
    uint32_t phase_us[8];   // per-phase timing (LDPC_NUM_PHASES = 8)
} ldpc_q_resp_t;

#endif // LDPC_HEXAGON_QUEUE_H
