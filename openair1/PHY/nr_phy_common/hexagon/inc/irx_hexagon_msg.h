/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 *
 * Messages between the ARM side of the Hexagon inner-RX module (nr_irx_hexagon.c) and its DSP side (irx_hexagon_dsp.c).
 * A request is one batch of symbols; with two DSPs each gets the same request and takes its own share of the symbols.
 */

#ifndef IRX_HEXAGON_MSG_H
#define IRX_HEXAGON_MSG_H

#include <stdint.h>

#define IRX_HEX_VERSION 1u
#define IRX_HEX_MAX_SYM 14
#define IRX_HEX_NUM_THREADS 4
#define IRX_HEX_ALIGN 128u // vector and L2 line: no two DSPs, and no two workers, write to the same line

enum { IRX_HEX_MSG_BATCH = 1, IRX_HEX_MSG_STOP, IRX_HEX_MSG_DONE };
enum { IRX_HEX_BUF_RX = 0, IRX_HEX_BUF_CH, IRX_HEX_BUF_CTL, IRX_HEX_BUF_LLR, IRX_HEX_NUM_BUFS };

// one symbol; offsets in elements of the buffer
typedef struct {
  uint32_t rx; // c16: [nb_rx][stride]
  uint32_t ch; // c16: [nb_layers][nb_rx][ch_stride], already in the order of the extracted REs
  uint32_t llr; // int16, a multiple of IRX_HEX_ALIGN bytes
  uint32_t scr_bit; // codeword bit of the first LLR
  uint32_t length, stride, ch_stride;
  int16_t cpe_r, cpe_i;
} irx_hex_sym_t;

// control buffer: the symbols, then the packed descrambling bits
typedef struct {
  irx_hex_sym_t sym[IRX_HEX_MAX_SYM];
  uint32_t scramble[] __attribute__((aligned(128)));
} irx_hex_ctl_t;

typedef struct {
  uint32_t type;
  uint32_t seq;
  uint8_t sym0, nsym; // the symbols of this DSP: sym0 .. sym0 + nsym - 1
  uint8_t nb_layers, nb_rx, mod_order, detector, has_scramble, pad;
  int32_t output_shift;
  float lambda;
} irx_hex_req_t;

typedef struct {
  uint32_t type;
  uint32_t seq;
  uint32_t version;
  int32_t status;
  uint32_t wall_us; // request read to response written
  uint32_t busy_us; // sum over the workers
  uint32_t vtcm; // the stacks and the prepared estimates are in VTCM
} irx_hex_resp_t;

#endif
