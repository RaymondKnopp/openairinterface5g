/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*
 * External host, remote front end and server, over the loopback interface and without a
 * radio: a fake front end feeds one external host, which is served to a second one whose
 * port the test uses as the UE does.
 */

#include "gtest/gtest.h"
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>
#include <time.h>
#include <unistd.h>

extern "C" {
#include "executables/ue_low_phy/external.h"
#include "executables/ue_low_phy/link.h"
#include "executables/ue_low_phy/remote.h"
#include "executables/ue_low_phy/serve.h"
}
#include "test_ref.h"

namespace {

constexpr int NB_ANT = 2;
constexpr int PCI = 42;
constexpr uint64_t FIRST_SLOT = 100;
constexpr int MARGIN = 3;
NR_DL_FRAME_PARMS fp;

int n_re()
{
  return fp.N_RB_DL * NR_NB_SC_PER_RB;
}

// Test content of a row, different for each symbol, antenna and direction.
void make_row(c16_t *x, uint64_t k, int ant, int tag)
{
  unsigned seed = 1 + k * 16 + ant * 4 + tag;
  for (int i = 0; i < n_re(); i++) {
    x[i].r = rand_r(&seed) % 16000 - 8000;
    x[i].i = rand_r(&seed) % 16000 - 8000;
  }
}

int max_diff(const c16_t *a, const c16_t *b, int n)
{
  int d = 0;
  for (int i = 0; i < n; i++)
    d = std::max({d, std::abs(a[i].r - b[i].r), std::abs(a[i].i - b[i].i)});
  return d;
}

struct Row {
  c16_t *p = static_cast<c16_t *>(aligned_alloc(64, fp.ofdm_symbol_size * sizeof(c16_t)));
  Row() { memset(p, 0, fp.ofdm_symbol_size * sizeof(c16_t)); }
  Row(const Row &) = delete;
  ~Row() { free(p); }
};

struct ul_slot_t {
  uint32_t used;
  uint32_t ta;
  bool has_prach;
  ue_low_phy_prach_t prach;
};

// The fake Low-PHY. fe is first: the front end handle is the object.
struct fake_t {
  ue_low_phy_frontend_t fe;
  std::mutex m;
  std::condition_variable cv;
  uint64_t next = 0, limit = 0; // symbols
  std::set<uint64_t> drop;
  std::unique_ptr<Row> row[NB_ANT];
  std::map<uint64_t, std::vector<c16_t>> ul; // by symbol * NB_ANT + antenna
  std::map<uint64_t, std::vector<c16_t>> prach_bins;
  std::map<uint64_t, ul_slot_t> ul_slots;
  bool ordered = true;
  uint64_t last_slot = 0;
  int64_t shift = 0;
};

fake_t *F(ue_low_phy_frontend_t *fe)
{
  return reinterpret_cast<fake_t *>(fe);
}

int fake_start(ue_low_phy_frontend_t *)
{
  return 0;
}

int fake_find_cell(ue_low_phy_frontend_t *, int expected_pci, uint32_t, ue_low_phy_cell_t *cell)
{
  usleep(2000);
  if (expected_pci >= 0 && expected_pci != PCI)
    return -1;
  *cell = ue_low_phy_cell_t{};
  cell->pci = PCI;
  return 1;
}

int fake_dl_get(ue_low_phy_frontend_t *fe, uint64_t *abs_sym, const c16_t **rows, int timeout_us)
{
  fake_t *f = F(fe);
  std::unique_lock<std::mutex> l(f->m);
  while (f->drop.count(f->next) && f->next < f->limit)
    f->next++;
  if (f->next >= f->limit) {
    f->cv.wait_for(l, std::chrono::microseconds(timeout_us));
    return 0;
  }
  *abs_sym = f->next++;
  for (int a = 0; a < NB_ANT; a++) {
    make_row(f->row[a]->p, *abs_sym, a, 0);
    rows[a] = f->row[a]->p;
  }
  return 1;
}

int64_t fake_rx_time(ue_low_phy_frontend_t *fe)
{
  std::lock_guard<std::mutex> l(F(fe)->m);
  return F(fe)->next * 1000;
}

void fake_adjust(ue_low_phy_frontend_t *fe, int32_t shift)
{
  std::lock_guard<std::mutex> l(F(fe)->m);
  F(fe)->shift += shift;
}

void fake_ul_symbol(ue_low_phy_frontend_t *fe, uint64_t slot, int symbol, c16_t *const *rows)
{
  std::lock_guard<std::mutex> l(F(fe)->m);
  for (int a = 0; a < NB_ANT; a++)
    F(fe)->ul[(slot * fp.symbols_per_slot + symbol) * NB_ANT + a].assign(rows[a], rows[a] + n_re());
}

void fake_ul_prach(ue_low_phy_frontend_t *fe, uint64_t slot, const ue_low_phy_prach_t *prach, const c16_t *bins)
{
  std::lock_guard<std::mutex> l(F(fe)->m);
  F(fe)->prach_bins[slot].assign(bins, bins + prach->dftlen);
}

void fake_ul_slot(ue_low_phy_frontend_t *fe, uint64_t slot, uint32_t used, const ue_low_phy_prach_t *prach, uint32_t ta)
{
  fake_t *f = F(fe);
  std::lock_guard<std::mutex> l(f->m);
  f->ordered &= f->ul_slots.empty() || slot == f->last_slot + 1;
  f->last_slot = slot;
  f->ul_slots[slot] = {used, ta, prach != nullptr, prach ? *prach : ue_low_phy_prach_t{}};
}

void fake_destroy(ue_low_phy_frontend_t *) {}

class UeLowPhyRemote : public ::testing::Test {
 protected:
  void SetUp() override
  {
    fake.fe = {fake_start, fake_find_cell, fake_dl_get, fake_rx_time, fake_adjust, fake_ul_symbol, fake_ul_prach, fake_ul_slot, fake_destroy};
    fake.next = fake.limit = FIRST_SLOT * fp.symbols_per_slot;
    for (auto &r : fake.row)
      r = std::make_unique<Row>();
    auto neutral = std::make_unique<NR_DL_FRAME_PARMS>(fp);
    ue_low_phy_serve_neutral_rotation(neutral.get());
    served = ue_low_phy_external_create(neutral.get(), &fake.fe);
    ASSERT_EQ(served->start(served), 0);
    address = "127.0.0.1:" + std::to_string(20000 + getpid() % 20000);
    server = ue_low_phy_serve_start(served, &fp, address.c_str(), MARGIN);
    ASSERT_NE(server, nullptr);
  }

  void TearDown() override
  {
    disconnect();
    if (server)
      ue_low_phy_serve_stop(server);
    served->destroy(served);
  }

  void connect(const NR_DL_FRAME_PARMS *ue_fp, int iq_width = 16)
  {
    ue_low_phy_frontend_t *fe = ue_low_phy_remote_create(ue_fp, address.c_str(), iq_width);
    ASSERT_NE(fe, nullptr);
    ue = ue_low_phy_external_create(ue_fp, fe);
    ASSERT_EQ(ue->start(ue), 0);
    ASSERT_EQ(ue_low_phy_client_open(ue->port, &c), 0);
  }

  void disconnect()
  {
    if (!ue)
      return;
    ue_low_phy_client_close(&c);
    ue->destroy(ue);
    ue = nullptr;
  }

  // The radio's clock follows the UE slot by slot, so that nothing is lost for speed.
  void run_to_slot(uint64_t slot)
  {
    for (uint64_t s = fake_slot(); s < slot; s++) {
      {
        std::lock_guard<std::mutex> l(fake.m);
        fake.limit = std::max(fake.limit, (s + 1) * fp.symbols_per_slot);
        fake.cv.notify_all();
      }
      usleep(300);
    }
  }

  // Searches with the radio's clock running until the first downlink symbols arrive.
  bool sync(int pci, ue_low_phy_cell_t *cell)
  {
    const uint32_t req = ue_low_phy_client_request_sync(&c, pci, 1000);
    int rc = 0;
    for (int i = 0; i < 1000 && !rc; i++) {
      run_to_slot(fake_slot() + 1);
      rc = ue_low_phy_client_sync_result(&c, req, cell, 1000);
    }
    return rc == 1;
  }

  uint64_t fake_slot()
  {
    std::lock_guard<std::mutex> l(fake.m);
    return fake.limit / fp.symbols_per_slot;
  }

  bool wait_ul_slot(uint64_t slot)
  {
    for (int i = 0; i < 2000; i++) {
      {
        std::lock_guard<std::mutex> l(fake.m);
        if (!fake.ul_slots.empty() && fake.last_slot >= slot)
          return true;
      }
      usleep(1000);
    }
    return false;
  }

  // Joins some slots from now, and lets the slots before pass: they are sent in order.
  uint64_t join(uint32_t ta)
  {
    const uint64_t first = fake_slot() + 4;
    EXPECT_TRUE(ue_low_phy_client_join(&c, first, ta));
    for (int i = 0; i < 1000 && !ue_low_phy_client_is_timing_master(&c); i++)
      usleep(1000);
    EXPECT_TRUE(ue_low_phy_client_is_timing_master(&c));
    run_to_slot(first - 1);
    return first;
  }

  void post_slot(uint64_t slot, uint32_t used, int prach, uint32_t ta)
  {
    Row row[NB_ANT];
    c16_t *data[NB_ANT] = {row[0].p, row[1].p};
    for (int sym = 0; sym < fp.symbols_per_slot; sym++) {
      if (!(used & (1u << sym)))
        continue;
      for (int a = 0; a < NB_ANT; a++)
        make_row(row[a].p, slot * fp.symbols_per_slot + sym, a, 1);
      ue_low_phy_client_tx_symbol(&c, slot * fp.symbols_per_slot + sym, data, NB_ANT);
    }
    ue_low_phy_client_slot_done(&c, slot, used, prach, ta);
  }

  // Of every symbol of the slot that is in the mask.
  void expect_ul(uint64_t slot, uint32_t used)
  {
    std::lock_guard<std::mutex> l(fake.m);
    ASSERT_EQ(fake.ul_slots.count(slot), 1u);
    EXPECT_EQ(fake.ul_slots[slot].used, used);
    Row expected;
    for (int sym = 0; sym < fp.symbols_per_slot; sym++) {
      if (!(used & (1u << sym)))
        continue;
      const uint64_t k = slot * fp.symbols_per_slot + sym;
      const c16_t rot = fp.symbol_rotation[link_type_ul][(slot % fp.slots_per_subframe) * fp.symbols_per_slot + sym];
      for (int a = 0; a < NB_ANT; a++) {
        make_row(expected.p, k, a, 1);
        rotate_cpx_vector(expected.p, rot, expected.p, n_re(), 15);
        // The server's neutral factor is 32767 / 32768.
        EXPECT_LE(max_diff(fake.ul[k * NB_ANT + a].data(), expected.p, n_re()), 1) << "slot " << slot << " symbol " << sym;
      }
    }
  }

  fake_t fake;
  ue_low_phy_host_t *served = nullptr, *ue = nullptr;
  ue_low_phy_serve_t *server = nullptr;
  ue_low_phy_client_t c{};
  std::string address;
};

class UeLowPhyRemoteWidth : public UeLowPhyRemote, public ::testing::WithParamInterface<int> {};

TEST_P(UeLowPhyRemoteWidth, Downlink)
{
  // Samples up to 8000 have 14 bits. BFP truncates by up to a step in I and in Q; the rotation adds the two.
  const int iq_width = GetParam(), step = iq_width < 14 ? 1 << (14 - iq_width) : 0, tolerance = 3 + (int)(step * M_SQRT2);
  connect(&fp, iq_width);
  ue_low_phy_cell_t cell{};
  ASSERT_TRUE(sync(-1, &cell));
  EXPECT_EQ(cell.pci, PCI);
  const int sps = fp.symbols_per_slot;
  const uint64_t first = fake_slot() + 1, last = first + 45; // beyond a ring and two frames
  const uint64_t lost = (first + 20) * sps + 5;
  {
    std::lock_guard<std::mutex> l(fake.m);
    fake.drop = {lost, lost + 1};
  }
  Row row[NB_ANT], expected;
  c16_t *dst[NB_ANT] = {row[0].p, row[1].p};
  const std::vector<c16_t> zeros(n_re());
  for (uint64_t s = first; s < last; s++) {
    run_to_slot(s + 1);
    ASSERT_EQ(ue_low_phy_client_wait_slot(&c, s, 2000000), 0);
    for (int sym = 0; sym < sps; sym++) {
      const uint64_t k = s * sps + sym;
      ASSERT_TRUE(ue_low_phy_client_rx_symbol(&c, k, dst, NB_ANT));
      for (int a = 0; a < NB_ANT; a++) {
        if (k == lost || k == lost + 1) {
          EXPECT_EQ(max_diff(dst[a], zeros.data(), n_re()), 0) << "a lost symbol is not zero";
          continue;
        }
        make_row(expected.p, k, a, 0);
        ue_low_phy_test_rx_rotation(&fp, s, sym, expected.p);
        EXPECT_LE(max_diff(dst[a], expected.p, n_re()), tolerance) << "slot " << s << " symbol " << sym << " antenna " << a;
      }
    }
  }
  EXPECT_GT(ue->rx_time(ue), 0);
  EXPECT_EQ(ue_low_phy_serve_stats(server).dl_errors, 0u);
}

INSTANTIATE_TEST_SUITE_P(IqWidth, UeLowPhyRemoteWidth, ::testing::Values(16, 14, 12, 9, 8));

TEST_F(UeLowPhyRemote, UnknownIqWidth)
{
  EXPECT_EQ(ue_low_phy_remote_create(&fp, address.c_str(), 7), nullptr);
  EXPECT_EQ(ue_low_phy_remote_create(&fp, address.c_str(), 17), nullptr);
}

TEST_F(UeLowPhyRemote, Uplink)
{
  connect(&fp);
  ue_low_phy_cell_t cell{};
  ASSERT_TRUE(sync(PCI, &cell));
  const uint64_t first = join(600);
  const int dftlen = 1536;
  Row bins;
  make_row(bins.p, 7, 0, 2);
  const uint32_t mask[4] = {0x3fff, 0, 0x3000, 0x0ff1};
  for (int i = 0; i < 40; i++) {
    const uint64_t slot = first + i;
    const int prach = i == 10 ? ue_low_phy_client_tx_prach(&c, slot, 5000, 2000, dftlen, 4, bins.p) : -1;
    ASSERT_EQ(prach >= 0, i == 10);
    if (i == 20)
      ue_low_phy_client_adjust_timing(&c, -7);
    if (i == 25)
      ue_low_phy_client_adjust_timing(&c, 3);
    post_slot(slot, mask[i % 4], prach, 600 + i);
    ASSERT_TRUE(wait_ul_slot(slot));
    run_to_slot(slot - 2);
  }
  for (int i = 0; i < 40; i++)
    expect_ul(first + i, mask[i % 4]);
  const ue_low_phy_serve_stats_t stats = ue_low_phy_serve_stats(server);
  EXPECT_EQ(stats.ul_slots, 40u);
  EXPECT_EQ(stats.ul_slots_missed + stats.ul_slots_late + stats.ul_symbols_lost, 0u);
  EXPECT_GE(stats.margin_min, 0);
  std::lock_guard<std::mutex> l(fake.m);
  EXPECT_TRUE(fake.ordered);
  EXPECT_EQ(fake.shift, -4);
  EXPECT_EQ(fake.ul_slots[first + 39].ta, 639u);
  const ul_slot_t &p = fake.ul_slots[first + 10];
  ASSERT_TRUE(p.has_prach);
  EXPECT_EQ(p.prach.time_offset, 5000);
  EXPECT_EQ(p.prach.ncp, 2000);
  EXPECT_EQ(p.prach.reps, 4);
  ASSERT_EQ(p.prach.dftlen, dftlen);
  EXPECT_EQ(max_diff(fake.prach_bins[first + 10].data(), bins.p, dftlen), 0);
}

// A slot the UE completes after its deadline is not sent; the next ones are.
TEST_F(UeLowPhyRemote, LateUplink)
{
  connect(&fp);
  ue_low_phy_cell_t cell{};
  ASSERT_TRUE(sync(-1, &cell));
  const uint64_t first = join(0);
  post_slot(first, 0x3fff, -1, 0);
  ASSERT_TRUE(wait_ul_slot(first));
  run_to_slot(first + 1); // the deadline of first + 1 is over
  ASSERT_TRUE(wait_ul_slot(first + 1));
  post_slot(first + 1, 0x3fff, -1, 0);
  post_slot(first + 2, 0x3fff, -1, 0);
  ASSERT_TRUE(wait_ul_slot(first + 2));
  expect_ul(first, 0x3fff);
  expect_ul(first + 1, 0);
  expect_ul(first + 2, 0x3fff);
  const ue_low_phy_serve_stats_t stats = ue_low_phy_serve_stats(server);
  EXPECT_EQ(stats.ul_slots, 2u);
  EXPECT_EQ(stats.ul_slots_missed, 1u);
  EXPECT_EQ(stats.ul_slots_late, 1u);
}

// The slot's record overtakes its symbols on the way; a symbol that never comes is left out.
TEST_F(UeLowPhyRemote, RecordBeforeSymbols)
{
  ue_low_phy_addr_t to, from;
  ue_low_phy_link_t *link = ue_low_phy_link_open(address.c_str(), &to);
  ASSERT_NE(link, nullptr);
  ue_low_phy_pkt_hdr_t hdr{};
  hdr.session = 77;
  ue_low_phy_pkt_find_cell_t find = ue_low_phy_link_params(&fp);
  find.request = 1;
  find.expected_pci = -1;
  find.timeout_ms = 1000;
  find.dl_iq_width = 16;
  bool found = false;
  for (int i = 0; i < 500 && !found; i++) {
    hdr.type = UE_LOW_PHY_PKT_FIND_CELL;
    link->send(link, &to, hdr, &find, sizeof(find));
    run_to_slot(fake_slot() + 1);
    while (const ue_low_phy_pkt_t *pkt = link->recv(link, &from, 1000))
      found |= pkt->hdr.type == UE_LOW_PHY_PKT_DL;
  }
  ASSERT_TRUE(found);
  const uint64_t slot = fake_slot() + 4;
  Row row;
  auto send = [&](uint64_t s, uint32_t listed, uint32_t sent) {
    ue_low_phy_pkt_ul_slot_t r{};
    r.used_symbols = listed;
    hdr.slot = s;
    hdr.type = UE_LOW_PHY_PKT_UL_SLOT;
    link->send(link, &to, hdr, &r, sizeof(r));
    usleep(2000);
    hdr.type = UE_LOW_PHY_PKT_UL;
    for (int sym = 0; sym < fp.symbols_per_slot; sym++)
      for (int a = 0; a < NB_ANT && (sent & (1u << sym)); a++) {
        make_row(row.p, s * fp.symbols_per_slot + sym, a, 1);
        const c16_t rot = fp.symbol_rotation[link_type_ul][(s % fp.slots_per_subframe) * fp.symbols_per_slot + sym];
        rotate_cpx_vector(row.p, rot, row.p, n_re(), 15);
        hdr.symbol = sym;
        hdr.ant = a;
        link->send(link, &to, hdr, row.p, n_re() * sizeof(c16_t));
      }
    hdr.symbol = hdr.ant = 0;
  };
  send(slot, 0x3fff, 0x3fff);
  send(slot + 1, 0x3fff, 0x3ffe);
  usleep(5000);
  run_to_slot(slot + 2);
  ASSERT_TRUE(wait_ul_slot(slot + 1));
  expect_ul(slot, 0x3fff);
  expect_ul(slot + 1, 0x3ffe);
  EXPECT_EQ(ue_low_phy_serve_stats(server).ul_slots, 2u);
  EXPECT_EQ(ue_low_phy_serve_stats(server).ul_symbols_lost, 1u);
  link->close(link);
}

TEST_F(UeLowPhyRemote, SearchFailsThenSucceeds)
{
  connect(&fp);
  ue_low_phy_cell_t cell{};
  EXPECT_FALSE(sync(PCI + 1, &cell));
  EXPECT_TRUE(sync(PCI, &cell));
}

TEST_F(UeLowPhyRemote, MismatchRefused)
{
  auto other = std::make_unique<NR_DL_FRAME_PARMS>(fp);
  other->ofdm_offset_divisor *= 2;
  connect(other.get());
  ue_low_phy_cell_t cell{};
  EXPECT_FALSE(sync(-1, &cell));
}

TEST_F(UeLowPhyRemote, NoServer)
{
  ue_low_phy_serve_stop(server);
  server = nullptr;
  connect(&fp);
  ue_low_phy_cell_t cell{};
  const uint32_t req = ue_low_phy_client_request_sync(&c, -1, 100);
  EXPECT_EQ(ue_low_phy_client_sync_result(&c, req, &cell, 3000000), -1);
}

TEST_F(UeLowPhyRemote, UeRestarts)
{
  for (int i = 0; i < 3; i++) {
    connect(&fp);
    ue_low_phy_cell_t cell{};
    ASSERT_TRUE(sync(-1, &cell)) << "start " << i;
    const uint64_t first = join(0), slot = first + 1;
    ue_low_phy_client_adjust_timing(&c, 5);
    run_to_slot(first); // the shift is taken over with a downlink slot
    ASSERT_EQ(ue_low_phy_client_wait_slot(&c, first - 1, 2000000), 0);
    usleep(5000);
    post_slot(first, 0, -1, 0);
    post_slot(slot, 0x3fff, -1, 0);
    ASSERT_TRUE(wait_ul_slot(slot));
    expect_ul(slot, 0x3fff);
    disconnect();
  }
  run_to_slot(fake_slot() + 2);
  usleep(20000);
  std::lock_guard<std::mutex> l(fake.m);
  EXPECT_EQ(fake.shift, 15);
}

} // namespace

int main(int argc, char **argv)
{
  ue_low_phy_test_init(&fp);
  fp.nb_antennas_rx = fp.nb_antennas_tx = NB_ANT;
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
