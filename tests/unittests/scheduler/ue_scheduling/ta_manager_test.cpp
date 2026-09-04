/*
 *
 * Copyright 2021-2026 Software Radio Systems Limited
 *
 * This file is part of srsRAN.
 *
 * srsRAN is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as
 * published by the Free Software Foundation, either version 3 of
 * the License, or (at your option) any later version.
 *
 * srsRAN is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * A copy of the GNU Affero General Public License can be found in
 * the LICENSE file in the top-level directory of this distribution
 * and at http://www.gnu.org/licenses/.
 *
 */

#include "lib/scheduler/config/logical_channel_config_pool.h"
#include "lib/scheduler/ue_context/ta_manager.h"
#include "tests/unittests/scheduler/test_utils/config_generators.h"
#include "tests/unittests/scheduler/test_utils/indication_generators.h"
#include "srsran/ran/duplex_mode.h"
#include "srsran/support/test_utils.h"
#include <gtest/gtest.h>

using namespace srsran;

class ta_manager_tester : public ::testing::TestWithParam<duplex_mode>
{
protected:
  ta_manager_tester() :
    ul_scs(GetParam() == duplex_mode::FDD ? subcarrier_spacing::kHz15 : subcarrier_spacing::kHz30),
    ue_lc_chs(lc_ch_sys.create_ue(to_du_ue_index(0), ul_scs, false, cfg_pool.create({}))),
    ta_mgr(expert_cfg.ue.ta_control, ul_scs, time_alignment_group::id_t{0}, &ue_lc_chs),
    current_sl(to_numerology_value(ul_scs), test_rgen::uniform_int<unsigned>(0, 10239))
  {
    run_slot();
  }

  /// Computes the N_TA update i.e. N_TA_new - N_TA_old value in T_C units, which will result in new TA command
  /// (new_ta_cmd) being computed by the TA manager.
  int64_t compute_n_ta_diff_leading_to_new_ta_cmd(uint8_t new_ta_cmd)
  {
    return static_cast<int64_t>(std::round(static_cast<double>(((static_cast<int64_t>(new_ta_cmd) - 31) * 16 * 64)) /
                                           static_cast<double>(pow2(to_numerology_value(ul_scs)))));
  }

  void run_slot()
  {
    current_sl++;
    ta_mgr.slot_indication(current_sl);
  }

  std::optional<dl_msg_lc_info> fetch_ta_cmd_mac_ce_allocation()
  {
    static const lcid_dl_sch_t lcid            = lcid_dl_sch_t::TA_CMD;
    static const unsigned      remaining_bytes = lcid.sizeof_ce() + FIXED_SIZED_MAC_CE_SUBHEADER_SIZE + 3;
    dl_msg_lc_info             subpdu{};
    if (ue_lc_chs.allocate_mac_ce(subpdu, remaining_bytes) > 0) {
      return subpdu;
    }
    return {};
  }

  subcarrier_spacing            ul_scs;
  scheduler_expert_config       expert_cfg = config_helpers::make_default_scheduler_expert_config();
  logical_channel_config_pool   cfg_pool;
  logical_channel_system        lc_ch_sys;
  ue_logical_channel_repository ue_lc_chs;
  ta_manager                    ta_mgr;
  slot_point                    current_sl;
};

TEST_P(ta_manager_tester, ta_cmd_is_not_triggered_when_reported_ul_n_ta_update_indication_has_low_sinr)
{
  const uint8_t      new_ta_cmd = 33;
  static const float ul_sinr    = expert_cfg.ue.ta_control.update_measurement_ul_sinr_threshold - 10;
  ta_mgr.handle_ul_n_ta_update_indication(
      time_alignment_group::id_t{0}, compute_n_ta_diff_leading_to_new_ta_cmd(new_ta_cmd), ul_sinr);

  for (unsigned count = 0; count < expert_cfg.ue.ta_control.measurement_period * 2; ++count) {
    run_slot();
    ASSERT_TRUE(not fetch_ta_cmd_mac_ce_allocation().has_value()) << "TA command should not be triggered";
  }
}

TEST_P(ta_manager_tester, ta_cmd_is_not_triggered_when_no_ul_n_ta_update_indication_are_reported)
{
  for (unsigned count = 0; count < expert_cfg.ue.ta_control.measurement_period * 2; ++count) {
    run_slot();
    ASSERT_TRUE(not fetch_ta_cmd_mac_ce_allocation().has_value()) << "TA command should not be triggered";
  }
}

TEST_P(ta_manager_tester, ta_cmd_is_successfully_triggered)
{
  const uint8_t      new_ta_cmd = 33;
  static const float ul_sinr    = expert_cfg.ue.ta_control.update_measurement_ul_sinr_threshold + 10;
  ta_mgr.handle_ul_n_ta_update_indication(
      time_alignment_group::id_t{0}, compute_n_ta_diff_leading_to_new_ta_cmd(new_ta_cmd), ul_sinr);

  std::optional<dl_msg_lc_info> ta_cmd_mac_ce_alloc;
  for (unsigned count = 0; count < expert_cfg.ue.ta_control.measurement_period * 2; ++count) {
    run_slot();
    ta_cmd_mac_ce_alloc = fetch_ta_cmd_mac_ce_allocation();
    if (ta_cmd_mac_ce_alloc.has_value()) {
      break;
    }
  }
  ASSERT_TRUE(ta_cmd_mac_ce_alloc.has_value()) << "Missing TA command CE allocation";
  ASSERT_TRUE(ta_cmd_mac_ce_alloc->lcid == lcid_dl_sch_t::TA_CMD) << "TA command is not be triggered";
  ASSERT_TRUE(std::holds_alternative<ta_cmd_ce_payload>(ta_cmd_mac_ce_alloc->ce_payload))
      << "TA command CE payload is absent";
  auto ta_cmd_ce = std::get<ta_cmd_ce_payload>(ta_cmd_mac_ce_alloc->ce_payload);
  ASSERT_EQ(ta_cmd_ce.ta_cmd, new_ta_cmd) << "New TA command does not match the expected TA command value";
}

TEST_P(ta_manager_tester, verify_computed_new_ta_cmd_based_on_multiple_n_ta_diff_reported)
{
  // Expected value. Average of ta_values_reported excluding the outlier 45.
  const unsigned expected_new_ta_cmd = 34;

  // TA values used to compute N_TA diff to be reported.
  const std::vector<uint8_t> ta_values_reported = {34, 35, 43, 34, 33};
  const float                ul_sinr            = expert_cfg.ue.ta_control.update_measurement_ul_sinr_threshold + 10;
  for (const auto ta : ta_values_reported) {
    ta_mgr.handle_ul_n_ta_update_indication(
        time_alignment_group::id_t{0}, compute_n_ta_diff_leading_to_new_ta_cmd(ta), ul_sinr);
  }

  std::optional<dl_msg_lc_info> ta_cmd_mac_ce_alloc;
  for (unsigned count = 0; count < expert_cfg.ue.ta_control.measurement_period * 4; ++count) {
    run_slot();
    ta_cmd_mac_ce_alloc = fetch_ta_cmd_mac_ce_allocation();
    if (ta_cmd_mac_ce_alloc.has_value()) {
      break;
    }
  }
  ASSERT_TRUE(ta_cmd_mac_ce_alloc.has_value()) << "Missing TA command CE allocation";
  ASSERT_TRUE(ta_cmd_mac_ce_alloc->lcid == lcid_dl_sch_t::TA_CMD) << "TA command is not be triggered";
  ASSERT_TRUE(std::holds_alternative<ta_cmd_ce_payload>(ta_cmd_mac_ce_alloc->ce_payload))
      << "TA command CE payload is absent";
  auto ta_cmd_ce = std::get<ta_cmd_ce_payload>(ta_cmd_mac_ce_alloc->ce_payload);
  ASSERT_EQ(ta_cmd_ce.ta_cmd, expected_new_ta_cmd) << "New TA command does not match the expected TA command value";
}

TEST_P(ta_manager_tester, reconstructed_ta_distinguishes_unknown_rar_from_zero)
{
  const auto rnti = to_rnti(0x4701);
  ta_mgr.set_rnti(rnti);
  EXPECT_FALSE(ta_mgr.get_n_ta_accumulated().has_value());
  ta_manager::register_initial_ta(rnti, 0);
  ta_mgr.set_rnti(rnti);
  ASSERT_TRUE(ta_mgr.get_n_ta_accumulated().has_value());
  EXPECT_EQ(*ta_mgr.get_n_ta_accumulated(), 0);
}

TEST_P(ta_manager_tester, reconstructed_ta_counts_allocated_not_pending_or_replaced_commands)
{
  const auto rnti = to_rnti(0x4702);
  const auto tag = time_alignment_group::id_t{0};
  const int64_t step = 1024 / pow2(to_numerology_value(ul_scs));
  ta_manager::register_initial_ta(rnti, 20);
  ta_mgr.set_rnti(rnti);
  ASSERT_EQ(ta_mgr.get_n_ta_accumulated(), std::optional<int64_t>{20 * step});
  // Both commands are accepted, but the second replaces the first in the pending queue.
  ASSERT_TRUE(ue_lc_chs.handle_mac_ce_indication(
      {.ce_lcid = lcid_dl_sch_t::TA_CMD, .ce_payload = ta_cmd_ce_payload{.tag_id = tag, .ta_cmd = 33}}));
  ASSERT_TRUE(ue_lc_chs.handle_mac_ce_indication(
      {.ce_lcid = lcid_dl_sch_t::TA_CMD, .ce_payload = ta_cmd_ce_payload{.tag_id = tag, .ta_cmd = 34}}));
  EXPECT_EQ(ta_mgr.get_n_ta_accumulated(), std::optional<int64_t>{20 * step});
  dl_msg_lc_info no_space;
  EXPECT_EQ(ue_lc_chs.allocate_mac_ce(no_space, 0), 0U);
  EXPECT_EQ(ta_mgr.get_n_ta_accumulated(), std::optional<int64_t>{20 * step});
  ASSERT_TRUE(fetch_ta_cmd_mac_ce_allocation().has_value());
  EXPECT_EQ(ta_mgr.get_n_ta_accumulated(), std::optional<int64_t>{23 * step});
  EXPECT_FALSE(fetch_ta_cmd_mac_ce_allocation().has_value());
  EXPECT_EQ(ta_mgr.get_n_ta_accumulated(), std::optional<int64_t>{23 * step});

  ASSERT_TRUE(ue_lc_chs.handle_mac_ce_indication(
      {.ce_lcid = lcid_dl_sch_t::TA_CMD, .ce_payload = ta_cmd_ce_payload{.tag_id = tag, .ta_cmd = 29}}));
  ASSERT_TRUE(fetch_ta_cmd_mac_ce_allocation().has_value());
  EXPECT_EQ(ta_mgr.get_n_ta_accumulated(), std::optional<int64_t>{21 * step});
  EXPECT_NEAR(phy_time_unit::from_units_of_Tc(*ta_mgr.get_n_ta_accumulated()).to_seconds() * 1e9,
              21.0 * 520.8333333333333 / pow2(to_numerology_value(ul_scs)), 1e-6);
}

TEST_P(ta_manager_tester, negative_reconstruction_saturates_at_zero_without_unsigned_wraparound)
{
  const auto rnti = to_rnti(0x4703);
  ta_manager::register_initial_ta(rnti, 0);
  ta_mgr.set_rnti(rnti);
  ASSERT_TRUE(ue_lc_chs.handle_mac_ce_indication(
      {.ce_lcid = lcid_dl_sch_t::TA_CMD,
       .ce_payload = ta_cmd_ce_payload{.tag_id = time_alignment_group::id_t{0}, .ta_cmd = 30}}));
  ASSERT_TRUE(fetch_ta_cmd_mac_ce_allocation().has_value());
  EXPECT_EQ(ta_mgr.get_n_ta_accumulated(), std::optional<int64_t>{0});
}

INSTANTIATE_TEST_SUITE_P(ue_scheduler_test, ta_manager_tester, testing::Values(duplex_mode::TDD, duplex_mode::FDD));
