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

#include "ta_manager.h"
#include "srsran/ran/phy_time_unit.h"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <numeric>

using namespace srsran;

std::map<rnti_t, uint32_t> ta_manager::initial_ta_map;
std::mutex ta_manager::initial_ta_mutex;

// Opt-in diagnostic output. No synchronous file I/O in normal operation.
static void log_ta_event(rnti_t rnti, const char* event, int command, int64_t delta_tc,
                         std::optional<int64_t> accumulated_tc)
{
  const char* path = std::getenv("SRSRAN_TA_EVENTS_FILE");
  if (path == nullptr || path[0] == '\0') {
    return;
  }
  static std::mutex csv_mutex;
  std::lock_guard<std::mutex> lock(csv_mutex);
  std::ofstream csv(path, std::ios::app);
  if (!csv.is_open()) {
    return;
  }
  if (csv.tellp() == 0) {
    csv << "timestamp_utc,rnti,event_type,ta_cmd,delta_tc,accumulated_ns\n";
  }
  const auto now = std::chrono::system_clock::now();
  const auto seconds = std::chrono::system_clock::to_time_t(now);
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
  struct tm utc;
  gmtime_r(&seconds, &utc);
  csv << std::put_time(&utc, "%Y-%m-%dT%H:%M:%S") << '.' << std::setfill('0') << std::setw(3) << ms << "Z,"
      << "0x" << std::hex << to_value(rnti) << std::dec << ',' << event << ',';
  if (command >= 0) {
    csv << command;
  }
  csv << ',' << delta_tc << ',';
  if (accumulated_tc.has_value()) {
    csv << std::llround(phy_time_unit::from_units_of_Tc(*accumulated_tc).to_seconds() * 1e9);
  }
  csv << '\n';
}

void ta_manager::register_initial_ta(rnti_t tc_rnti, uint32_t ta_cmd)
{
  std::lock_guard<std::mutex> lock(initial_ta_mutex);
  initial_ta_map[tc_rnti] = ta_cmd;
  log_ta_event(tc_rnti, "RAR_REGISTER", ta_cmd, 0, std::nullopt);
}

void ta_manager::set_rnti(rnti_t rnti_val)
{
  rnti = rnti_val;
  std::lock_guard<std::mutex> lock(initial_ta_mutex);
  const auto it = initial_ta_map.find(rnti);
  if (it != initial_ta_map.end()) {
    initial_n_ta = phy_time_unit::from_timing_advance(it->second, ul_scs).to_Tc();
    log_ta_event(rnti, "RAR_INITIAL", it->second, *initial_n_ta, initial_n_ta);
    logger.info("TA initialized: rnti={} command={} initial_tc={}", rnti, it->second, *initial_n_ta);
    initial_ta_map.erase(it);
  } else {
    initial_n_ta.reset();
    log_ta_event(rnti, "RAR_UNKNOWN", -1, 0, std::nullopt);
    logger.info("TA unavailable: rnti={} has no recorded initial RAR", rnti);
  }
}

std::optional<int64_t> ta_manager::get_n_ta_accumulated() const
{
  if (!initial_n_ta.has_value() || dl_lc_ch_mgr == nullptr || !dl_lc_ch_mgr->valid()) {
    return std::nullopt;
  }
  const int64_t step_tc = phy_time_unit::from_timing_advance(1U, ul_scs).to_Tc();
  const int64_t reconstructed = *initial_n_ta + dl_lc_ch_mgr->get_scheduled_ta_delta(primary_tag) * step_tc;
  // The UE implementation saturates N_TA at zero when a negative MAC-CE
  // adjustment exceeds the current advance. Mirror that state transition so
  // a valid zero is not confused with an unavailable initial RAR.
  return std::max<int64_t>(0, reconstructed);
}

ta_manager::ta_manager(const scheduler_ta_control_config& ta_cfg_,
                       subcarrier_spacing                 ul_scs_,
                       time_alignment_group::id_t         pcell_tag_id,
                       ue_logical_channel_repository*     dl_lc_ch_mgr_) :
  ul_scs(ul_scs_),
  primary_tag(pcell_tag_id),
  dl_lc_ch_mgr(dl_lc_ch_mgr_),
  ta_cfg(ta_cfg_),
  logger(srslog::fetch_basic_logger("SCHED")),
  state(state_t::idle)
{
  if (ta_cfg.ta_cmd_offset_threshold < 0) {
    state = state_t::disabled;
    return;
  }

  update_tags(std::array<time_alignment_group::id_t, 1>{pcell_tag_id});
}

void ta_manager::handle_ul_n_ta_update_indication(time_alignment_group::id_t tag_id, int64_t n_ta_diff_, float ul_sinr)
{
  // [Implementation-defined] N_TA update (N_TA_new - N_TA_old value in T_C units) measurements are considered only if
  // the UL SINR reported in the corresponding indication message is higher than the threshold.
  // NOTE: From the testing with COTS UE its observed that N_TA update measurements with UL SINR less than 10 dB were
  // majorly outliers.
  if (state == state_t::measure and ul_sinr > ta_cfg.update_measurement_ul_sinr_threshold) {
    // Note: Linear search is faster than binary for very small arrays.
    auto it = std::find_if(
        n_ta_reports.begin(), n_ta_reports.end(), [tag_id](const auto& meas) { return meas.tag_id == tag_id; });
    if (it != n_ta_reports.end() and it->tag_id == tag_id) {
      n_ta_reports[tag_id.value()].samples.emplace_back(n_ta_diff_);
    } else {
      logger.warning("Discarding TA report. Cause: TAG Id {} is not configured", tag_id.value());
    }
  }
}

void ta_manager::update_tags(span<const time_alignment_group::id_t> tag_ids)
{
  n_ta_reports.resize(tag_ids.size());
  for (unsigned i = 0, e = n_ta_reports.size(); i != e; ++i) {
    n_ta_reports[i].tag_id = tag_ids[i];
    n_ta_reports[i].samples.clear();
    n_ta_reports[i].samples.reserve(ta_cfg.measurement_period);
  }
}

void ta_manager::slot_indication(slot_point current_sl)
{
  if (dl_lc_ch_mgr != nullptr && dl_lc_ch_mgr->valid()) {
    const int64_t delta_steps = dl_lc_ch_mgr->get_scheduled_ta_delta(primary_tag);
    if (delta_steps != last_logged_delta_steps) {
      const int64_t step_tc = phy_time_unit::from_timing_advance(1U, ul_scs).to_Tc();
      log_ta_event(rnti, "SCHEDULED_DELTA", -1, (delta_steps - last_logged_delta_steps) * step_tc,
                   get_n_ta_accumulated());
      last_logged_delta_steps = delta_steps;
    }
  }
  if (state == state_t::disabled) {
    return;
  }

  // Update the measurement start time.
  // NOTE: When the state is idle, it denotes the start of measurement window. And when the measurement time reaches the
  // threshold only then I change the state back to idle (until then the state will be in measure)
  if (state == state_t::idle) {
    meas_start_time = current_sl;
    state           = state_t::measure;
    return;
  }

  if (state == state_t::prohibit) {
    if ((current_sl - prohibit_start_time) > static_cast<int>(ta_cfg.measurement_prohibit_period)) {
      meas_start_time = current_sl;
      state           = state_t::measure;
    }
    return;
  }

  // Early return if measurement interval is short.
  if ((current_sl - meas_start_time) < static_cast<int>(ta_cfg.measurement_period)) {
    return;
  }

  bool ta_cmd_sent = false;
  for (unsigned tag_idx = 0; tag_idx != n_ta_reports.size(); ++tag_idx) {
    if (n_ta_reports[tag_idx].samples.empty()) {
      continue;
    }
    const time_alignment_group::id_t tag_id = n_ta_reports[tag_idx].tag_id;

    // Send Timing Advance command only if the offset is equal to or greater than the threshold.
    // The new Timing Advance Command is a value ranging from [0,...,63] as per TS 38.213, clause 4.2. Hence, we
    // need to subtract a value of 31 (as per equation in the same clause) to get the change in Timing Advance Command.
    const unsigned new_t_a = compute_new_t_a(compute_avg_n_ta_difference(tag_idx));
    if (abs(static_cast<int>(new_t_a) - ta_cmd_offset_zero) >= ta_cfg.ta_cmd_offset_threshold) {
      // Send Timing Advance Command to UE.
      if (dl_lc_ch_mgr->handle_mac_ce_indication(
              {.ce_lcid    = lcid_dl_sch_t::TA_CMD,
               .ce_payload = ta_cmd_ce_payload{.tag_id = tag_id, .ta_cmd = new_t_a}})) {
        ta_cmd_sent = true;
      } else {
        // Early return if queueing the TA CMD indication failed. Will try again at the next slot indication.
        logger.warning("Dropped TA command, queue is full.");
        return;
      }
    }

    // Reset stored measurements.
    reset_measurements(tag_idx);
  }

  if (ta_cmd_sent and ta_cfg.measurement_prohibit_period > 0) {
    // Set TA manager state to prohibit state.
    state               = state_t::prohibit;
    prohibit_start_time = current_sl;
  } else {
    // Set TA manager state to idle.
    state = state_t::idle;
  }
}

int64_t ta_manager::compute_avg_n_ta_difference(unsigned tag_idx)
{
  // Adjust this threshold as needed.
  static const double num_std_deviations = 1.75;

  span<const int64_t> samples = n_ta_reports[tag_idx].samples;
  if (samples.size() == 1) {
    return samples.front();
  }
  if (samples.size() == 2) {
    return (samples[0] + samples[1]) / 2;
  }

  // Compute mean.
  const double sum  = std::accumulate(samples.begin(), samples.end(), 0.0);
  const double mean = sum / static_cast<double>(samples.size());

  // Compute standard deviation.
  const double sample_variance =
      std::accumulate(samples.begin(),
                      samples.end(),
                      0.0,
                      [mean](double acc, int64_t samp) { return acc + std::pow(samp - mean, 2); }) /
      (samples.size() - 1);
  const double sample_std_dev = std::sqrt(sample_variance);

  int64_t  sum_n_ta_difference = 0;
  unsigned count               = 0;
  for (const int64_t meas : samples) {
    // Filter out outliers.
    if (std::abs(static_cast<double>(meas) - mean) <= num_std_deviations * sample_std_dev) {
      sum_n_ta_difference += meas;
      ++count;
    }
  }

  return sum_n_ta_difference / static_cast<int64_t>(count);
}

unsigned ta_manager::compute_new_t_a(int64_t n_ta_diff)
{
  return static_cast<unsigned>(
      std::round(static_cast<float>(n_ta_diff * pow2(to_numerology_value(ul_scs))) / static_cast<float>(16U * 64) +
                 static_cast<float>(ta_cmd_offset_zero) - ta_cfg.target));
}

void ta_manager::reset_measurements(unsigned tag_idx)
{
  n_ta_reports[tag_idx].samples.clear();
}
