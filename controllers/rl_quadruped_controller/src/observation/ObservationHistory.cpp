//
// v0.0.3: backend-agnostic observation history implementation.
//

#include "rl_quadruped_controller/observation/ObservationHistory.h"

#include <stdexcept>
#include <string>

namespace rl_quadruped_controller {
ObservationHistory::ObservationHistory(const std::size_t num_observations, const std::size_t history_steps)
    : num_observations_(num_observations), history_steps_(history_steps == 0 ? std::size_t{1} : history_steps),
      frames_(history_steps_ == 0 ? std::size_t{1} : history_steps_, std::vector<float>(num_observations, 0.0f)) {
    if (num_observations == 0) {
        throw std::invalid_argument("ObservationHistory: num_observations must be > 0");
    }
}

void ObservationHistory::clear() { frames_.assign(history_steps_, std::vector<float>(num_observations_, 0.0f)); }

void ObservationHistory::insert(const std::vector<float>& observation) {
    if (observation.size() != num_observations_) {
        throw std::invalid_argument("ObservationHistory: expected " + std::to_string(num_observations_) + " values, got " + std::to_string(observation.size()));
    }
    frames_.pop_front();
    frames_.push_back(observation);
}

std::vector<float> ObservationHistory::get(const std::vector<int>& obs_ids) const {
    std::vector<float> result;
    result.reserve(obs_ids.size() * num_observations_);
    for (auto it = obs_ids.rbegin(); it != obs_ids.rend(); ++it) {
        const int obs_id = *it;
        if (obs_id < 0 || static_cast<std::size_t>(obs_id) >= history_steps_) {
            throw std::out_of_range("ObservationHistory: history id " + std::to_string(obs_id) + " outside [0, " + std::to_string(history_steps_) + ")");
        }
        const std::size_t slice = history_steps_ - 1 - static_cast<std::size_t>(obs_id);
        result.insert(result.end(), frames_[slice].begin(), frames_[slice].end());
    }
    return result;
}

std::vector<float> ObservationHistory::getTermMajor(
  const std::vector<int>& obs_ids,
  const std::vector<std::size_t>& term_offsets,
  const std::vector<std::size_t>& term_widths) const {
    if (term_offsets.size() != term_widths.size()) {
        throw std::invalid_argument("ObservationHistory: term_offsets/term_widths size mismatch");
    }
    for (const int obs_id : obs_ids) {
        if (obs_id < 0 || static_cast<std::size_t>(obs_id) >= history_steps_) {
            throw std::out_of_range("ObservationHistory: history id " + std::to_string(obs_id) + " outside [0, " + std::to_string(history_steps_) + ")");
        }
    }
    std::vector<float> result;
    result.reserve(obs_ids.size() * num_observations_);
    for (std::size_t term = 0; term < term_offsets.size(); ++term) {
        const std::size_t offset = term_offsets[term];
        const std::size_t width = term_widths[term];
        if (offset + width > num_observations_) {
            throw std::invalid_argument("ObservationHistory: term slice exceeds observation width");
        }
        for (const int obs_id : obs_ids) {
            const std::size_t slice = history_steps_ - 1 - static_cast<std::size_t>(obs_id);
            result.insert(result.end(), frames_[slice].begin() + static_cast<std::ptrdiff_t>(offset),
                          frames_[slice].begin() + static_cast<std::ptrdiff_t>(offset + width));
        }
    }
    return result;
}

}  // namespace rl_quadruped_controller
