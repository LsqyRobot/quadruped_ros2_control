//
// v0.0.3: backend-agnostic observation history buffer (replaces the
// Torch-specific ObservationBuffer). Matches the old ordering semantics:
// history ids are indices into stored frames (0 = newest), and get() emits
// frames in the requested id order. The standard Legged Gym config uses
// {5,4,3,2,1,0}, which therefore emits newest -> oldest (same as the
// original Torch implementation).
//

#ifndef RL_QUADRUPED_CONTROLLER_OBSERVATION_HISTORY_H
#define RL_QUADRUPED_CONTROLLER_OBSERVATION_HISTORY_H

#include <cstddef>
#include <deque>
#include <vector>

namespace rl_quadruped_controller
{
class ObservationHistory
{
public:
  ObservationHistory(std::size_t num_observations, std::size_t history_steps);

  void clear();
  void insert(const std::vector<float>& observation);

  /**
   * Concatenate requested history slices in the provided id order. obs_ids[0]
   * is emitted first; the standard {5, 4, 3, 2, 1, 0} list therefore returns
   * newest -> oldest, matching the original Torch ObservationBuffer.
   */
  [[nodiscard]] std::vector<float> get(const std::vector<int>& obs_ids) const;

  /**
   * IsaacLab `history_order="term"` layout: for each term (in term_offsets /
   * term_widths order), concatenate that term's history in the exact obs_ids
   * order (0 = newest). E.g. widths {3, 3, 12, 12, 12} and ids {4,3,2,1,0}
   * emit every term oldest -> newest, term by term (getup policy layout).
   */
  [[nodiscard]] std::vector<float> getTermMajor(
    const std::vector<int>& obs_ids,
    const std::vector<std::size_t>& term_offsets,
    const std::vector<std::size_t>& term_widths) const;

  [[nodiscard]] std::size_t numObservations() const { return num_observations_; }
  [[nodiscard]] std::size_t historySteps() const { return history_steps_; }

private:
  const std::size_t num_observations_;
  const std::size_t history_steps_;
  std::deque<std::vector<float>> frames_;
};

}  // namespace rl_quadruped_controller

#endif  // RL_QUADRUPED_CONTROLLER_OBSERVATION_HISTORY_H
