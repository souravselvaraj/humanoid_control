// WBC regularization-bias statistics for the simulation apps (review finding 1; MATHEMATICS §11
// "Regularization bias"): per level, how often hard inequalities coupled the level to its free directions
// (Z^T y != 0 after the first solve), the regularization's share of the stationarity at the returned point,
// and the refinement solves; per task, the largest change of its residual by the refinement (physical units),
// which is the one-shot solution's bias when the refinement runs to convergence. Not real time (diagnostics).
#pragma once

#include "humanoid_wbc/whole_body_controller.hpp"

#include <algorithm>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace hc {

struct RegularizationStats {
  struct Level {
    long ticks = 0, coupled = 0, refined = 0, solves = 0, refine_failed = 0;
    int max_iter = 0;
    double max_free = 0.0, max_reg_stat = 0.0;
  };
  std::vector<Level> levels;
  std::map<std::string, double> task_shift;
  void add(const wbc::WholeBodyController& w, const wbc::WbcOutput& out) {
    if (levels.size() < out.lex.levels.size()) levels.resize(out.lex.levels.size());
    for (std::size_t k = 0; k < out.lex.levels.size(); ++k) {
      const auto& li = out.lex.levels[k];
      Level& L = levels[k];
      ++L.ticks;
      if (li.free_motion > 0.0) ++L.coupled;
      if (li.refine_iterations > 0) ++L.refined;
      L.solves += li.refine_iterations;
      if (li.refine_failed) ++L.refine_failed;
      L.max_iter = std::max(L.max_iter, li.refine_iterations);
      L.max_free = std::max(L.max_free, li.free_motion);
      L.max_reg_stat = std::max(L.max_reg_stat, li.reg_stationarity);
    }
    for (const auto& t : w.tasks())
      if (t->active) task_shift[t->name()] = std::max(task_shift[t->name()], t->refine_shift);
  }
  void print() const {
    std::printf("wbc regularization:");
    for (std::size_t k = 0; k < levels.size(); ++k) {
      const Level& L = levels[k];
      std::printf(" [level %zu: coupled %ld/%ld ticks, max |Z^T y| %.2e, max reg. stationarity %.2e, refined %ld ticks, %ld solves, max %d, "
                  "failed %ld]", k + 1, L.coupled, L.ticks, L.max_free, L.max_reg_stat, L.refined, L.solves, L.max_iter, L.refine_failed);
    }
    std::printf("\nwbc refinement shift per task (max over the run, physical units):");
    for (const auto& [n, v] : task_shift)
      if (v > 0.0) std::printf(" [%s %.2e]", n.c_str(), v);
    std::printf("\n");
  }
};

}  // namespace hc
