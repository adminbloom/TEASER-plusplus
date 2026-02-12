/**
 * Copyright 2020, Massachusetts Institute of Technology,
 * Cambridge, MA 02139
 * All Rights Reserved
 * Authors: Jingnan Shi, et al. (see THANKS for the full author list)
 * See LICENSE for the license information
 *
 * Modified 2026 by Bloom Technologies:
 *   Replaced GPL-licensed PMC library with a clean-room branch-and-bound
 *   max clique solver using textbook k-core decomposition and greedy coloring.
 *   See max_clique.h and PMC_REPLACEMENT.md for details.
 */

#include "teaser/graph.h"
#include "teaser/max_clique.h"

std::vector<int> teaser::MaxCliqueSolver::findMaxClique(teaser::Graph graph) {

  // Handle deprecated field
  if (!params_.solve_exactly) {
    params_.solver_mode = CLIQUE_SOLVER_MODE::PMC_HEU;
  }

  // Extract adjacency list from TEASER graph
  std::vector<std::vector<int>> adj = graph.getAdjList();

  TEASER_DEBUG_INFO_MSG("Max clique solver: " << static_cast<int>(params_.solver_mode));
  TEASER_DEBUG_INFO_MSG("Num vertices: " << adj.size());

  // Determine solver parameters based on mode
  bool use_exact = (params_.solver_mode == CLIQUE_SOLVER_MODE::PMC_EXACT);
  double kcore_threshold = params_.kcore_heuristic_threshold;

  // KCORE_HEU mode: use k-core heuristic only (no exact B&B)
  if (params_.solver_mode == CLIQUE_SOLVER_MODE::KCORE_HEU) {
    use_exact = false;
  }

  // Run the solver
  std::vector<int> C = teaser::max_clique::findMaxClique(
      adj, kcore_threshold, use_exact, params_.num_threads);

  TEASER_DEBUG_INFO_MSG("Max clique size: " << C.size());

  return C;
}
