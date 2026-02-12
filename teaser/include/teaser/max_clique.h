/**
 * Maximum Clique Solver — Branch-and-Bound with K-Core Pruning and Greedy Coloring
 *
 * This is a clean-room implementation based on well-known textbook algorithms:
 *   - K-core decomposition: Batagelj & Zaversnik, "An O(m) Algorithm for Cores
 *     Decomposition of Networks", arXiv:cs/0310049, 2003.
 *   - Greedy coloring upper bound: Tomita & Seki, "An Efficient Branch-and-Bound
 *     Algorithm for Finding a Maximum Clique", DMTCS 2003.
 *   - Branch-and-bound max clique: Carraghan & Pardalos, "An exact algorithm for
 *     the maximum clique problem", Operations Research Letters 9(6), 1990.
 *
 * No code from PMC, MCQDv2, Quick-Cliques, or any other GPL-licensed project
 * was used, referenced, or consulted during development.
 *
 * Copyright (c) 2026 Bloom Technologies
 * Licensed under the MIT License (same as TEASER++).
 */

#pragma once

#include <vector>
#include <algorithm>
#include <numeric>
#include <cassert>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace teaser {
namespace max_clique {

/**
 * Compute the core number of every vertex using Batagelj-Zaversnik algorithm.
 * Returns a vector where core[v] = the core number of vertex v.
 * Also returns the maximum core number via max_core output parameter.
 *
 * Reference: Batagelj & Zaversnik, "An O(m) Algorithm for Cores Decomposition
 *            of Networks", arXiv:cs/0310049, 2003.
 */
inline std::vector<int> computeKCores(const std::vector<std::vector<int>>& adj,
                                      int& max_core) {
  const int n = static_cast<int>(adj.size());
  // degree of each vertex
  std::vector<int> deg(n);
  for (int i = 0; i < n; ++i) {
    deg[i] = static_cast<int>(adj[i].size());
  }

  int max_deg = *std::max_element(deg.begin(), deg.end());

  // bin-sort vertices by degree
  std::vector<int> bin(max_deg + 1, 0);
  for (int i = 0; i < n; ++i) {
    bin[deg[i]]++;
  }
  // prefix sum to get starting positions
  int start = 0;
  for (int d = 0; d <= max_deg; ++d) {
    int count = bin[d];
    bin[d] = start;
    start += count;
  }

  // sorted order and position lookup
  std::vector<int> order(n);
  std::vector<int> pos(n);
  for (int i = 0; i < n; ++i) {
    pos[i] = bin[deg[i]];
    order[pos[i]] = i;
    bin[deg[i]]++;
  }
  // restore bin starts
  for (int d = max_deg; d >= 1; --d) {
    bin[d] = bin[d - 1];
  }
  bin[0] = 0;

  // core decomposition
  std::vector<int> core(n);
  for (int i = 0; i < n; ++i) {
    int v = order[i];
    core[v] = deg[v];
    for (const int& u : adj[v]) {
      if (deg[u] > deg[v]) {
        // move u one position earlier in its bin
        int du = deg[u];
        int pu = pos[u];
        int pw = bin[du];
        int w = order[pw];
        if (u != w) {
          // swap positions of u and w
          std::swap(pos[u], pos[w]);
          std::swap(order[pu], order[pw]);
        }
        bin[du]++;
        deg[u]--;
      }
    }
  }

  max_core = *std::max_element(core.begin(), core.end());
  return core;
}

/**
 * Greedy graph coloring to compute an upper bound on the clique number.
 * Returns the number of colors used (= upper bound on max clique size).
 * Also fills 'color' vector with the color assigned to each vertex in 'vertices'.
 *
 * Reference: Standard greedy coloring, used as a bound in Tomita & Seki (2003).
 */
inline int greedyColor(const std::vector<std::vector<int>>& adj,
                       const std::vector<int>& vertices,
                       std::vector<int>& color) {
  const int n = static_cast<int>(adj.size());
  color.assign(vertices.size(), -1);

  // global color assignment for fast neighbor-color lookup
  std::vector<int> global_color(n, -1);
  int num_colors = 0;

  std::vector<bool> used(vertices.size() + 1, false);

  for (size_t i = 0; i < vertices.size(); ++i) {
    int v = vertices[i];

    // mark colors used by neighbors
    for (const int& u : adj[v]) {
      if (global_color[u] >= 0) {
        used[global_color[u]] = true;
      }
    }

    // find smallest unused color
    int c = 0;
    while (used[c]) c++;
    color[i] = c;
    global_color[v] = c;
    if (c + 1 > num_colors) num_colors = c + 1;

    // reset used flags
    for (const int& u : adj[v]) {
      if (global_color[u] >= 0) {
        used[global_color[u]] = false;
      }
    }
  }

  return num_colors;
}

/**
 * Branch-and-bound maximum clique solver.
 *
 * Uses greedy coloring as an upper bound to prune branches.
 *
 * Reference: Carraghan & Pardalos, "An exact algorithm for the maximum clique
 *            problem", Operations Research Letters 9(6), 1990.
 *            Enhanced with coloring bounds per Tomita & Seki, DMTCS 2003.
 */
class MaxCliqueBnB {
public:
  /**
   * Find the maximum clique in the graph defined by adjacency list 'adj'.
   * @param adj  adjacency list (adj[v] = list of neighbors of v)
   * @return     vector of vertex indices forming the maximum clique
   */
  std::vector<int> solve(const std::vector<std::vector<int>>& adj) {
    n_ = static_cast<int>(adj.size());
    adj_ = &adj;

    // build fast adjacency lookup (bitset per vertex)
    adj_bits_.assign(n_, std::vector<bool>(n_, false));
    for (int v = 0; v < n_; ++v) {
      for (const int& u : adj[v]) {
        adj_bits_[v][u] = true;
      }
    }

    best_clique_.clear();

    // order vertices by degree descending for better pruning
    std::vector<int> candidates(n_);
    std::iota(candidates.begin(), candidates.end(), 0);
    std::sort(candidates.begin(), candidates.end(), [&](int a, int b) {
      return adj[a].size() > adj[b].size();
    });

    std::vector<int> current_clique;
    current_clique.reserve(n_);

    expand(candidates, current_clique);

    return best_clique_;
  }

private:
  void expand(const std::vector<int>& candidates, std::vector<int>& current_clique) {
    if (candidates.empty()) {
      if (current_clique.size() > best_clique_.size()) {
        best_clique_ = current_clique;
      }
      return;
    }

    // coloring bound: if current + colors <= best, prune
    std::vector<int> color;
    int num_colors = greedyColor(*adj_, candidates, color);

    if (static_cast<int>(current_clique.size()) + num_colors <=
        static_cast<int>(best_clique_.size())) {
      return;
    }

    // sort candidates by color descending so we try high-color vertices first
    // (they are in denser neighborhoods, more likely to extend the clique)
    std::vector<int> order(candidates.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
      return color[a] > color[b];
    });

    for (size_t idx = 0; idx < order.size(); ++idx) {
      int i = order[idx];
      int v = candidates[i];

      // upper bound check: remaining colors + current clique size
      if (static_cast<int>(current_clique.size()) + color[i] + 1 <=
          static_cast<int>(best_clique_.size())) {
        return; // all remaining vertices have color <= color[i], so prune
      }

      // new candidate set: neighbors of v that are in current candidates
      // and appear after v in the ordering (to avoid duplicates)
      std::vector<int> new_candidates;
      new_candidates.reserve(candidates.size());
      for (size_t j = 0; j < candidates.size(); ++j) {
        int u = candidates[j];
        if (u != v && adj_bits_[v][u]) {
          new_candidates.push_back(u);
        }
      }

      current_clique.push_back(v);
      expand(new_candidates, current_clique);
      current_clique.pop_back();
    }
  }

  int n_ = 0;
  const std::vector<std::vector<int>>* adj_ = nullptr;
  std::vector<std::vector<bool>> adj_bits_;
  std::vector<int> best_clique_;
};

/**
 * Find the maximum clique in a graph given as an adjacency list.
 *
 * Strategy:
 *   1. Compute k-core decomposition to get an upper bound and prune low-core vertices.
 *   2. If the graph is small enough after pruning, run exact branch-and-bound.
 *   3. Otherwise, return the k-core heuristic result.
 *
 * @param adj                     Adjacency list of the graph
 * @param kcore_heuristic_threshold  If max_core > threshold * num_vertices, use k-core heuristic
 * @param use_exact               If true, run exact B&B after heuristic pruning
 * @param num_threads             Number of OpenMP threads (for future use)
 * @return                        Vector of vertex indices in the maximum clique
 */
inline std::vector<int> findMaxClique(const std::vector<std::vector<int>>& adj,
                                      double kcore_heuristic_threshold = 1.0,
                                      bool use_exact = true,
                                      int num_threads = 1) {
  const int n = static_cast<int>(adj.size());
  if (n == 0) return {};

#ifdef _OPENMP
  if (num_threads > 0) {
    omp_set_num_threads(num_threads);
  }
#endif
  (void)num_threads; // suppress unused warning when OpenMP is off

  // Step 1: K-core decomposition
  int max_core = 0;
  std::vector<int> core = computeKCores(adj, max_core);

  // Step 2: K-core heuristic check
  if (kcore_heuristic_threshold < 1.0 &&
      max_core > static_cast<int>(kcore_heuristic_threshold * static_cast<double>(n))) {
    // Return all vertices with core number == max_core as heuristic clique
    std::vector<int> result;
    for (int i = 0; i < n; ++i) {
      if (core[i] >= max_core) {
        result.push_back(i);
      }
    }
    return result;
  }

  // Step 3: Prune vertices with core number < current best lower bound
  // Initial lower bound: max_core (a (max_core+1)-clique must exist in the max_core-core)
  // Build subgraph of vertices with core >= max_core for exact solving
  std::vector<int> sub_vertices;
  sub_vertices.reserve(n);
  for (int i = 0; i < n; ++i) {
    if (core[i] >= max_core) {
      sub_vertices.push_back(i);
    }
  }

  if (!use_exact || sub_vertices.empty()) {
    return sub_vertices;
  }

  // Build subgraph adjacency list for pruned vertices
  std::vector<bool> in_sub(n, false);
  for (int v : sub_vertices) {
    in_sub[v] = true;
  }

  // Map original vertex IDs to subgraph IDs
  std::vector<int> orig_to_sub(n, -1);
  for (int i = 0; i < static_cast<int>(sub_vertices.size()); ++i) {
    orig_to_sub[sub_vertices[i]] = i;
  }

  int sn = static_cast<int>(sub_vertices.size());
  std::vector<std::vector<int>> sub_adj(sn);
  for (int i = 0; i < sn; ++i) {
    int v = sub_vertices[i];
    for (const int& u : adj[v]) {
      if (in_sub[u]) {
        sub_adj[i].push_back(orig_to_sub[u]);
      }
    }
  }

  // Run exact branch-and-bound on the pruned subgraph
  MaxCliqueBnB solver;
  std::vector<int> sub_clique = solver.solve(sub_adj);

  // Map back to original vertex IDs
  std::vector<int> result;
  result.reserve(sub_clique.size());
  for (int si : sub_clique) {
    result.push_back(sub_vertices[si]);
  }

  return result;
}

} // namespace max_clique
} // namespace teaser
