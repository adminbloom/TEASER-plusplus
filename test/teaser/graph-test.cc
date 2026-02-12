/**
 * Copyright 2020, Massachusetts Institute of Technology,
 * Cambridge, MA 02139
 * All Rights Reserved
 * Authors: Jingnan Shi, et al. (see THANKS for the full author list)
 * See LICENSE for the license information
 *
 * Modified 2026 by Bloom Technologies:
 *   Replaced PMC-based tests with tests for the clean-room max clique solver.
 */

#include "gtest/gtest.h"
#include "gmock/gmock.h"

#include <iostream>
#include <map>
#include <set>
#include <random>
#include <chrono>

#include "teaser/graph.h"
#include "teaser/max_clique.h"
#include "test_utils.h"

// ============================================================================
// Helper: verify that a set of vertices forms a valid clique in the adjacency list
// ============================================================================
static bool isValidClique(const std::vector<std::vector<int>>& adj,
                          const std::vector<int>& clique) {
  std::set<int> clique_set(clique.begin(), clique.end());
  for (size_t i = 0; i < clique.size(); ++i) {
    for (size_t j = i + 1; j < clique.size(); ++j) {
      int u = clique[i];
      int v = clique[j];
      bool found = false;
      for (const int& nb : adj[u]) {
        if (nb == v) { found = true; break; }
      }
      if (!found) return false;
    }
  }
  return true;
}

// ============================================================================
// Helper: build a complete graph adjacency list
// ============================================================================
static std::vector<std::vector<int>> makeCompleteGraph(int n) {
  std::vector<std::vector<int>> adj(n);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < n; ++j) {
      if (i != j) adj[i].push_back(j);
    }
  }
  return adj;
}

// ============================================================================
// Graph basic functionality tests (unchanged from original)
// ============================================================================
TEST(GraphTest, BasicFunctions) {
  {
    // Test Basic Member Functions
    teaser::Graph graph;
    graph.populateVertices(2);
    graph.addEdge(1, 0);
    EXPECT_TRUE(graph.hasEdge(1, 0));
    EXPECT_TRUE(graph.hasVertex(1));
    EXPECT_TRUE(graph.hasVertex(0));
    EXPECT_EQ(graph.numEdges(), 1);

    graph.addVertex(2);
    EXPECT_TRUE(graph.hasVertex(2));
    graph.addVertex(2);
    EXPECT_TRUE(graph.hasVertex(2));
    graph.addVertex(3);
    EXPECT_TRUE(graph.hasVertex(3));
    EXPECT_EQ(graph.numVertices(), 4);
  }
  {
    // A simple 3 vertex graph:
    // 1--2
    // 2--3
    // 3--1
    teaser::Graph graph;
    graph.populateVertices(4);
    graph.addEdge(1, 2);
    graph.addEdge(2, 3);
    graph.addEdge(3, 1);
    EXPECT_EQ(graph.numEdges(), 3);
    EXPECT_EQ(graph.numVertices(), 4);

    graph.removeEdge(1, 2);
    graph.removeEdge(2, 3);
    graph.removeEdge(1, 3);
    EXPECT_EQ(graph.numEdges(), 0);
    EXPECT_EQ(graph.numVertices(), 4);

    graph.addEdge(1, 2);
    graph.addEdge(2, 3);
    graph.addEdge(3, 1);
    EXPECT_EQ(graph.numEdges(), 3);
    EXPECT_EQ(graph.numVertices(), 4);
  }
  {
    // Use adjcency list to initialize
    std::map<int, std::vector<int>> vertices_map;

    // create a complete graph
    int nodes_count = 5;
    for (int i = 0; i < nodes_count; ++i) {
      std::vector<int> temp;
      for (int j = 0; j < nodes_count; ++j) {
        if (j != i) {
          temp.push_back(j);
        }
      }
      vertices_map[i] = temp;
    }

    teaser::Graph graph(vertices_map);

    auto adj_mat = graph.getAdjMatrix();
    std::cout << "Adj matrix for a complete graph: " << std::endl;
    std::cout << adj_mat << std::endl;

    EXPECT_EQ(graph.numVertices(), nodes_count);
    EXPECT_EQ(graph.numEdges(), nodes_count * (nodes_count - 1) / 2);
  }
}

// ============================================================================
// K-core decomposition tests
// ============================================================================
TEST(MaxCliqueTest, KCoreDecomposition_CompleteGraph) {
  auto adj = makeCompleteGraph(5);
  int max_core = 0;
  auto cores = teaser::max_clique::computeKCores(adj, max_core);
  // In a K5 complete graph, every vertex has core number 4
  EXPECT_EQ(max_core, 4);
  for (int c : cores) {
    EXPECT_EQ(c, 4);
  }
}

TEST(MaxCliqueTest, KCoreDecomposition_PathGraph) {
  // Path: 0--1--2--3--4
  std::vector<std::vector<int>> adj(5);
  adj[0] = {1};
  adj[1] = {0, 2};
  adj[2] = {1, 3};
  adj[3] = {2, 4};
  adj[4] = {3};
  int max_core = 0;
  auto cores = teaser::max_clique::computeKCores(adj, max_core);
  // Path graph has max core = 1
  EXPECT_EQ(max_core, 1);
}

// ============================================================================
// Greedy coloring tests
// ============================================================================
TEST(MaxCliqueTest, GreedyColoring_CompleteGraph) {
  auto adj = makeCompleteGraph(5);
  std::vector<int> vertices = {0, 1, 2, 3, 4};
  std::vector<int> color;
  int num_colors = teaser::max_clique::greedyColor(adj, vertices, color);
  // Complete graph needs exactly N colors
  EXPECT_EQ(num_colors, 5);
}

TEST(MaxCliqueTest, GreedyColoring_BipartiteGraph) {
  // K_{3,3} bipartite graph
  std::vector<std::vector<int>> adj(6);
  for (int i = 0; i < 3; ++i) {
    for (int j = 3; j < 6; ++j) {
      adj[i].push_back(j);
      adj[j].push_back(i);
    }
  }
  std::vector<int> vertices = {0, 1, 2, 3, 4, 5};
  std::vector<int> color;
  int num_colors = teaser::max_clique::greedyColor(adj, vertices, color);
  // Bipartite graph is 2-colorable
  EXPECT_EQ(num_colors, 2);
}

// ============================================================================
// Max clique solver tests — exact (branch-and-bound)
// ============================================================================
TEST(MaxCliqueTest, CompleteGraph5_Exact) {
  auto adj = makeCompleteGraph(5);
  auto clique = teaser::max_clique::findMaxClique(adj, 1.0, true, 1);
  EXPECT_EQ(clique.size(), 5u);
  EXPECT_TRUE(isValidClique(adj, clique));
}

TEST(MaxCliqueTest, SimpleGraph_MaxClique3) {
  // Graph: 0-2, 0-3, 1-2, 2-3 => triangle {0,2,3}
  std::vector<std::vector<int>> adj(4);
  adj[0] = {2, 3};
  adj[1] = {2};
  adj[2] = {0, 1, 3};
  adj[3] = {0, 2};
  auto clique = teaser::max_clique::findMaxClique(adj, 1.0, true, 1);
  EXPECT_EQ(clique.size(), 3u);
  EXPECT_TRUE(isValidClique(adj, clique));
}

TEST(MaxCliqueTest, DisjointVertices) {
  // 4 isolated vertices — max clique is 1
  std::vector<std::vector<int>> adj(4);
  auto clique = teaser::max_clique::findMaxClique(adj, 1.0, true, 1);
  EXPECT_EQ(clique.size(), 1u);
}

TEST(MaxCliqueTest, TwoDisjointCliques) {
  // Two disjoint K4 cliques: {0,1,2,3} and {4,5,6,7}
  std::vector<std::vector<int>> adj(8);
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      if (i != j) adj[i].push_back(j);
    }
  }
  for (int i = 4; i < 8; ++i) {
    for (int j = 4; j < 8; ++j) {
      if (i != j) adj[i].push_back(j);
    }
  }
  auto clique = teaser::max_clique::findMaxClique(adj, 1.0, true, 1);
  EXPECT_EQ(clique.size(), 4u);
  EXPECT_TRUE(isValidClique(adj, clique));
}

TEST(MaxCliqueTest, PetersenGraph) {
  // Petersen graph: 10 vertices, max clique = 2
  // Outer cycle: 0-1-2-3-4-0
  // Inner star: 5-7, 5-8, 6-8, 6-9, 7-9
  // Spokes: 0-5, 1-6, 2-7, 3-8, 4-9
  std::vector<std::vector<int>> adj(10);
  auto addEdge = [&](int u, int v) {
    adj[u].push_back(v);
    adj[v].push_back(u);
  };
  // outer cycle
  addEdge(0,1); addEdge(1,2); addEdge(2,3); addEdge(3,4); addEdge(4,0);
  // inner star
  addEdge(5,7); addEdge(5,8); addEdge(6,8); addEdge(6,9); addEdge(7,9);
  // spokes
  addEdge(0,5); addEdge(1,6); addEdge(2,7); addEdge(3,8); addEdge(4,9);

  auto clique = teaser::max_clique::findMaxClique(adj, 1.0, true, 1);
  EXPECT_EQ(clique.size(), 2u);
  EXPECT_TRUE(isValidClique(adj, clique));
}

// ============================================================================
// Max clique via TEASER MaxCliqueSolver interface (integration test)
// ============================================================================
TEST(MaxCliqueSolverTest, FindMaxClique_CompleteGraph5) {
  std::map<int, std::vector<int>> vertices_map;
  int nodes_count = 5;
  for (int i = 0; i < nodes_count; ++i) {
    std::vector<int> temp;
    for (int j = 0; j < nodes_count; ++j) {
      if (j != i) temp.push_back(j);
    }
    vertices_map[i] = temp;
  }

  teaser::Graph graph(vertices_map);
  teaser::MaxCliqueSolver cliqueSolver;
  auto clique = cliqueSolver.findMaxClique(graph);
  EXPECT_EQ(clique.size(), 5u);

  std::cout << "Clique Nodes: ";
  std::copy(clique.begin(), clique.end(), std::ostream_iterator<int>(std::cout, " "));
  std::cout << std::endl;
  std::set<int> s(clique.begin(), clique.end());
  std::vector<int> ref_clique{0, 1, 2, 3, 4};
  for (const auto& i : ref_clique) {
    EXPECT_TRUE(s.find(i) != s.end());
  }
}

TEST(MaxCliqueSolverTest, FindMaxClique_HeuristicMode) {
  std::map<int, std::vector<int>> vertices_map;
  int nodes_count = 5;
  for (int i = 0; i < nodes_count; ++i) {
    std::vector<int> temp;
    for (int j = 0; j < nodes_count; ++j) {
      if (j != i) temp.push_back(j);
    }
    vertices_map[i] = temp;
  }

  teaser::Graph graph(vertices_map);
  teaser::MaxCliqueSolver::Params params;
  params.solver_mode = teaser::MaxCliqueSolver::CLIQUE_SOLVER_MODE::PMC_HEU;
  teaser::MaxCliqueSolver cliqueSolver(params);
  auto clique = cliqueSolver.findMaxClique(graph);
  // Heuristic should still find the full clique in a complete graph
  EXPECT_EQ(clique.size(), 5u);
}

TEST(MaxCliqueSolverTest, FindMaxClique_KCoreHeuMode) {
  std::map<int, std::vector<int>> vertices_map;
  int nodes_count = 5;
  for (int i = 0; i < nodes_count; ++i) {
    std::vector<int> temp;
    for (int j = 0; j < nodes_count; ++j) {
      if (j != i) temp.push_back(j);
    }
    vertices_map[i] = temp;
  }

  teaser::Graph graph(vertices_map);
  teaser::MaxCliqueSolver::Params params;
  params.solver_mode = teaser::MaxCliqueSolver::CLIQUE_SOLVER_MODE::KCORE_HEU;
  params.kcore_heuristic_threshold = 0.5;
  teaser::MaxCliqueSolver cliqueSolver(params);
  auto clique = cliqueSolver.findMaxClique(graph);
  // K-core heuristic on a complete graph should return all vertices
  EXPECT_EQ(clique.size(), 5u);
}

// ============================================================================
// Randomized stress test: random dense graph with a planted clique
// ============================================================================
TEST(MaxCliqueTest, RandomDenseGraph_PlantedClique) {
  // Create a random graph with 50 vertices and plant a clique of size 10
  const int N = 50;
  const int CLIQUE_SIZE = 10;
  const double EDGE_PROB = 0.3; // background edge probability

  std::mt19937 rng(42); // fixed seed for reproducibility
  std::uniform_real_distribution<double> dist(0.0, 1.0);

  std::vector<std::vector<int>> adj(N);
  // add random background edges
  for (int i = 0; i < N; ++i) {
    for (int j = i + 1; j < N; ++j) {
      if (dist(rng) < EDGE_PROB) {
        adj[i].push_back(j);
        adj[j].push_back(i);
      }
    }
  }

  // plant a clique on vertices 0..CLIQUE_SIZE-1
  for (int i = 0; i < CLIQUE_SIZE; ++i) {
    for (int j = i + 1; j < CLIQUE_SIZE; ++j) {
      // add edge if not already present
      bool found = false;
      for (int nb : adj[i]) { if (nb == j) { found = true; break; } }
      if (!found) {
        adj[i].push_back(j);
        adj[j].push_back(i);
      }
    }
  }

  auto t_start = std::chrono::high_resolution_clock::now();
  auto clique = teaser::max_clique::findMaxClique(adj, 1.0, true, 1);
  auto t_end = std::chrono::high_resolution_clock::now();
  double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

  std::cout << "Random graph N=" << N << " planted clique=" << CLIQUE_SIZE
            << " found clique=" << clique.size() << " time=" << ms << "ms" << std::endl;

  EXPECT_GE(clique.size(), static_cast<size_t>(CLIQUE_SIZE));
  EXPECT_TRUE(isValidClique(adj, clique));
}

TEST(MaxCliqueTest, RandomDenseGraph_100Vertices) {
  // Larger random graph: 100 vertices, 50% density, planted clique of 8
  const int N = 100;
  const int CLIQUE_SIZE = 8;
  const double EDGE_PROB = 0.5;

  std::mt19937 rng(123);
  std::uniform_real_distribution<double> dist(0.0, 1.0);

  std::vector<std::vector<int>> adj(N);
  for (int i = 0; i < N; ++i) {
    for (int j = i + 1; j < N; ++j) {
      if (dist(rng) < EDGE_PROB) {
        adj[i].push_back(j);
        adj[j].push_back(i);
      }
    }
  }

  // plant clique on vertices 50..57
  for (int i = 50; i < 50 + CLIQUE_SIZE; ++i) {
    for (int j = i + 1; j < 50 + CLIQUE_SIZE; ++j) {
      bool found = false;
      for (int nb : adj[i]) { if (nb == j) { found = true; break; } }
      if (!found) {
        adj[i].push_back(j);
        adj[j].push_back(i);
      }
    }
  }

  auto t_start = std::chrono::high_resolution_clock::now();
  auto clique = teaser::max_clique::findMaxClique(adj, 1.0, true, 1);
  auto t_end = std::chrono::high_resolution_clock::now();
  double ms = std::chrono::duration<double, std::milli>(t_end - t_start).count();

  std::cout << "Random graph N=" << N << " planted clique=" << CLIQUE_SIZE
            << " found clique=" << clique.size() << " time=" << ms << "ms" << std::endl;

  EXPECT_GE(clique.size(), static_cast<size_t>(CLIQUE_SIZE));
  EXPECT_TRUE(isValidClique(adj, clique));
}
