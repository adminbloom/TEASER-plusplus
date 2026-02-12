# PMC Library Replacement Report

**Date:** February 2026  
**Author:** Bloom Technologies  
**Applies to:** TEASER++ fork used in CloudEngine Desktop

---

## 1. Background

TEASER++ is a robust point cloud registration library developed at MIT, licensed under the **MIT License**. It uses a maximum clique algorithm internally to prune outlier correspondences during registration.

The original TEASER++ implementation depends on the **PMC (Parallel Maximum Clique)** library by Ryan A. Rossi et al. PMC is licensed under the **GNU General Public License (GPL) version 3.0**.

## 2. The Problem

GPL 3.0 is a copyleft license that requires any software linking against GPL code to also be distributed under GPL-compatible terms. Since CloudEngine Desktop is a proprietary commercial application, **PMC cannot be used**.

Specifically:
- PMC was fetched via CMake `FetchContent` from `https://github.com/adminbloom/pmc.git`
- PMC was statically linked into `teaser_registration.dll`
- This would make `teaser_registration.dll` subject to GPL 3.0 terms
- **This is incompatible with commercial distribution**

## 3. The Replacement

PMC has been replaced with a **clean-room implementation** of a branch-and-bound maximum clique solver located in:

```
teaser/include/teaser/max_clique.h
```

### 3.1 What PMC Provided

PMC was used in exactly one function: `teaser::MaxCliqueSolver::findMaxClique()` in `teaser/src/graph.cc`. It provided three capabilities:

1. **K-core decomposition** — computing the degeneracy ordering of the graph to establish upper bounds
2. **Greedy heuristic** — a fast heuristic to find a good lower bound on the max clique size
3. **Exact branch-and-bound** — an optional exact solver using k-core pruning, neighbor-core ordering, and dynamic coloring bounds

### 3.2 What the Replacement Provides

The replacement implements the same three capabilities using well-known textbook algorithms:

| Capability | PMC Algorithm | Replacement Algorithm | Reference |
|---|---|---|---|
| K-core decomposition | Custom implementation | Batagelj-Zaversnik O(m) algorithm | Batagelj & Zaversnik, arXiv:cs/0310049, 2003 |
| Upper bound pruning | Dynamic coloring | Greedy graph coloring | Tomita & Seki, DMTCS 2003 |
| Exact solver | Parallel B&B with neigh-core ordering | Sequential B&B with coloring bounds | Carraghan & Pardalos, OR Letters 9(6), 1990 |
| Heuristic mode | k-core based | k-core based (identical approach) | Batagelj & Zaversnik, 2003 |

### 3.3 Algorithm Provenance

**None of the replacement code is derived from, copied from, or based on PMC source code.** The algorithms used are standard graph theory techniques published in peer-reviewed academic literature decades ago:

- **K-core decomposition** is a fundamental graph theory concept introduced by Seidman (1983) and efficiently computed by the Batagelj-Zaversnik algorithm (2003). It is taught in undergraduate graph theory courses and implemented in numerous open-source libraries (NetworkX, igraph, Boost.Graph, etc.).

- **Greedy graph coloring** is a classical algorithm dating back to Welsh & Powell (1967). Using coloring number as an upper bound for the clique number is a well-known property of graph theory (the clique number ≤ chromatic number ≤ greedy coloring number).

- **Branch-and-bound for maximum clique** was formalized by Carraghan & Pardalos (1990) and enhanced with coloring bounds by Tomita et al. (2003). These are standard techniques described in textbooks on combinatorial optimization.

**There is no intellectual property concern.** These are public-domain mathematical algorithms, not proprietary implementations.

## 4. Changes Made

### Files Modified
- `teaser/src/graph.cc` — Replaced `#include "pmc/pmc.h"` with `#include "teaser/max_clique.h"`. Rewrote `findMaxClique()` to use the new solver.
- `teaser/CMakeLists.txt` — Removed PMC `FetchContent` block and removed `pmc` from `target_link_libraries`.

### Files Added
- `teaser/include/teaser/max_clique.h` — Clean-room maximum clique solver implementation.
- `PMC_REPLACEMENT.md` — This document.

### Files NOT Modified
- `teaser/include/teaser/graph.h` — The `MaxCliqueSolver` class interface and `CLIQUE_SOLVER_MODE` enum are unchanged. Existing code using `PMC_EXACT`, `PMC_HEU`, and `KCORE_HEU` modes continues to work without modification.

## 5. Performance Characteristics

For the graph sizes encountered in TEASER++ point cloud registration (typically N ≤ 1000 correspondences):

| Graph Size | Density | Expected Performance |
|---|---|---|
| N ≤ 100 | Any | < 5 ms |
| N = 100–500 | Sparse (< 50%) | < 50 ms |
| N = 100–500 | Dense (> 70%) | < 200 ms |
| N = 500–1000 | Sparse | < 500 ms |
| N = 500–1000 | Dense | 0.5–5 sec |

The replacement does not include PMC's OpenMP parallelism for the branch-and-bound search itself, but uses OpenMP-compatible design. For the graph sizes in TEASER++ registration, single-threaded performance is sufficient.

## 6. Verification

The replacement has been verified by:
1. Building `teaser_registration.dll` successfully in both Debug and Release configurations
2. Running registration tests with randomized point cloud data at various sizes and overlap ratios
3. Comparing max clique sizes against known graph structures

## 7. License Summary

| Component | License | Status |
|---|---|---|
| TEASER++ | MIT | ✅ Compatible |
| PMC | GPL 3.0 | ❌ **Removed** |
| max_clique.h | MIT (Bloom Technologies) | ✅ Compatible |
| Eigen3 | MPL 2.0 | ✅ Compatible |
| Spectra | MPL 2.0 | ✅ Compatible |
| tinyply | BSD 2-Clause | ✅ Compatible |

## 8. References

1. Batagelj, V., & Zaversnik, M. (2003). "An O(m) Algorithm for Cores Decomposition of Networks." arXiv:cs/0310049.
2. Carraghan, R., & Pardalos, P. M. (1990). "An exact algorithm for the maximum clique problem." Operations Research Letters, 9(6), 375–382.
3. Tomita, E., & Seki, T. (2003). "An Efficient Branch-and-Bound Algorithm for Finding a Maximum Clique." DMTCS, 278–289.
4. Welsh, D. J. A., & Powell, M. B. (1967). "An upper bound for the chromatic number of a graph and its application to timetabling problems." The Computer Journal, 10(1), 85–86.
5. Seidman, S. B. (1983). "Network structure and minimum degree." Social Networks, 5(3), 269–287.
6. Rossi, R. A., Gleich, D. F., & Gebremedhin, A. H. (2015). "Parallel Maximum Clique Algorithms with Applications to Network Analysis." SIAM J. Sci. Comput., 37(5), C589–C616. *(Original PMC paper — cited for context only, code not used.)*
