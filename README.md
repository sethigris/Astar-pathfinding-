# A* Pathfinding from First Principles

## Research Monograph — Theory, Engineering, and Empirical Validation

**Author:** Joseph G. Anointed  
**Contact:** [seth.cse@gmail.com](mailto:seth.cse@gmail.com)  
**Document date:** November 16, 2026  
**Artifact type:** Personal computer-science and engineering study  
**Primary subject:** Heuristic graph search, optimal pathfinding, and the engineering of A*

---

## 1. Project status and purpose

This repository contains a research-style monograph studying the A* search algorithm from first principles. It is intended to document a disciplined problem-solving exercise: define a problem precisely, derive a candidate method from the structure of the problem, establish the conditions under which the method is correct, examine related approaches, reason about implementation decisions, and evaluate the resulting claims through tests and experiments.

The central learning objective is not simply to reproduce the familiar formula

\[
 f(n)=g(n)+h(n),
\]

but to understand why that formula is useful, what must be true of the heuristic for optimality to follow, how those mathematical conditions affect implementation, and how experimental evidence should be interpreted.

### Personal-assignment disclaimer

This is a **personal learning assignment**. It was prepared to practise learning how to approach and solve a technical problem from scratch, using mathematical formulation, literature study, algorithmic reasoning, engineering analysis, and experimental thinking. It is not an institutional submission, a peer-reviewed publication, a claim of novel algorithmic discovery, or work presented on behalf of an employer or organisation.

The monograph should therefore be read as a documented study and learning artifact. Its proofs explain established results, its literature review surveys prior work, and its benchmark figures are reported as results of the experiments described in the document—not as independently certified or externally reproduced results.

---

## 2. Research question

The study begins with the least-cost path problem:

> Given a weighted graph, a start vertex, and one or more goal vertices, how can a search procedure use information about the goal to reduce unnecessary exploration while still guaranteeing a least-cost solution?

This question creates the principal tension examined throughout the monograph:

- A method that ignores the goal can preserve optimality but may explore a large region of the graph.
- A method that follows the goal estimate aggressively can reduce exploration but may return a more expensive path.
- A useful informed-search method must combine the cost already incurred with an estimate of the cost still required, while imposing a condition on that estimate that protects optimality.

A* is the subject because it provides a clear setting in which this trade-off can be formulated, proved, implemented, and experimentally examined.

## 3. Scope and boundaries

The mathematical discussion starts with a general directed, weighted graph and then narrows to an eight-connected grid for the engineering and experimental study.

The monograph covers:

1. the least-cost path problem and its formal representation;
2. the derivation of the A* evaluation function;
3. admissibility and consistency of heuristic functions;
4. optimality and the conditions under which expanded nodes need not be reopened;
5. time, space, and effective-branching-factor considerations;
6. the historical development and major families of heuristic-search methods;
7. design choices for a C11 grid-search implementation;
8. differential testing and synthetic-grid benchmark results; and
9. limitations, threats to validity, and practical algorithm-selection guidance.

The implementation discussion is focused on a static, single-threaded, eight-connected grid. It is not a general-purpose routing library, a dynamic-world navigation system, or a production robotics stack. Dynamic replanning, memory-bounded search, grid symmetry reduction, landmark heuristics, contraction hierarchies, and learned heuristic methods are discussed as related approaches rather than implemented components of this deliverable.

### Deliberate artifact boundary: no source-code listing

The PDF retains the mathematical A* pseudocode and the explanation of the C implementation's architecture and engineering decisions. The C source listing and source-code appendix have been removed, as requested. Consequently, **this bundle does not contain a compilable C implementation, test harness, benchmark executable, raw benchmark data, or random-seed manifest**. The implementation and experimental results are described in the monograph, but a reader cannot reproduce the reported program runs from this bundle alone.

This distinction is important for research integrity: a description of an experiment is not the same thing as a complete, independently executable experimental artifact.

---

## 4. Mathematical foundation

### 4.1 Search formulation

The monograph models the search space as a graph

\[
G=(V,E,c),
\]

where \(V\) is the set of vertices, \(E\) is the set of directed edges, and \(c(e)\) is the cost of traversing an edge. A start vertex \(s\) and a set of goal vertices \(T\) are specified. The objective is to find a path from \(s\) to any reachable goal whose total edge cost is minimum, or report that no such path exists.

For a node \(n\):

- \(g(n)\) denotes the cost of the path from the start to \(n\) currently known to the search;
- \(h(n)\) estimates the remaining cost from \(n\) to a goal;
- \(h^*(n)\) denotes the true minimum remaining cost; and
- \(f(n)=g(n)+h(n)\) estimates the total cost of a solution constrained to pass through \(n\).

The distinction between \(h\) and \(h^*\) is fundamental: the heuristic is an estimate, whereas \(h^*\) is the unknown optimum that the search is trying to reason about.

### 4.2 Admissibility

A heuristic is **admissible** when it never overestimates the true remaining cost:

\[
 h(n)\leq h^*(n).
\]

Under the assumptions stated in the monograph, this lower-bound property is the key condition used to establish A*'s optimality. Intuitively, it prevents the estimated total cost of a node on an optimal route from being pushed above the true optimal solution cost merely because the estimate is too optimistic or too pessimistic in the wrong direction.

### 4.3 Consistency

A heuristic is **consistent** when every edge \((n,n')\) satisfies

\[
 h(n)\leq c(n,n')+h(n'),
\]

with zero heuristic value at a goal. This is a triangle-inequality condition. The monograph explains how consistency implies admissibility and gives a stronger operational property: in the graph-search setting considered, a node removed from the priority queue has already been reached at its optimal cost, so reopening closed nodes is unnecessary.

The distinction matters to engineering. Admissibility protects the optimality of the returned solution; consistency can simplify the bookkeeping and state-management rules used by the implementation.

### 4.4 Assumption worth checking when extending the theory

The monograph introduces the general path problem using non-negative edge costs and later states a positive lower-bound assumption \(c(e)\geq\delta>0\) for its termination argument on infinite graphs. These are not interchangeable assumptions. A reader adapting the proof to a new domain should check the exact graph and cost assumptions required for termination, rather than carrying the theorem over without qualification. The grid experiments use positive integer move costs.

---

## 5. Grid model and heuristic used in the engineering study

The implementation study uses an eight-connected grid. A move to a horizontally or vertically adjacent cell costs **70** units; a diagonal move costs **99** units. The ratio \(99/70\) approximates \(\sqrt{2}\), while keeping path-cost and priority comparisons in integer arithmetic.

For coordinate differences \(\Delta x\) and \(\Delta y\), the octile heuristic is

\[
 h(n)=70\max(\Delta x,\Delta y)
      +(99-70)\min(\Delta x,\Delta y).
\]

This corresponds to taking as many diagonal steps as possible, then covering the remaining displacement with straight steps. In an obstacle-free grid it gives the exact distance under the selected move-cost model. Obstacles can only make a legal route longer, so the estimate remains a lower bound on the actual route cost.

The chosen integer scale avoids floating-point operations in the cost comparisons. The monograph reports a relative approximation error of approximately **+0.005%** in the diagonal-to-cardinal cost ratio. The same cost scale is used by the heuristic and edge costs, which is essential to the stated consistency/admissibility reasoning.

---

## 6. Research method documented in the monograph

The study is organised as a chain of reasoning rather than as a description of an algorithm alone.

### Stage 1 — Select a tractable central problem

A* was selected as a conceptual centre for heuristic pathfinding. Dijkstra's algorithm can be understood as the zero-heuristic case, while greedy best-first search prioritises the heuristic without accounting for the path cost already paid. This makes A* a useful basis for understanding both optimal and faster-but-less-constrained search strategies.

### Stage 2 — Formulate before optimising

The problem is first stated as a least-cost path problem on a graph. Grids are introduced later as an experimental domain, not as the definition of the underlying problem. This separation helps distinguish properties of the search algorithm from conveniences of a particular data representation.

### Stage 3 — Study primary and foundational literature

The reference list includes the original A* paper by Hart, Nilsson, and Raphael; the 1972 correction; foundational work on graph traversal and shortest paths; analysis of heuristic-search optimality; and representative literature on memory-bounded, incremental, weighted, symmetry-breaking, landmark-based, hierarchical, and learned search methods. It also cites practical grid-pathfinding resources and benchmark literature.

The literature review is used to position A* within a larger family of methods and to identify which part of the classical design each variant changes.

### Stage 4 — Derive and prove the core properties

The theory section develops the evaluation function and then treats admissibility and consistency separately. It uses a lemma about the shallowest open node on an optimal path to support the optimality argument, and explains why a consistent heuristic supports the no-reopening property.

### Stage 5 — Translate theory into engineering decisions

The implementation section records seven engineering decisions, labelled [E1]–[E7] in the monograph. Each decision is discussed in relation to the mathematical model, data representation, priority ordering, or expected runtime and memory behaviour.

### Stage 6 — Compare against a reference algorithm

The empirical section describes differential testing against Dijkstra's algorithm. Since both standard Dijkstra and A* with the stated admissible heuristic are intended to return optimal costs, disagreement in reachability or final cost is treated as evidence of a defect.

### Stage 7 — Interpret evidence and state limitations

The final discussion distinguishes expansion counts from machine-dependent timings, identifies the limitations of synthetic random grids, and explains when other search families may be more suitable.

---

## 7. Engineering design documented

The implementation described in the monograph is a C11 program using only the C standard library. The source itself is intentionally absent from this revised bundle, but the following design is described in the PDF.

| Decision | Design described | Reasoning recorded in the monograph |
|---|---|---|
| [E1] Cost model | Integer costs: 70 for cardinal moves and 99 for diagonal moves; octile heuristic on the same scale | Keeps comparisons in integer arithmetic and gives a grid heuristic matched to the movement model |
| [E2] State representation | Dense arrays indexed by `id = y * W + x` | Grid coordinates map directly to compact integer identifiers; avoids hash-table lookups and pointer-heavy structures |
| [E3] Open list | Binary min-heap | Supports efficient retrieval of the lowest-priority frontier element |
| [E4] Priority updates | Lazy deletion with stamped path-cost values | Avoids maintaining a decrease-key position index; stale heap records are discarded when popped |
| [E5] Closed-state handling | Compact per-node mark, relying on the consistent heuristic described | Uses the no-reopening property to simplify state management |
| [E6] Shared search kernel | One kernel configured to represent Dijkstra, A*, Weighted A*, and greedy best-first search | Makes algorithm comparisons less dependent on separate implementations |
| [E7] Diagonal movement rule | No corner cutting: a diagonal move is allowed only when both adjacent cardinal cells are free | Keeps legal transitions aligned with the movement model assumed by the octile heuristic and the cited grid-pathfinding convention |

The monograph estimates the principal per-cell state arrays at approximately 13 bytes per cell: a 64-bit cost value, a 32-bit parent index, and one byte of marks. It separately estimates heap storage at 32 bytes per heap entry, giving the stated memory model of approximately `13 × W × H` bytes for state plus `32 × heap-size` bytes for the heap. These are design estimates, not a complete operating-system-level peak-memory measurement.

The heap orders entries lexicographically by \((f,h)\), preferring smaller heuristic values when \(f\) ties. The text explains that this tie-breaking policy matters on the final \(f=C^*\) plateau, where optimal A* is free to choose among multiple nodes with the same estimated total cost.

The implementation section also identifies instrumentation counters for pushes, pops, stale pops, and maximum heap size, allowing priority-queue behaviour to be measured rather than inferred from elapsed time alone.

---

## 8. Validation and reported experimental results

### 8.1 Differential fuzzing

The monograph reports a test campaign of **400 randomly generated maps**, each of size **60 × 40**, with obstacle densities from **0.18 to 0.38** and varying seeds and start/goal pairs. It describes three checks:

- **P1:** A* and Dijkstra agree on whether a path exists and, when one exists, on the returned optimal cost.
- **P2:** Weighted A* with weight \(w=2\) returns a path whose cost does not exceed twice the optimal cost.
- **P3:** The lazy-deletion bookkeeping does not trust stale priority-queue entries.

**Reported result:** 400 trials and zero failures.

This is the result reported by the monograph. The random seeds, generated maps, C program, test harness, and raw test log are not included in the current bundle, so the campaign cannot be independently replayed from these files alone.

### 8.2 Designed-instance comparison

For one designed **160 × 100** map with barriers and scattered obstacles, the monograph reports the following node expansions:

| Search strategy | Expanded cells | Reported path-cost result |
|---|---:|---:|
| Dijkstra | 14,177 | Optimal reference |
| A* | 3,415 | Optimal; about 4.15× fewer expansions than Dijkstra |
| Weighted A* (`w = 2`) | 862 | Approximately +0.5% path cost |
| Greedy best-first | 411 | Approximately +9% path cost on this instance |

The example illustrates the intended distinction: reducing the number of expansions does not automatically preserve path optimality. Weighted A* is discussed with a bound tied to its weight, whereas greedy best-first has no general optimality guarantee.

### 8.3 Scaling benchmark at obstacle density 0.20

The monograph reports five repetitions per configuration on square random grids, with side lengths from 128 to 1024 and obstacle densities from 0.10 to 0.30. The table below reproduces the reported mean expansions and elapsed time for density **0.20**.

| Grid | Dijkstra | A* | Weighted A* (`w=2`) | Greedy |
|---|---:|---:|---:|---:|
| 128 × 128 | 12,654 (1.76 ms) | 3,448 (0.75 ms) | 176 (0.033 ms) | 163 (0.030 ms) |
| 256 × 256 | 50,668 (7.48 ms) | 12,983 (2.98 ms) | 310 (0.058 ms) | 310 (0.071 ms) |
| 512 × 512 | 202,594 (32.4 ms) | 46,913 (11.2 ms) | 617 (0.129 ms) | 645 (0.147 ms) |
| 1024 × 1024 | 809,293 (147 ms) | 185,813 (48.8 ms) | 1,250 (0.33 ms) | 1,324 (0.39 ms) |

The monograph's summary row reports the following cost penalties relative to the optimal solution for the 512 × 512 comparison: A* **0.0%**, Weighted A* **+4.7%**, and greedy **+7.8%**. It further reports that, over the tested density sweep, greedy's penalty reached **+15.5%**, while Weighted A* remained within its stated `w = 2` theoretical bound.

### 8.4 How to interpret these numbers

The expansion counts are generally more portable than the millisecond measurements because elapsed time depends on the machine, compiler, operating system, memory hierarchy, and benchmark conditions. The monograph itself identifies the single-machine, single-threaded, cache-sensitive nature of the timing results. It also notes that only solvable instances where all compared algorithms found a path were included in the scaling averages.

The benchmarks use synthetic random grids rather than the standard Grid-Based Path Planning Competition maps. The reported ratios are therefore evidence about the described test setup, not universal performance constants for every map or application.

---

## 9. Algorithm family covered

The historical and comparative section places A* among several related methods:

- **Dijkstra's algorithm:** equivalent to A* with a zero heuristic; optimal but uninformed.
- **Greedy best-first search:** prioritises estimated remaining distance and can be fast, but has no general optimality guarantee.
- **Weighted A*:** increases the heuristic's influence and accepts bounded suboptimality under the stated assumptions.
- **IDA*, SMA*, and RBFS:** address A*'s memory demands using different memory-bounded search strategies.
- **LPA* and D* Lite:** reuse search information when the graph changes, especially in dynamic navigation settings.
- **ARA*:** begins with a looser bound and progressively improves solution quality as time allows.
- **Jump Point Search:** removes symmetric exploration on suitable uniform-cost grids.
- **ALT:** uses landmark distances and triangle inequalities to construct stronger heuristics for road graphs.
- **Contraction hierarchies:** invest in preprocessing to accelerate repeated queries on large road networks.
- **Neural A* and learned heuristics:** explore data-driven guidance and the relationship between learning and search guarantees.

These methods are presented as a taxonomy and decision context. They are not all implemented or benchmarked by this project.

---

## 10. Limitations and threats to validity

The monograph identifies several limits that should remain visible when interpreting the study:

1. **Synthetic maps:** random grids do not represent every real navigation environment or standard competition map.
2. **Machine-specific timing:** reported milliseconds are sensitive to hardware, compiler settings, operating system, and cache behaviour.
3. **Single-threaded execution:** the described implementation does not evaluate parallel search.
4. **Dense-grid storage:** allocating state arrays proportional to the entire grid may be inefficient when the map is huge but the explored region is sparse.
5. **Lazy-heap growth:** duplicate entries simplify priority updates but can increase heap memory and stale-pop work on difficult instances.
6. **Integer diagonal approximation:** the 99:70 ratio approximates \(\sqrt{2}\), introducing the small systematic distortion recorded in the engineering discussion.
7. **Missing executable artifacts:** the revised bundle does not include code, raw data, logs, or seeds; a reader cannot rerun the reported implementation tests from this repository alone.
8. **Scope of guarantees:** A*'s guarantees depend on the graph, edge-cost, heuristic, and termination assumptions. They should not be generalised to a different domain without checking those assumptions.

A useful next research iteration would publish the implementation, exact compiler/build flags, machine specification, random-seed list, generated-map format, raw per-run outputs, and a script that reproduces each table and figure. That would turn the current documented study into a more fully reproducible experimental artifact.

---

## 11. Repository contents

```text
A_Star_Monograph_Revised/
├── astar.c
├── A_Star_Research_Monograph.pdf
├── A_Star_Research_Monograph.tex
├── bench.csv
├── images
│   ├── fig_benchmarks.png
│   └── fig_search_maps.png
└── README.md

```

### File descriptions

- **`A_Star_Research_Monograph.pdf`** — the typeset nine-page monograph.
- **`A_Star_Research_Monograph.tex`** — the consolidated LaTeX source for the document. The section text, mathematical content, bibliography, and document structure are contained in this one file.
- **`images/fig_search_maps.png`** — the search-visualisation figure used in the empirical discussion.
- **`images/fig_benchmarks.png`** — the benchmark figure used in the scaling discussion.
- **`README.md`** — this project and research-methodology guide.

There are no separate section `.tex` files and no separate `.bib` file in this bundle; the bibliography is embedded in the consolidated LaTeX source.

---

## 12. Building the PDF from source

The PDF is already included. Rebuilding it is optional and requires a LaTeX installation with XeLaTeX and the packages used by the source.

### 12.1 Build requirements

- XeLaTeX (the source uses `fontspec` and `unicode-math`).
- EB Garamond text fonts.
- Asana Math math font.
- The LaTeX packages: `geometry`, `graphicx`, `xcolor`, `amsmath`, `amsthm`, `booktabs`, `array`, `tabularx`, `enumitem`, `algorithm`, `algpseudocode`, `tcolorbox`, `fancyhdr`, `caption`, `multicol`, `natbib`, and `hyperref`, together with the standard packages loaded by the TeX distribution.

The source currently points to an EB Garamond installation at:

```text
/usr/share/fonts/truetype/ebgaramond/
```

That is an environment-specific font path, not a portable path guaranteed to exist on every computer. On another operating system, install EB Garamond and update the `Path=` value and font filenames in the `\setmainfont` declaration to match the local installation. Ensure XeLaTeX can also find the Asana Math font.

### 12.2 Build commands

Run the commands from the project root, where the `.tex` file and `images/` directory are located:

```sh
xelatex -interaction=nonstopmode -halt-on-error A_Star_Research_Monograph.tex
xelatex -interaction=nonstopmode -halt-on-error A_Star_Research_Monograph.tex
gcc astar.c -o astar
./astar
./astar --test
./astar --banch 
./astar --demo
```

Two passes allow the table of contents, cross-references, and PDF bookmarks to settle. If your TeX distribution reports a missing package or font, install the missing dependency or adjust the font configuration before rebuilding.

### 12.3 Source structure

The `.tex` file contains the document preamble, metadata, disclaimer, abstract, table of contents, all substantive sections, figures, mathematics, bibliography, and document closing. The `images/` directory is required because the LaTeX source loads the two figures by filename.

---

## 13. Suggested reading order

For a reader learning the subject, the following order follows the logic of the investigation:

1. **Research Method** — understand how the problem is framed and how evidence is intended to be used.
2. **First-Principles Theory** — work through the graph model, evaluation function, admissibility proof, and consistency result.
3. **Historical and Algorithmic Landscape** — understand what A* changed and how later methods address its limitations.
4. **Engineering** — connect the mathematical properties to costs, memory layout, priority queues, and tie-breaking.
5. **Empirical Validation** — examine how the theory is compared against an established optimal-search baseline.
6. **Discussion and Conclusions** — assess the claims, limitations, and algorithm-selection guidance.

A productive way to study the monograph is to pause after each theorem or engineering decision and ask: *Which assumption makes this statement valid? What would break if that assumption were removed? What observable test could expose such a failure?* This keeps the exercise focused on reasoning rather than memorisation.

---

## 14. Further work

The following extensions are natural research exercises. They are suggestions for future work, not completed features of this bundle.

- **Reproducibility package:** restore the C implementation in a separate source repository and provide exact seeds, build flags, machine details, raw measurements, and scripts that regenerate the figures and tables.
- **Heuristic verification:** generate small graphs automatically and test admissibility and consistency conditions against exact distances computed by Dijkstra.
- **Tie-breaking study:** compare smaller-`h`, larger-`g`, FIFO, and LIFO ordering while holding the graph and heuristic constant.
- **Priority-queue comparison:** evaluate binary heaps against indexed heaps and bucket/radix-style queues under suitable integer-cost assumptions.
- **Memory accounting:** measure peak resident memory and heap growth, not only the nominal per-cell arrays.
- **Benchmark generalisation:** add standard public grid benchmarks and report per-instance results rather than only aggregate means.
- **Dynamic environments:** compare repeated A* planning with LPA* or D* Lite when edge costs change over time.
- **Heuristic robustness:** construct adversarial examples that are admissible but inconsistent, and measure the implementation cost of node reopening.

Each extension should begin with a falsifiable question, define its assumptions, control the variables that affect the comparison, and report negative or inconclusive results as carefully as positive ones.

---

## 15. Selected references and intellectual context

The complete bibliography is included at the end of the LaTeX source and in the PDF. The foundational and representative works include:

- Hart, Nilsson, and Raphael (1968), *A Formal Basis for the Heuristic Determination of Minimum Cost Paths* — foundational A* formulation and theory.
- Hart, Nilsson, and Raphael (1972), correction to the original paper.
- Dijkstra (1959), *A Note on Two Problems in Connexion with Graphs* — shortest-path foundation.
- Dechter and Pearl (1985), *Generalized Best-First Search Strategies and the Optimality of A* — analysis of heuristic search and optimality.
- Pearl (1984), *Heuristics: Intelligent Search Strategies for Computer Problem Solving* — broader heuristic-search foundations.
- Korf (1985), *Depth-First Iterative-Deepening: An Optimal Admissible Tree Search* — memory-bounded search.
- Pohl (1970), *Heuristic Search Viewed as Path Finding in a Graph* — weighted heuristic search.
- Likhachev, Gordon, and Thrun (2004), *ARA*: Anytime A* with Provable Bounds on Sub-optimality* — anytime bounded-suboptimal search.
- Koenig and Likhachev (2002), *D* Lite* — incremental heuristic search.
- Harabor and Grastien (2011, 2012), work on Jump Point Search and grid pathfinding.
- Goldberg and Harrelson (2005), landmark-based shortest-path methods.
- Geisberger et al. (2008), contraction hierarchies for road networks.
- Sturtevant (2012), benchmark methodology for grid-based pathfinding.
- Asai and Fukunaga (2016), analysis of A* tie-breaking.
- Yonetani et al. (2021), neural A* search.

The references are included to support further reading and to situate this learning exercise within the established literature. The monograph does not claim that the underlying A* algorithm or the surveyed variants are original contributions of this project.

---

## 16. Research-use note

Readers may use this bundle as a study guide, a starting point for independent implementation, or a framework for designing a more reproducible experiment. When reusing its benchmark figures or conclusions, cite the monograph as a personal study and preserve the distinction between results reported in the document and results independently reproduced by the reader.

**Document author:** Joseph G. Anointed  
**Email:** [seth.cse@gmail.com](mailto:seth.cse@gmail.com)  
**Date:** November 16, 2026
