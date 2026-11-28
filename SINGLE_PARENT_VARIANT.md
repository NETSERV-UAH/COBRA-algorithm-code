# Supplementary single-parent construction variant

## Status and provenance

This variant addresses reviewer 3, comment 1. It is additional code for
inspection and testing, separate from the implementation used to generate the
numerical results reported in the article. No article results are replaced by
this code update, and no new performance measurements are supplied here.

The supplied public-code snapshot is the starting point. Before modification,
its `functions/ConstructionPhase.m` matched the public file on `main` at commit
[`6feeae087d5d4b24698e12604ed67940855df458`](https://github.com/NETSERV-UAH/COBRA-algorithm-code/tree/6feeae087d5d4b24698e12604ed67940855df458).
The adaptation ports the parent-map mechanism from the research implementation
to the public `ConstructionPhase` interface.

## Changes

Only the construction phase changes algorithmic behavior. The public signatures
of `ConstructionPhase` and `RunMDTAorCobra`, their output formats, the exploration
phase, weighting expressions, and reference MILP are retained.

1. A separate `parent(vertex, tree)` map persists across all destinations in a
   construction call. Zero denotes a vertex with no accepted parent in that tree.
2. On reaching a vertex already in the current tree, backward search follows its
   accepted parent chain to the source instead of selecting a new predecessor.
3. Parent assignments are committed only after finding a complete route to the
   source and applying the existing cycle-removal step. Failed searches do not
   change accepted parents.
4. Predecessor eligibility checks parent consistency and prevents sharing a
   directed arc across trees. MDTA also excludes the opposite direction of a
   physical link used by another tree. COBRA retains its reverse-arc bypass rule.
5. Cost updates preserve reverse arcs already accepted by another tree. Bypass
   availability is restored only for unused candidates whose arcs are unreserved.
6. Arc reservations are derived from the final route after cycle removal. The
   accepted-bypass update indexes `used_bypass_edges`, rather than indexing the
   unfiltered list of attempted bypasses. Restoration processes only unused
   bypasses once. These changes align the public implementation with the
   reference parent-map implementation.

The parent constraint applies to both COBRA and MDTA because they call the same
construction phase. This change does not add an optimality or completeness
guarantee to either heuristic.

## Files

| File | Change |
| --- | --- |
| `functions/ConstructionPhase.m` | Parent tracking, compatible branch attachment, and protected arc/bypass reservations. |
| `test/single_parent/test_single_parent.m` | Eight MATLAB unit tests checking structural and interface properties. |
| `README.md` | Visible variant notice and distinction from article results. |
| `SINGLE_PARENT_VARIANT.md` | Scope, changes, provenance, and validation instructions. |

## Validation status

On 2026-11-28, MATLAB R2024b's standalone Code Analyzer (`mlint`) reported no
syntax errors in the modified construction file or the new test file. The
construction file retains style/performance warnings concerning brackets and
array growth; the test file has no analyzer diagnostics.

The adapted `LinkMode`, `RestoreNotUsedCrossedLinks`, `ArcAvailable`, and
`UpdateMtrxCost` bodies were compared mechanically with the research
implementation. They match after normalizing identifiers and mode strings,
removing comments, and excluding an unused iteration counter.

**The MATLAB unit tests have not been executed in the preparation environment.**
MATLAB batch startup exited with status 1 without producing diagnostics. Static
checks and source comparison do not establish runtime correctness or reproduce
the static or dynamic experiments.

From this snapshot's root, run:

```matlab
addpath(genpath(pwd));
results = runtests('test/single_parent');
assertSuccess(results);
```

The tests cover branch reuse, opposite-direction use by COBRA, physical-link
separation in MDTA, failed destinations, stability across destination prefixes,
and the public result-table schema. Structural checks also exercise USNET and
Rand with two roots, two destination orders, two to four requested trees, and
both disjointness modes. They inspect indegrees, acyclicity, root reachability,
topology membership, route/tree consistency, arc reservations, and disjointness.
These are software checks, not a rerun of the article's experimental campaigns.

Use a separate checkout and separate result directories when comparing variants.
Do not add both checkouts with `addpath(genpath(...))` in the same MATLAB session;
otherwise path precedence may select the wrong implementation.

## Citation and archival metadata

The inherited `CITATION.cff` and release DOI describe the original software
release. They have not been relabeled to claim that the supplementary variant
was archived under that DOI. Cite this variant by its exact published commit;
if a separate release is later archived, use the identifier actually assigned
to that release.
