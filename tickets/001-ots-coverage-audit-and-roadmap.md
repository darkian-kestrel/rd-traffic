# Ticket 001 — OpenTrafficSim Coverage Audit and Evidence-Based Development Roadmap

## Mission

Perform a repository-wide, source-backed audit of the current Red Dust Traffic Engine (RDTE) against the **full relevant OpenTrafficSim (OTS) project**, then publish a durable coverage matrix and a dependency-ordered roadmap that accurately records:

1. What RDTE already implements.
2. What is only partially implemented or approximated.
3. What OTS provides that RDTE does not yet provide.
4. What is intentionally out of scope, replaced by a native design, or not applicable to RDTE.
5. What cannot yet be verified from the available source and tests.

This ticket is an **analysis and documentation task only**. It must not add further OTS-derived functionality, extend the port, refactor existing engine code, or change runtime behaviour. The purpose is to establish an honest baseline before more implementation proceeds.

The previous autonomous run created a substantial native C++20 codebase quickly. That is useful progress, but elapsed time, file count, test count, and successful compilation do not establish that OTS has been fully ported or that RDTE is semantically equivalent to OTS. Do not describe this work as a complete OTS port unless the audit can prove that claim—which is not expected.

## Execution context

The workflow clones OTS into a temporary directory outside this repository and exposes:

- `OTS_DIR`: absolute path to the local OTS checkout.
- `OTS_COMMIT`: exact commit SHA checked out by the workflow.

Use this local source tree as the primary reference. Do not web-search, browse the network, or attempt external research in headless mode. If either environment variable is absent or the checkout is incomplete, report that explicitly and use the repository's existing reference documentation only as provisional evidence. Do not invent an OTS commit SHA.

The initial implementation run used OTS commit:

`9be2a259d3fe27447bb5a5976463d25b55b04166`

The audit must use the exact checkout supplied by the current workflow and record it. If it differs from the initial commit, explicitly identify the delta relevant to the audit.

## Scope

### A. Establish the actual RDTE baseline

Inspect the entire repository, not just README claims:

- All public headers under `include/`.
- All implementation files under `src/`.
- Tests and their assertions under `tests/`.
- Examples, benchmarks, CMake configuration, workflow configuration, and all existing documentation.
- Public C++ API and C ABI.
- Current Git history where it helps establish what was actually implemented.

Build and run the current code before making conclusions, if the runner permits:

- Clean CMake configure/build.
- Full CTest suite.
- Sanitizer build and test run where supported.
- Example scenario.
- Benchmarks only as a smoke test; do not spend this ticket tuning performance.

Record exact commands, compiler/toolchain versions, exit codes, test counts, and limitations. Do not silently repair code to make the audit pass. If the baseline does not build or tests fail, record the failure and continue the static audit.

### B. Inventory the full OTS project

Inspect the OTS repository structure and module boundaries. Do not limit the inventory to the model classes already cited in `docs/REFERENCE.md`.

Create a structured inventory of OTS modules, packages, and important subsystem families, including (where present in this checkout):

- Core domain types, GTU/road-user abstractions, vehicle characteristics, parameters and units.
- Network topology, links, lanes, lane structures, routes, lane-based routing, network loading/import/export.
- Tactical, operational, strategic and perception layers.
- Car-following models and variants.
- Lane-changing models, incentives, cooperation, relaxation, gap acceptance and mandatory lane changes.
- Conflict modelling, junction priority, traffic lights, traffic control and signs.
- Pedestrians, bicycles, public transport, stops, parking and other road-user/transport facilities.
- Demand, generation, distributions, origin-destination flows, route choice and assignment.
- Simulation time, event scheduling, model lifecycle, replication, warm-up, statistics and detectors.
- Calibration, validation, test scenarios and example models.
- XML, GIS, OpenDRIVE, editor, GUI, animation, visualisation and other tooling.
- Dependencies and integration modules such as DSOL, DJUNITS, DJUTILS, and any additional modules discovered.

The inventory must be grounded in the actual OTS checkout. Use module/package names and representative source paths/classes. Do not assume the list above is exhaustive; discover the repository's real structure.

For every subsystem, classify its relevance to RDTE:
- **CORE** — important to the engine's stated general-purpose traffic simulation mission.
- **GAME-RELEVANT** — useful for a real-time open-world game but not necessarily required in the first engine releases.
- **OPTIONAL** — valuable extensions for research, transport planning or specialised applications.
- **OUT-OF-SCOPE** — presentation/editor/application functionality that should not live in the engine core.
- **REPLACED** — OTS infrastructure deliberately replaced with a different native architecture.
- **UNDECIDED** — needs an explicit architectural decision.

Do not confuse "not needed in a game" with "not relevant to a reusable traffic engine". Explain classification decisions.

### C. Build a source-backed RDTE ↔ OTS coverage matrix

For every relevant OTS subsystem and major model family, record one of these statuses:

- **IMPLEMENTED** — RDTE has a corresponding working implementation and the audit verifies the behaviour.
- **PARTIAL** — some behaviour exists, but important semantics, variants, cases, or integrations are absent or simplified.
- **OMITTED** — no corresponding RDTE implementation exists.
- **REPLACED** — RDTE intentionally uses a different architecture or mechanism; explain the replacement and its implications.
- **NOT_APPLICABLE** — OTS functionality is outside the agreed engine scope; explain why.
- **UNVERIFIED** — insufficient source or test evidence to make a reliable determination.

Every matrix row must include:
1. OTS module/package and representative source path/class.
2. RDTE source path(s), or explicit absence.
3. Status.
4. What behaviour is actually implemented.
5. What is missing, approximated, or different.
6. Evidence: specific tests and assertions, not merely test names.
7. Consequence/importance for RDTE.
8. A recommended next action or explicit reason to omit.

Use granular rows. A broad row such as "traffic simulation implemented" is unacceptable. Separate model families and subsystems where their semantics differ.

### D. Verify semantic fidelity, not just feature-name matching

For every major model claimed in RDTE, compare the implementation against the actual OTS source and document semantic differences. At minimum audit:

- IDM, IDM+, IDM+multi and all relevant OTS variants.
- Desired speed and speed-limit handling.
- Desired headway, dynamic headway, relaxation and parameter defaults.
- LMRS lane-change model, including its desire/incentive components, thresholds, cooperation, courtesy, mandatory lane changes and cancellation rules.
- Gap acceptance, relaxed/informed acceptance and conflict handling.
- Lane-based perception and leader/follower search, including branching lane structures and lane changes.
- Vehicle dynamics, acceleration/deceleration bounds and integration assumptions.
- Junction conflicts, priority rules, stop/yield/all-stop semantics and traffic-light response.
- Roundabouts, merges, diverges and multi-lane junction movement constraints.
- Pedestrian and bicycle behaviour, crossings and interactions with motor traffic.
- Public transport and stop behaviour.
- Demand/generator processes, distributions and route assignment where relevant.
- Simulation scheduling, time advancement, determinism and statistics.

For each comparison:
- Trace the relevant OTS implementation and RDTE implementation.
- State whether RDTE is mathematically equivalent, behaviourally similar, deliberately different, simplified, or not implemented.
- Identify parameter/default mismatches and edge-case differences.
- Explain whether the difference is a bug, an intentional game-engine trade-off, or an open design decision.
- Do not claim equivalence because equations have similar names. Verify the full formula, sign conventions, units, parameter sourcing, boundary handling, and integration into the simulation loop.
- Where OTS itself has quirks or defects, record the observed behaviour and RDTE's choice without automatically treating OTS as infallible.

### E. Audit test quality and evidence

Assess whether the existing tests meaningfully establish the behaviour claimed by documentation.

For each major model family:
- Map tests to implementation requirements.
- Identify assertions that are merely smoke checks versus quantitative/analytic behavioural checks.
- Identify missing edge cases, invariants, regression tests and cross-model interaction tests.
- Check whether tests compare against OTS reference outputs, published analytical expectations, or only self-consistency.
- Check deterministic tests for meaningful coverage and whether they can pass despite incorrect model behaviour.
- Inspect the benchmark methodology and distinguish throughput measurements from simulation validity.

Do not inflate the test count into a coverage claim. If the test harness contains hundreds of assertions but lacks a required model test, say so.

Do not implement the missing tests in this ticket. List them in the roadmap.

### F. Audit dependencies and replacement architecture

Inspect OTS dependency declarations and actual dependency usage. Produce a dependency map that separates:

- OTS modules required by each subsystem.
- External libraries and their roles.
- Functionality RDTE reimplements natively.
- Functionality RDTE deliberately excludes.
- Functionality that may be better adopted from another library in a future task.

RDTE currently aims to remain a portable C++20 core with no mandatory third-party runtime dependencies. Preserve that goal as a design constraint, but do not force it at the expense of sound engineering. If a dependency is genuinely justified, record it as a decision for future evaluation rather than introducing it now.

Do not copy OTS source into RDTE. The current task is source inspection and documentation.

### G. Produce an implementation roadmap based on the audit

Write a dependency-ordered roadmap that maps the current implementation to the complete intended engine.

The roadmap must:
- Begin from the actual current code, not an imagined blank slate.
- Preserve and credit working subsystems already implemented.
- Separate correctness gaps from entirely missing capabilities.
- Distinguish CORE, GAME-RELEVANT, OPTIONAL and OUT-OF-SCOPE work.
- Identify dependencies between tasks and the order in which work should happen.
- Define coherent, substantial implementation milestones rather than one ticket per tiny feature.
- Include acceptance criteria and evidence expected for each milestone.
- Identify which OTS capabilities should never be ported because RDTE has a deliberate replacement or they do not belong in the core.
- Include a path toward a reusable engine, not just a Red Dust-specific traffic script.
- Include a Godot adapter as a later consumer/integration milestone, not as a dependency of the C++ core.
- Include left-hand traffic as a first-class acceptance requirement across relevant network, routing, behavioural and junction systems.
- Explicitly identify any features required for the Red Dust integration contract (stable IDs, lane/network import, agent state export, deterministic stepping, lifecycle and threading rules), without implementing that adapter here.
- Avoid speculative calendar estimates. If relative effort is useful, use XS/S/M/L/XL and explain uncertainty.

The roadmap must make it possible for a future autonomous run to resume development intelligently even if that run ends unexpectedly. It should be sufficiently detailed that an agent can select the next incomplete milestone without repeating this audit.

## Required deliverables

Create or update the following files:

### 1. `docs/audits/OTS_COVERAGE_AUDIT.md`

The authoritative audit report. It must contain:
- Audit scope and exact RDTE commit.
- Exact OTS commit and checkout provenance.
- Build/test baseline.
- OTS module inventory and relevance classification.
- Complete coverage matrix.
- Semantic fidelity analysis.
- Test/evidence audit.
- Dependency/replacement map.
- Major risks and unresolved questions.
- Clear overall conclusion: what RDTE currently is, what it is not, and how far it is from the intended engine.

### 2. `ROADMAP.md`

Create a root-level roadmap if absent, or update the existing one. It must be the authoritative implementation plan after this audit.

Include:
- Current verified baseline.
- Completed capabilities with source/test evidence.
- Partial and missing capabilities.
- Dependency-ordered future milestones.
- Explicit next recommended implementation milestone.
- Links to relevant audit sections.
- A rule requiring future implementation tickets to update the roadmap's status/evidence when they complete work.

Do not mark a milestone complete based solely on code existing; require passing validation evidence.

### 3. `docs/ARCHITECTURE.md` and `docs/MODELS.md` / other existing docs

Update only where necessary to correct inaccurate or overconfident statements revealed by the audit. Keep detailed findings in the audit rather than duplicating the entire matrix across docs. If current claims cannot be verified, qualify them and link to the audit.

### 4. `docs/audits/OTS_COVERAGE_MATRIX.csv`

Machine-readable summary of the coverage matrix. Use stable IDs, one subsystem/model per row, and consistent status/relevance enumerations. Include source path and evidence columns. CSV must parse cleanly and have no malformed multiline fields.

### 5. `docs/ROADMAP_DECISIONS.md`

Record important architecture decisions and unresolved decisions discovered during the audit. Each entry should state context, options, current decision/status, rationale, and consequences. Do not silently make large architecture changes in this ticket.

## Non-goals and hard restrictions

- Do **not** implement, port, refactor, optimise, or add runtime functionality.
- Do **not** modify public C++/C APIs or simulation behaviour.
- Do **not** add OTS source files, submodules, vendored dependencies, generated OTS binaries, or copied source.
- Do **not** add third-party dependencies.
- Do **not** rewrite the existing engine merely because the audit finds differences.
- Do **not** claim "full OTS port", "complete OTS coverage", or semantic equivalence without exhaustive evidence.
- Do **not** delete existing working code or tests.
- Do **not** invent test results, source references, module names, OTS behaviour or performance numbers.
- Do not spend the run on broad prose or a generic feature wishlist. The deliverable must be an evidence-rich technical audit and actionable roadmap.
- Keep the project buildable; because this is documentation-only, source/build changes should be zero.

## Evidence and quality bar

A successful ticket must satisfy all of the following:

1. Every relevant OTS module/package has been inventoried from the checked-out repository.
2. Every major OTS subsystem is represented in the coverage matrix, including omitted subsystems.
3. Every major RDTE capability is traced to implementation and tests.
4. Model comparisons are based on source-level inspection, not README descriptions alone.
5. The audit distinguishes feature presence from semantic fidelity.
6. The roadmap is dependency-ordered and actionable.
7. Existing documentation claims are corrected where necessary.
8. The CSV parses and matches the Markdown matrix.
9. No runtime source, public API, dependency or build behaviour changed.
10. The report records uncertainty honestly and does not infer equivalence from passing tests alone.

## Publication and interruption strategy

The current workflow owns Git publication. Do not create commits or push directly; leave the completed and partially completed work in the worktree for the workflow's final publication step. Do not commit temporary workflow-generated files such as `opencode.jsonc`.

Organise the work into internally consistent documentation milestones so the final worktree remains reviewable:
1. Audit inventory and baseline evidence.
2. Coverage matrix and semantic comparisons.
3. Test/dependency audit and roadmap.
4. Final cross-check and documentation corrections.

If time or model quota is exhausted and OpenCode exits normally, the workflow should publish the accumulated worktree. If the runner itself is terminated before publication, no workflow can guarantee recovery of uncommitted runner-local files; therefore prioritise writing coherent durable report sections and updating the roadmap as soon as each major section is complete. Clearly mark incomplete areas as pending. Do not mark the ticket complete unless the quality bar above is met.

## Final report

At completion, report:
- Exact RDTE commit audited.
- Exact OTS commit audited.
- OTS modules/packages inventoried and count.
- Coverage matrix row count and status totals.
- Number of model families compared at source level.
- Build/test commands and outcomes.
- Documentation files created/updated.
- Any unresolved or unverified areas.
- Confirmation that runtime source/API/dependencies were not changed.
- The next recommended implementation milestone and why it is the correct dependency-order choice.
