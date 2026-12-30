# Ticket 002 — Continuous OTS-Informed Engine Implementation Sprint

## Mission

Bring RDTE all the way to **M7 — Godot adapter contract + adapter — complete**, satisfying the acceptance criteria and evidence requirements for every applicable roadmap milestone M1 through M7. The final target is M7, not merely the next milestone, a useful subset, a working core, or a collection of incremental edits.

This is a **continuous implementation sprint**, not a phase plan. M1–M7 are completion requirements and dependency references, not separately authorised phases. Work through the dependencies and keep progressing until the complete M7 target is met. Do not stop at a milestone boundary, do not wait for a follow-up ticket, and do not interpret the roadmap's milestone headings as execution gates.

The purpose of the roadmap is to make progress measurable and resumable if OpenCode, GitHub Actions, model quota, or other infrastructure stops the run partway through. It is a progress map and dependency reference—not a sequence of separately authorised phases.

## Authoritative starting point

Read these files in full before changing code:

- `ROADMAP.md`
- `docs/audits/OTS_COVERAGE_AUDIT.md`
- `docs/audits/OTS_COVERAGE_MATRIX.csv`
- `docs/ROADMAP_DECISIONS.md`
- `docs/ARCHITECTURE.md`
- `docs/MODELS.md`
- `docs/NETWORK.md`
- `docs/REFERENCE.md`
- `docs/BUILDING.md`
- `docs/PERFORMANCE.md`

Also inspect the current source tree, tests, examples, benchmarks, CMake configuration, public C++ headers, C ABI and recent Git history. The audit is the baseline, not a substitute for checking the current checkout.

The workflow provides:
- `OTS_DIR`: path to a temporary local OTS checkout outside this repository.
- `OTS_COMMIT`: exact commit checked out for this run.

Use the local OTS source as the primary technical reference. Do not web-search or browse external sites in headless execution. Record the exact OTS commit used in the sprint evidence. The audit used `9be2a259d3fe27447bb5a5976463d25b55b04166`; if the current checkout differs, inspect relevant changes before relying on old source-level conclusions. Do not copy the OTS repository into RDTE, add it as a submodule, or vendor the Java project wholesale.

## Non-negotiable execution model

1. **Reach the final milestone.** The required destination is M7 complete, with M1–M6 prerequisites and acceptance evidence satisfied. Do not stop after M1, M2, M3, or any other intermediate milestone. A milestone becoming complete is a checkpoint, not a reason to stop or request another ticket.
2. **Use dependencies to choose work, not phase gates.** Prefer work whose prerequisites are satisfied and whose completion unlocks other work. When one dependency blocks a task, move to another valuable, unblocked task elsewhere in the roadmap rather than idling or treating the blocked task as the end of the sprint.
3. **Do not create a new phase plan.** Do not split this ticket into M1/M2/etc. execution phases, do not write a sequence of future tickets, and do not wait for a milestone-specific ticket. The existing roadmap headings are organisational labels only.
4. **Keep the roadmap current as a progress map.** Update statuses and evidence when meaningful work is completed. Record partial implementation accurately. Preserve completed evidence. Never mark a capability complete merely because code exists or compiles.
5. **Leave a resumable repository.** At all times, keep changes coherent, buildable where practical, tested, documented and committed by the workflow after the agent exits. A later run must be able to inspect the repository and continue without repeating completed work.
6. **Do not spend the sprint redoing Ticket 001.** The source-backed audit and coverage matrix are complete. Revisit an audit finding only when implementation reveals that it is wrong, stale, or needs a targeted clarification. Correct it with evidence rather than restarting the full audit.
7. **Do not stop after documentation.** This ticket requires runtime implementation, meaningful tests, and corresponding documentation/roadmap updates.

## Engineering target

RDTE is a general-purpose, reusable microscopic traffic engine, not a Red Dust-only script. Preserve the C++20 core and its independence from Godot. Red Dust must eventually consume it through a stable, versioned integration boundary.

The engine should progressively provide:

- Authoritative directed road networks, stable external identifiers, lanes, lane adjacency, connectivity, routes, junctions and conflict geometry.
- OTS-informed operational, tactical and strategic traffic behaviour, including car-following, lane changing, perception, gap acceptance, cooperation and route-related incentives.
- Traffic control, signal response, priority, merges, diverges, roundabouts, crossings and interactions between road-user classes.
- Heterogeneous vehicle and road-user characteristics, reproducible distributions, demand generation and route assignment.
- Public transport and stop behaviour where justified by the audit and roadmap.
- Detectors, measurements, traffic indicators, replication and warm-up conventions where relevant.
- Deterministic, controllable simulation advancement suitable for real-time game integration.
- A documented and testable lifecycle, threading model, stable IDs and C ABI.
- Portable builds, meaningful performance evidence and a maintainable dependency policy.

Left-hand traffic is a first-class configuration, not a geometry mirroring trick or a Red Dust-specific patch. Preserve right-hand traffic support where the architecture supports both.

## Continuous work priorities

Use the audit matrix and roadmap to identify the highest-value unfinished work at each point. The following are priorities and dependency relationships, not a required serial schedule. Continue into other unblocked areas whenever one area is blocked.

### Correctness and model fidelity

- Resolve semantic mismatches and weak evidence identified in the audit, including desired-speed boundary cases, IDM/IDM+ multi-leader behaviour, synchronisation acceleration, relaxation initialisation and timing, lane-change continuation/cancellation, angle boundaries and bus-stop priority.
- Strengthen tests from smoke/completion checks to analytic, quantitative and interaction assertions.
- Implement branch-aware leader/follower perception and correct longitudinal mapping for neighbouring lanes.
- Implement second-lane-changer gap checks and the remaining safe lane-change acceptance cases.
- Implement OTS-informed Desire/Urgency aggregation and the relevant incentive, cooperation, mandatory-lane-change, cancellation and bookkeeping semantics. Preserve deliberate documented deviations where they are technically justified.
- Improve conflict modelling and generation for arbitrary lane networks, not only hand-built builder scenarios.
- Test both LHT and RHT across relevant model and network behaviours.

### Network and interoperability

- Select and implement a sound network interchange strategy based on the existing decision record and actual requirements. Preserve stable external IDs for nodes, lanes, links and junctions.
- Support robust import validation, useful diagnostics and explicit failure for unsupported or malformed constructs; do not silently discard important network semantics.
- Improve imported curve geometry and topology fidelity as required.
- Ensure imported networks can build/validate/simulate with generated conflict geometry and both handedness configurations.
- Strengthen the C ABI and core integration contract: stable ID-based agent queries, state export (including braking/indicator state where applicable), network/configuration access, lifecycle, error reporting, ABI versioning and explicit threading rules.
- Keep Godot out of the core. Implement core-side adapter prerequisites and a small consumer example or ABI integration test where useful; do not make this repository depend on Godot or turn the core into a rendering layer.

### Demand, road users and measurement

- Implement typed, deterministic distribution samplers and per-generator random streams.
- Expand heterogeneous vehicle/road-user characteristics where supported by the audit, including relevant van, emergency and moped categories without regressing existing classes.
- Add useful OD demand, route choice and assignment capabilities over imported networks.
- Improve public-transport line/departure/stop semantics where the roadmap and recorded decisions justify them.
- Extend detectors beyond counts and add analytically testable traffic indicators, travel-time/delay measurements, replication and warm-up conventions.
- Keep optional research features optional; do not divert the sprint into explicitly excluded OTS infrastructure or speculative extensions.

### Robustness, performance and portability

- Profile actual hot paths before optimising. Replace allocation-heavy or costly operations only when measurements justify the change.
- Preserve deterministic behaviour and test it under relevant configurations.
- Define and enforce simulation and C ABI threading/lifecycle guarantees. If single-threaded operation is the correct current contract, state and test that explicitly rather than implying thread safety.
- Improve robustness under dense, heterogeneous and complex network scenarios.
- Add or improve GCC/Clang/MSVC and ARM64 build coverage where the environment permits. Report untested platforms honestly.
- Keep benchmarks reproducible and report machine, compiler, build mode, scenario, agent count and measurement method. Throughput alone is not proof of model validity.

## Architecture and reuse constraints

- Keep the simulation core independent of Godot, Red Dust source files, rendering, UI and game-specific presentation.
- Do not introduce a dependency merely because OTS uses it. Evaluate whether a native implementation is preferable; if a dependency is justified, record version, provenance, licence, platform implications and why it is needed.
- Do not mechanically translate Java class hierarchies. Use idiomatic C++ ownership, value types, explicit interfaces and data structures suited to the engine's runtime.
- Avoid premature abstraction, but do not hard-code assumptions that prevent network import, multiple handedness modes, additional road-user types or external consumers.
- Preserve existing correct functionality. Do not rewrite working subsystems without a demonstrated reason and regression evidence.
- Do not represent placeholders, approximations or unsupported behaviour as complete.
- Do not weaken, delete or bypass tests to make the suite pass.
- Do not claim exact OTS parity unless source-level semantics and adequate behavioural tests establish it. Document intentional differences and their consequences.

## Validation requirements

For every coherent implementation change:

1. Add or update tests that exercise the actual changed behaviour, including boundary cases and regressions.
2. Run the narrow relevant tests during development.
3. Run the broadest practical test suite before the run ends.
4. Run ASan/UBSan where supported and investigate failures rather than suppressing them.
5. Run relevant examples and scenario tests; assert expected behaviour rather than only successful process exit.
6. Run deterministic repeatability tests where the change affects simulation state, random streams, routing or scheduling.
7. Run benchmarks only when they provide useful evidence; do not fabricate or extrapolate results.
8. Update API/model/network/build documentation and the roadmap evidence in the same work stream.

If a platform, sanitizer or test cannot be run in the available environment, state exactly what was not verified and why.

## Roadmap maintenance

`ROADMAP.md` remains the authoritative progress map. Update it as implementation changes become verified:

- Preserve the existing milestone structure as a way to organise coverage and dependencies.
- Do not treat milestone labels as phases, gates, sprint boundaries or instructions to stop.
- A capability can be marked complete only when its acceptance evidence exists and is recorded.
- Split a roadmap item further only if the engineering decomposition genuinely improves clarity; do not create a ticket queue or phase plan.
- Keep the status/evidence ledger accurate after each meaningful group of changes.
- Reflect newly discovered gaps or corrected audit conclusions in the audit/matrix where warranted.
- Record the current RDTE commit and exact OTS reference commit in sprint notes or an appropriate implementation record.
- Make it obvious what was completed, what remains partial, what is blocked, and the next best unblocked work item for a future continuation.

## Definition of success for this run

**The success condition is M7 complete.** Every applicable M1–M7 acceptance criterion must have implementation and recorded validation evidence. In particular, M7 requires the core-side stable ID-based API, braking/indicator state export, lifecycle and threading contract, ABI versioning, and a real consumer adapter integration or the exact alternative evidence allowed by the roadmap. The adapter must remain a consumer; Godot must not become a dependency of the core.

Do not declare the ticket complete because one or several milestones are complete, because the code compiles, because tests pass for only the implemented subset, or because the remaining work appears to be a few edits. Continue until M7's acceptance criteria are actually met. The run may stop before that only when a hard execution limit, exhausted model quota, infrastructure failure or external interruption makes further work impossible. In that case, report the precise blocker and leave the roadmap accurately reflecting the remaining work; never relabel an incomplete result as success.

## Repository and publication rules

- This repository is the source of truth.
- Do not change Git remotes or rewrite history.
- Do not commit or push; the GitHub Actions workflow publishes accumulated changes after the agent process exits, including after a nonzero agent exit when the workflow can continue.
- Do not put the temporary OTS checkout inside this repository.
- Do not store credentials, tokens or secrets.
- Do not commit build directories, caches, temporary downloads or machine-specific outputs.
- Review the full diff before finishing and remove accidental or irrelevant files.
- Keep documentation and build instructions aligned with the actual implementation.

Begin by reading the authoritative starting-point files and verifying the current build/test baseline. Then implement continuously. Do not wait for user input or another ticket.
