# Specification Quality Checklist: 046 M2 Tracking — Tuned Airframe, Camera-Updated M2 Dust-Off & Layered Vision Realism

**Purpose**: Validate specification completeness and quality before proceeding to `/speckit-clarify` and `/speckit-plan`
**Created**: 2026-12-06
**Feature**: [spec.md](../spec.md)

## Content Quality

- [x] Focused on user value and engineering/flight outcomes (domain terms used where binding to AutoC architecture/constitution)
- [x] All mandatory sections completed (User Scenarios & Testing, Edge Cases, Functional Requirements, Key Entities, Success Criteria, Assumptions)
- [x] Execution order across hardware track and simulation track clearly stated

## Requirement Completeness

- [x] No `[NEEDS CLARIFICATION]` markers remain *(3 high-impact markers intentionally open for `/speckit-clarify`: FR-009 Layout v5 timing, FR-011 primary lens for Phase 3 bake, FR-017 virtual-target Xiao flight harness in `046` vs `047`)*
- [x] Requirements are testable and unambiguous (outside the 3 explicit clarification markers)
- [x] Success criteria are measurable (SC-001–SC-006)
- [x] All acceptance scenarios are defined across US1–US6
- [x] Edge cases are identified (missing `TrackerSignalMode`, stale `TrackerSourceRun`, single/shared beacon gating, identity stability, extreme angular rates, 59 Hz blackbox)
- [x] Scope is clearly bounded (two-aircraft live-beacon flight explicitly post-`046`; shadow IMU stays deferred)
- [x] Dependencies and assumptions identified

## Feature Readiness

- [x] All functional requirements map cleanly to User Stories and Success Criteria
- [x] User scenarios cover both hardware (Article 1 tuned-ACRO + optional Article 2) and M2 simulation/training tracks (`PERFECT` → layered `REALISTIC`)
- [x] Constitution principles I–X and Mars Climate Orbiter verification rule respected

## Notes

- **Ready for `/speckit-clarify`**: 3 `[NEEDS CLARIFICATION]` markers (within the 3-marker limit) await operator choice before `/speckit-plan`.
- Candidate scope/gap checks to review with the user before clarifying:
  1. **M2 eval suite script & metrics parity (`scripts/eval_suite.sh`):** Confirm whether `eval_suite.sh` needs an explicit tracker mode (`autoc-eval-tracker.ini` tiers) or a dedicated `eval_suite_tracker.sh`.
  2. **In-flight camera simulation / real-flight M1 trajectories:** Decide whether `046` should include importing real Article 1 flight logs (or smoother M1 trajectories) as synthetic target paths, or stick to `045-t3` sim trajectories for `046` training.
  3. **Hardware `042` receiver work inside `046`:** Now that `042-camera-receiver` is merged, confirm whether `046` touches `firmware/beacon-receiver/` at all (e.g. only reading/referencing its measurements) or leaves receiver firmware updates on a separate hardware workstream.
