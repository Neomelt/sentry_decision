# Memory

Date: 2026-04-13

## Project Overview

- ROS 2 Jazzy + C++ behavior-tree-based sentry decision package.
- Main entry: `src/sentry_decision/main.cpp`
- Main behavior tree: `behavior_tree/sentry_nav.xml`
- Key runtime chain:
  `Topics2Blackboard -> conditions/actions -> Nav2Pose / Attack / BuffModeClient / ChassisTypePublisher`

## Review Summary

This round focused on bug hunting rather than code changes.

Build and existing tests both passed, but several runtime-level logic risks were found.

## Findings

### 1. High: attack pose is computed from origin instead of robot pose

Relevant files:

- `src/sentry_decision/topics2blackboard.cpp`
- `src/sentry_decision/attack.cpp`
- `src/sentry_decision/nav2pose.cpp`

Problem:

- `Topics2Blackboard` copies `/tracker/target_position` directly into blackboard.
- `Attack` uses `target.pose.position.x/y` as if they were a vector from the robot to the target.
- `Attack` also forces the output frame to `map`.
- `Nav2Pose` overwrites any incoming `goal.header.frame_id` to `map` again.

Impact:

- If the robot is not at origin, or `/tracker/target_position` is not already in `map`, the generated attack pose can be wrong.
- Chase / attack navigation may drift to the wrong location.

### 2. Medium: region guard is bypassed when TF is unavailable

Relevant file:

- `src/sentry_decision/is_in_position.cpp`

Problem:

- When `lookupTransform("map", "base_link", ...)` fails, `IsInPosition` executes the child node directly instead of failing safe.

Impact:

- Temporary TF failure removes the position constraint entirely.
- In current trees this may allow `Nav2Pose` to continue moving even though the area check could not be verified.

### 3. Medium: BuffModeClient may cache a mode that was never actually sent

Relevant file:

- `src/sentry_decision/buff_mode_client.cpp`

Problem:

- If the `buff_mode` action server is not ready and `require_buff_mode_server=false`, the node returns `SUCCESS` and sets `applied_mode_ = requested_mode_`.
- Later, when the action server becomes available, the same mode request is skipped because `requested_mode_ == applied_mode_`.

Impact:

- The tree may believe the buff mode has already been applied even though it was never delivered to the server.

### 4. Medium: malformed goal strings exist in legacy behavior trees

Relevant files:

- `behavior_tree/25UCblue.xml`
- `behavior_tree/25UCred.xml`
- `src/sentry_decision/nav2pose.cpp`

Problem:

- Some goal strings are malformed, for example:
  `-2.10,-5.88.0,...`
  `-2.5,-5.6.0,...`
- `Nav2Pose::parsePoseString()` catches parse errors and silently substitutes `0.0`.

Impact:

- If those XML files are still used, the robot may navigate to distorted coordinates instead of failing loudly.

### 5. Low: default stdout BT logger is too noisy at 100 Hz

Relevant file:

- `src/sentry_decision/main.cpp`

Problem:

- `BT::StdCoutLogger` is always enabled.
- Default tick rate is `100.0 Hz`.

Impact:

- Console output becomes extremely noisy.
- Useful warnings can be buried.
- Runtime overhead is higher than needed during normal operation.

## Validation Performed

- `colcon build --packages-select rm_decision_cpp` passed.
- `colcon test --packages-select rm_decision_cpp` passed.
- Existing gtest coverage only checks `IsSituationCheck`.
- Main tree `behavior_tree/sentry_nav.xml` was launched successfully under a proper ROS environment.
- Without live referee inputs, the tree repeatedly stayed in the standby path, which is expected from current defaults.

## Notes From Runtime Check

- `sentry_nav.xml` loads successfully.
- Under default values, `IsGameStatus` returns `FAILURE`, so the tree keeps taking the standby branch.
- The stdout BT logger produced a very large amount of output in a short run.

## Suggested Next Steps

1. Fix attack pose generation to use the robot pose and a verified transform chain.
2. Make `IsInPosition` fail safe when TF is unavailable.
3. Change `BuffModeClient` so "server not ready" does not mark the mode as already applied.
4. Repair or retire the malformed legacy XML files.
5. Add tests for `Attack`, `BuffModeClient`, and `IsInPosition`.

## Status

- No code changes were made in this review round.
- Findings only; implementation still pending.
