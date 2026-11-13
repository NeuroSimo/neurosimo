# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## Unreleased
### Fixed
- Fixed the backend not starting after a reboot. NeuroSimo now runs as a systemd user service that starts on graphical login, instead of a system service that gave up if no one had logged in within 30 seconds of boot.

## [1.0.0] – 2026-12-05

Decider modules, preprocessor modules and protocols written for 1.0.0-rc2 need updating; see
"Breaking changes" below and the READMEs in `bundled_projects/template/`.

### Breaking changes
- Protocols now require an `execution` section with `minimum_trial_interval` (seconds between
  consecutive trials) and `repeat_failed_trials` (whether a failed trial is repeated or skipped).
- Decider configuration:
  - Removed `pulse_lockout_duration`; use `execution.minimum_trial_interval` in the protocol instead.
    Periodic processing is suppressed until the interval has elapsed since the start of the previous attempt.
  - Removed `periodic_processing_enabled` and `first_periodic_processing_at`. Periodic processing is
    always enabled; `periodic_processing_interval` is optional and defaults to 0.1 s.
  - Removed `pulse_processor` and `event_processor`. Define `process_pulse()` and `process_event()`
    methods on the decider instead, and set custom windows with `pulse_sample_window` and `event_sample_window`.
- Decider methods:
  - Replaced the `pulse_count` argument with `trial_in_stage` (zero-based trial index within the
    stage, advancing only on successful trials) in `process_periodic`, `process_pulse` and `process_event`.
  - `trigger_offset` is only accepted from `process_periodic()` (or `prepare_trial()`); returning it
    from pulse or event processing is an error.
  - Targeted pulses use `time_offset` relative to `reference_time` instead of absolute `time`.
- `subject_id` is now an integer (1–999) in decider, preprocessor and presenter constructors.
- Presenter returning `False` from a stimulus method now aborts the session.
- Renamed "timing offset" back to "timing error" in global configuration, attempt traces and exported data.
- Moved documentation from `md/` to `docs/`.

### Added
- Added protocol `task` elements and the decider `process_task(task_name)` hook for blocking work
  between stages (for example, training a classifier). Tasks can serve as `wait_until` anchors.
- Added the optional decider hook `prepare_trial(stage_name, trial_in_stage)`, called at the start of
  each inter-trial interval. Use it for slow setup (such as arming a TMS device), or return a `trigger_offset`
  to schedule the trial's pulse upfront (predetermined, open-loop timing).
- Added trial retry: `process_pulse()` can return `invalid_trial: True`, and stages can cap invalid
  trials with `max_failures`.
- Added runtime parameters: protocols can declare `runtime_parameters` that are filled in the UI
  before the session starts (remembered per subject) and passed to the decider constructor as `runtime_params`.
- Added importer for external BrainVision recordings into EEG simulator datasets.
- Added configurable playback speed for the EEG simulator.
- Added MagVenture TMS control and a mock MagVenture device, with example deciders
  (`example_magventure.py`, `example_predetermined.py`, `example_task.py`, `example_params.py`).
- Added trigger simulator for testing the pipeline without hardware.
- Added a pipeline view to the UI showing the data flow and the state of each module.
- Added a processing-time display, latency breakdown and attempt/trial information to the UI.
- Added tracking and display of failed pulses.
- Added a disk-space check before a session starts, with clearer warnings in the UI.
- Added `File → Quit` to the UI menu.
- Added the `update-neurosimo` script for updating an installation, and `run-tests.sh` for running the test suite.
- Added NumPy to the preprocessor environment and model-training libraries to the decider environment.
- Added README for the EEG simulator dataset format, a ROS topic/service inventory (`docs/topics.md`),
  and documentation for the existing `events` and `coil_target` decider return values.
- Added UI screenshot to README.md.

### Changed
- Revamped the UI layout: reorganized panels, pipeline view, dark modals, more consistent fonts,
  spacing and alignment, and the Electron app zoomed to 110%.
- Show the fixation cross as the default screen in the detached participant view, instead of leaving it
  blank outside rests and tasks.
- Session configuration is compiled in the back end and passed in the `StartSession` call; system
  configuration is set through a service. UI configuration is persisted locally.
- Notes and runtime parameters are scoped per subject in the UI.
- Periodic processing is no longer skipped under backpressure.
- Increased the decider EEG queue to 2 minutes, and set OMP/NumExpr/MKL thread counts to 1 in the decider container.
- Containers run with the host user's UID and GID.
- The Ansible playbook disables system suspend.

### Fixed
- Fixed the decider ignoring a pulse when the preprocessor marked the sample as invalid.
- Fixed off-by-one sample windows caused by floating-point imprecision, and enforced EEG sample timestamps onto the sampling grid.
- Fixed sample buffers being overwritten while still referenced.
- Fixed data races in decider and preprocessor logging.
- Fixed the decider not restarting automatically after SIGABRT.
- Fixed a missing EEG acquisition latency in the total latency.
- Fixed zero timing error being confused with a missing value.
- Fixed discrepancies between attempt traces and session export, and the bit-rotted session exporter.
- Fixed the session manager not failing when the EEG device is unavailable, and the UI falling back to the simulator in that case.
- Fixed crashes with an empty simulator dataset, with an invalid session configuration, and when a protocol fails to load.
- Fixed hot-plugged USB devices not being visible to the decider.
- Fixed project switching issues: stale data source, dataset and import information, races in project publishing, and flickering in the UI.
- Fixed the detached participant view staying open after the main window is closed.
- Fixed the pybind11/NumPy 2.x ABI mismatch.
- Fixed numerous smaller UI issues.

## [1.0.0-rc2] – 2026-04-09
### Changed
- Updated mne to 1.12.0, and TensorFlow and NumPy in the decider image.

### Fixed
- Fixed Python dependencies in the decider image.
- Fixed the presenter not having access to `/dev/dri`.
- Fixed the UI marking the presenter as stale too eagerly.

## [1.0.0-rc1] – 2026-04-08
### Added
- Added session lifecycle management with explicit initialize/start/pause/stop/finalize flow and clearer session stage reporting in the UI.
- Added explicit pause/resume support for sessions.
- Added support for complex multi-stage protocols with rest periods.
- Added recording and replay workflow: listing recordings, viewing recording metadata, replaying data, and deleting recordings from the UI.
- Added export workflow for recordings in the UI (select data types for export and progress display).
- Added project creation and project-level configuration from the UI, including subject ID/notes fields and switching the active project.
- Added global configuration from the UI (for example timing/latency limits, dropped-sample tolerance, locale, and trigger-to-pulse delay).
- Added richer decision diagnostics in `DecisionTrace` and UI (status, decision-path latency, stimulation horizon, strict horizon, timing/loopback limits).
- Added component health and heartbeat reporting plus disk-space status display in the UI.
- Added session and module fingerprints to recording metadata and UI.
- Added pulse count to decider methods.
- Added support for targeted pulses from decider.

### Changed
- Changed platform to ROS 2 Jazzy (from Iron) and Ubuntu 24.04 (from 22.04).
- Changed EEG simulator dataset format:
  - Dataset JSON now defines looping behavior and optional pulse times.
  - Event files are no longer supported by the EEG simulator.
  - Dataset CSV no longer includes a timestamp column.
- Changed decider and preprocessor configuration to express sample windows in seconds.
- Changed UI architecture and layout substantially: modularized major panels/providers, improved panel spacing/sizing, and added detached experiment-state view.
- Changed front-end packaging from a browser-hosted React UI to an Electron desktop app.
- Changed configuration model to rely more on ROS parameters and shared global configuration instead of environment variables.
- Changed terminology in several user-facing areas for consistency (for example playback -> recording, timing error -> timing offset).
- Decider API updates:
  - Pass stage name to `process_periodic`, `process_pulse`, and `process_event` methods.
  - Pass a boolean to `process_periodic` indicating whether the call is a warm-up call.
  - Defining triggers: deciders now return `trigger_offset` (float, seconds) relative to the current `reference_time`, instead of returning a `timed_trigger` key
    with an absolute time.

### Fixed
- Fixed crashes caused by Python interpreter state persisting across sessions when using complex Python libraries, by restarting Python-based pipeline nodes for each new session.
- Fixed multiple session lifecycle race conditions and edge cases (start/stop/finalization ordering, initialization failure handling, and aborted-session handling).
- Fixed reliability issues in Python pipeline logging, including dropped logs during bursts and improved log delivery at session end.
- Fixed robustness issues around pipeline node shutdown/restart between sessions, including decider/preprocessor/presenter restarts and hang recovery.
- Fixed several EEG replay and simulator streaming issues, including start/stop behavior and end-of-data handling.
- Fixed numerous UI regressions across configuration, health/status displays, overlays, modal interactions, and latency displays.

### Removed
- Removed legacy session manager/recorder/batcher/message types and outdated mTMS-era code paths that no longer match the current architecture.
- Removed outdated setup/runtime artifacts, including legacy docker-compose usage and obsolete installation/configuration traces.

## [0.2.0] – 2025-12-07

### Deprecated
- mTMS support is deprecated as of v0.2.0. Future versions will not maintain mTMS compatibility. Users requiring mTMS integration should fork from v0.2.0.

### Added
- Added pulse lockout duration to decider configuration
- Added `event_processors` and `stimulus_processors` mappings for custom event/stimulus handling.
- Added support for custom sample windows in event processors
- Added explicit `periodic_processing_enabled` flag and support for setting the first periodic processing time.
- Added example decider for sending sensory stimuli to the presenter.

### Fixed
- Fixed loss of log messages with bursts of print statements in Python pipeline modules
- Corrected handling of look-ahead windows in EEG buffers for preprocessor and decider.
- Processing events in decider no longer reset the periodic processing interval.
- Fixed crashing in preprocessor, decider, and presenter when the project directory is deleted.

### Changed
- Decider API updates:
  - Standardized and renamed several configuration parameters (`events` → `predefined_events`, `sensory_stimuli` → `predefined_sensory_stimuli`, etc.).
  - Dropped `process_on_trigger` parameter from configuration
  - Introduced mandatory `process_eeg_trigger` method for handling triggers from the EEG device.
  - Renamed `process` to `process_periodic`.
  - Parameter naming and ordering updated in decider methods.

- Preprocessor API updates:
  - Parameter naming and ordering updated in preprocessor methods.

- Periodic processing:
  - Interval is now specified in seconds (`periodic_processing_interval`), not samples.
  - Scheduling is now independent of EEG buffer size.
  - Processing precedence documented: events and EEG triggers take priority over periodic processing.

- Behavior changes:
  - Sessions now automatically stop when the EEG simulator reaches the dataset end (unless loop mode is enabled).
  - Updated parameters in examples (e.g., 0.1s interval in phastimate example, event timings adjusted).

## [0.1.0] - 2025-10-27

### Added
- Initial release of NeuroSimo

[Unreleased]: https://github.com/neurosimo/neurosimo/compare/v1.0.0...HEAD
[1.0.0]: https://github.com/neurosimo/neurosimo/releases/tag/v1.0.0
[1.0.0-rc2]: https://github.com/neurosimo/neurosimo/releases/tag/v1.0.0-rc2
[1.0.0-rc1]: https://github.com/neurosimo/neurosimo/releases/tag/v1.0.0-rc1
[0.2.0]: https://github.com/neurosimo/neurosimo/releases/tag/v0.2.0
[0.1.0]: https://github.com/neurosimo/neurosimo/releases/tag/v0.1.0
