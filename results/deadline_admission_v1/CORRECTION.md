# Application timestamp correction

The field called application time in this version was stamped at result collection, before actuator assignment. Application-deadline compliance and the corresponding composite endpoint in this diagnostic are superseded by deadline_admission_v3, which stamps after writing controls/release state. Do not use this version to claim verified actuator-write deadlines.

Raw logs, physical outcomes, exact state/physics replay and planner completion latency remain unchanged. The version 1 one-second joint probe had no applied jobs, so its observed slow completion/rejected actuation is unaffected. Short probes are not placement trials. This note is added without rewriting original scores or frozen source.
