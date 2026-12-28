"""Python bindings for the Gatekeeper robot client.

``InferenceClient`` sends an observation and returns an action chunk.
``PlaybackClient`` also queues the actions and hands out one row per tick.

Every timestamp is in nanoseconds on the robot's monotonic clock, which is
``time.monotonic_ns()``. Timeouts are in seconds.
"""

from ._native import (
    ActionPullStatus,
    AnswerStatus,
    ClientContract,
    ClockPolicy,
    ContractCounters,
    ControlLoopReport,
    ControlPull,
    DenseDecoder,
    InferenceAnswer,
    InferenceClient,
    InferenceClientSnapshot,
    NamedArraysDecoder,
    ObservationSchedule,
    PlaybackClient,
    PlaybackClientSnapshot,
    PreparedObservation,
    PullCounters,
    PullMiss,
    SessionIdentity,
    StreamContract,
    StreamCounters,
    UnsentQueueFull,
)

__all__ = [
    "ActionPullStatus",
    "AnswerStatus",
    "ClientContract",
    "ClockPolicy",
    "ContractCounters",
    "ControlLoopReport",
    "ControlPull",
    "DenseDecoder",
    "InferenceAnswer",
    "InferenceClient",
    "InferenceClientSnapshot",
    "NamedArraysDecoder",
    "ObservationSchedule",
    "PlaybackClient",
    "PlaybackClientSnapshot",
    "PreparedObservation",
    "PullCounters",
    "PullMiss",
    "SessionIdentity",
    "StreamContract",
    "StreamCounters",
    "UnsentQueueFull",
]
