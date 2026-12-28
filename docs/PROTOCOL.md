# Wire protocol

The robot and server exchange MessagePack messages over a WebSocket. This page
describes the handshake, the limits on each message, and what each side must reject.
The client handles all of it; read this only if you work on the protocol itself.

## Handshake and codec

The base robot message protocol is version 2. Reject other envelope or handshake
versions at the protocol boundary. Version 2 removed `max_observation_age_ns`
from playback contracts; a hello that still carries it is rejected. Both handshake messages require
`model_payload:openpi.v1`. Structured and prepared observation APIs use the same
wire contract. The application decodes model action values into numeric rows,
while the SDK validates the negotiated dimensions and owns aligned playback,
guided RTC metadata, coverage and installation ACKs.
Guided playback may declare a positive `model_action_dim` independently of
the executable action width. Omitting it uses `action_dim`. The server
defines how model outputs map to executable actions.
The hello exchange negotiates robot tick origins. Registration fixes playback and
model semantics, not timestamps in the robot clock.

Freshness and timing limits travel as a `client_contract` object holding at
least one of `max_action_age_ns` (freshness) and `max_observation_to_install_ns`
(timing), each a positive integer of at most 3,600,000,000,000 (one hour).
Omission means nothing is declared. Empty, null, negative, overflowing,
over-limit or unknown members are rejected with typed codec reasons whose detail
names the object and field. The one-hour maximum keeps an observation's capture
time plus its limit representable. It appears in three places:

- A hello's `playback_contracts` entry declares the stream's limits. They may be
  stricter or looser than the server's default for the group. The welcome
  echoes the effective contract: the declared limits, with the default
  filling any left out. The SDK checks that every declared limit is echoed.
- An `observation` may carry one to override the stream's contract for that
  request only, limit by limit.
- A `completed` outcome echoes the request's effective contract so playback
  applies the same limits the server did. Other outcomes never carry one.

The server stops considering an observation at its capture time plus the stricter
of its effective limits. The SDK rejects a chunk installed after capture plus the
timing limit (`timing_contract_exceeded`), or one whose source will be past the
freshness limit before any of its rows can play (`freshness_contract_exceeded`).
A rejected newer request's freshness limit also applies to the chunk already
playing, if it is tighter. The SDK drops rows older than the freshness limit when
they would play.

Prescan MessagePack byte, node and depth budgets before constructing nested
values. Enforce canonical forms, bounded model bytes and typed rejection
categories. Generic values preserve full uint64, ndarray dtype, shape and scalar
markers, float bits including negative zero, and omitted/null/empty distinctions.
Narrow to signed int64 only where a field requires it, with range checks. Cover
accepted schemas and directed field, nested value, budget and numeric boundary
cases alongside malformed-byte tests.

A packed OpenPI observation can contain up to 4,000,000 array elements in
total, enough for four raw 480×640 RGB images and state. The per-array limit
remains 2,000,000 elements. The packed observation must fit in 8 MiB and
the entire robot frame in 16 MiB.
