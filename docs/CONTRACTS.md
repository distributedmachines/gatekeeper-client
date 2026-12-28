# Timing and freshness limits

A robot can declare two limits on how old its data may get. This page describes
where each limit is checked: in the server before inference, in the SDK when an
answer arrives, and in the SDK at every actuation tick.

| Limit | Question it answers | Measured from | Measured to |
| --- | --- | --- | --- |
| Timing, `max_observation_to_install_ns` | Did the answer arrive in time? | observation capture | installation of the chunk |
| Freshness, `max_action_age_ns` | Is this action still young enough to play? | observation capture | the tick that plays the row |

Both are optional. A declared limit is a positive number of nanoseconds, at most
one hour (`max_client_contract_limit_ns`). Each field comes from the first place
that declares it: the request, then the stream contract in the hello, then the
server's default for the group. The completed outcome echoes the limits that
applied, and playback enforces those. A limit is broken only when the age is
greater than it; an age equal to the limit passes.

## Tick times are known in advance

Ticks follow a fixed schedule: tick `k` is due at `tick_origin_ns` plus `k`
periods of `actuation_rate_hz`. A chunk's first row belongs to the first tick
after its observation's capture, and each later row to the next tick. The
schedule never shifts to fit a late chunk; rows whose ticks have passed are
dropped.

When a chunk arrives, the SDK therefore already knows when each row is due and
how old it will be then. It uses this in two ways:

- It rejects a chunk that has no row it could play in time.
- It leaves rows that will be stale by their tick out of the coverage it reports
  to the server.

The pull still checks freshness, because two things can change after
installation. A pull may run later than its tick was due, and a newer request may
tighten the limit.

## Where each limit is checked

| Step | Timing | Freshness | Result |
| --- | --- | --- | --- |
| Server, before inference | Yes, as part of the stricter limit | Yes, as part of the stricter limit | The observation expires at capture plus the stricter of the two limits. |
| SDK installation | Yes | Yes | The chunk is installed or rejected as a whole. |
| SDK pull | No | Yes | The row plays, or the rest of the chunk is discarded. |

### Server

The server drops a waiting observation once its capture plus the stricter limit has
passed, because no answer could still meet both limits. The limits are not checked
again after inference starts. An answer that finishes late is still sent, and the SDK
decides what to do with it.

### Installation

The SDK checks an arriving chunk in this order and reports the first reason that
applies. The installation acknowledgement carries it to the server.

1. `older_observation`: the chunk's observation is not newer than the one playing.
2. `timing_contract_exceeded`: capture to now is longer than the timing limit.
3. `freshness_contract_exceeded`: the observation is past the freshness limit
   now, or will be by the first tick the chunk could play.
4. `all_action_ticks_elapsed`: every row's tick has already passed.

A chunk with some fresh rows and some that will go stale is installed. The fresh
rows play and the rest never do.

A rejected chunk never replaces the one playing. Its freshness limit can still
affect that chunk. The playing chunk comes from an older observation, so if a
rejected newer request declared a tighter freshness limit, that limit applies to
the playing chunk too. Otherwise the robot would refuse one chunk as too old and
keep playing an older one. A looser limit does not relax the playing chunk, and a
timing limit never affects it.

The tighter limit takes effect when the answer arrives, not when the request is
sent. If no answer arrives, the playing chunk keeps its own limit.

### Pull

`PlaybackClient` consumes one tick at a time. If the playing chunk's observation is
older than its freshness limit, the pull discards the chunk's remaining rows and
returns no row. A tick reached at or after the next tick's deadline is skipped
without playing. The timing limit is not checked, because it was settled at
installation.

`ControlPull::miss` names the reason a tick had no row. `freshness_contract` and
`timing_contract` are the two that come from these limits. See
[Playback client](SDK.md#playback-client) for the full list.

## Late answers and missing answers

The SDK keeps no record of outstanding requests. It judges an answer from the
capture time and limits the answer carries, so an answer that arrives late is simply
rejected as past its limit.

The server drops an observation that passes its limits, and does not tell the robot.
The SDK then receives nothing. `snapshot().streams` counts observations sent and
answers received on each stream, and `last_answer_ns` is when the last one arrived:

| What the counters show | What it means |
| --- | --- |
| Many `rejected` answers | The server is answering, but too slowly for the limits. |
| `sent` growing much faster than the answers | The server is dropping observations: they expired, a newer one replaced them, or its queue was full. `sent` also includes the observations in `replaced`, which the client replaced before sending. Some of this is normal when a robot sends faster than the server infers. |
| `last_answer_ns` far in the past | The server has gone quiet on this stream. |

## InferenceClient

`InferenceClient` has no queue, so the application plays the rows and must apply
the freshness limit at each tick itself. The SDK checks both limits once, when the
answer arrives, and only against the age at that moment.

See [Inference client](SDK.md#inference-client) for the answer statuses.
