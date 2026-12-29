# Client guide

## Configure and connect

See the [README](https://github.com/distributedmachines/gatekeeper-client/blob/main/README.md) for adding the client to a CMake project. Link
`Gatekeeper::robot_client`. The [package test](https://github.com/distributedmachines/gatekeeper-client/tree/main/tests/consumer) shows a complete
example. The public headers document ownership, units, clock domains, and failure
behavior.

The package also installs `Gatekeeper::openpi_payload` with
`gatekeeper/openpi_payload/`, `Gatekeeper::client_headers`, and
`gatekeeper/robot_protocol/ingress.h` for the Gatekeeper server. They aren't part of
the supported SDK and can change without notice. Don't use them in robot applications.

Python programs can use the [Python bindings](https://github.com/distributedmachines/gatekeeper-client/blob/main/python/README.md), which wrap
both clients. The contracts and behavior below apply to them too.

The SDK has two clients. Include `gatekeeper/robot_client/client.h` for either.

- `InferenceClient` sends observations and returns answers. The application
  owns playback; see [Inference client](#inference-client).
- `PlaybackClient` also owns playback. It installs each answer into a
  per-stream action queue, and the application, or its control loop, pulls one
  row per tick; see [Playback client](#playback-client).

Neither client is built on the other. Both run the same private client core,
so they share the session, clock, contract and acknowledgement handling. Both
take a `ConnectionConfig`; a `PlaybackClientConfig` holds it in `connection`. Set its
URL, authorization, robot ID, clock policy, stream contracts and `action_decoder`.
The decoder is application-owned. It receives one decoded OpenPI action value
and that stream's `ModelContract`, then returns numeric action rows. For guided
replies the SDK parses and correlates RTC metadata
and calls the decoder separately for the playback actions and model-space actions.
On each call the SDK sets `action_dim` to the width of the current matrix.
For guided model-space rows this is `model_action_dim` when supplied.
The decoder runs outside playback locks. Its row count and width, finite values,
and any guided model-space rows are checked before installation. A decoder error
fails the outcome worker and no successful installation ACK is sent.

Call `connect()` once. It returns the session identity after the welcome and clock
handshake. The SDK derives the roster, probe count and expected playback contract
from the configuration.

Each stream's `playback` contract repeats the server's configuration exactly. The
stream's optional `client_contract` holds the application's own limits, each
optional, positive and at most one hour (`max_client_contract_limit_ns`):

- `max_action_age_ns` is the freshness contract: the oldest an action may be
  when the robot plays it, from its observation's capture to the pull.
- `max_observation_to_install_ns` is the timing contract: the longest round trip
  from an observation's capture to its actions being installed on the robot.

Either may be stricter or looser than the server's default for the stream's group,
which fills any limit the stream leaves out. The welcome echoes the effective
contract. To change the limits for one request, pass a `ClientContract` to `send()`
or `infer()`; it overrides the stream's limits one by one.

The server drops an observation once it is older than the stricter of its
effective limits, so it never spends inference on a source that cannot meet its
contract.

## Publish observations

Publish observations with their original camera capture time. Pass structured
fields and the capture time to `send()`, or prepare immutable fields with
`PreparedObservation::from_fields` or `from_openpi` first. By default
each stream has one unsent-observation slot: a newer observation replaces an unsent
one, and `StreamCounters::replaced` in `snapshot()` counts it.

To send every observation in order, set `ConnectionConfig::unsent_observation_capacity`
to the number each stream may hold unsent. When a stream is full, `send()` throws
`UnsentQueueFull` and sends nothing. The client stays usable, and the same observation
can be sent again. Use this for measurements that must not skip observations. For live control,
the default avoids spending inference on old observations.

`PlaybackClient::publish_feedback()` sends playback state between observations.

Robot sessions require explicit `model_payload:openpi.v1` in both handshake
messages. Legacy and direction-specific payload formats are rejected. The
structured observation API encodes OpenPI fields. `PreparedObservation` retains
pre-encoded fields. Supply a bare observation map/document, original capture time
and optional sampling parameters. Gatekeeper adds its own request
and guided RTC fields. A format mismatch is rejected before attachment. Owned
immutable model buffers remain valid through enqueue, supersession and asynchronous
transmission.

## Inference client

`InferenceClient` does not own playback. Guided RTC streams need playback-side
state, so it rejects them; use `PlaybackClient` for those.

- `send(stream, observation)` sends one observation and returns at once with its
  sequence number.
- `receive(stream, timeout)` takes the stream's newest unread answer, or returns
  nothing when the timeout passes.
- `infer(stream, observation, timeout)` does both: it sends, then waits for the
  answer to that observation or a newer one. It skips a late answer to an earlier
  call.

`send()` and `infer()` accept a `ClientContract` that overrides the stream's limits
for that observation.

Capture times must strictly increase on each stream. `send()` and `infer()` throw
`std::invalid_argument` otherwise, without sending anything. After a timeout, capture a
new observation instead of sending the old one again.

The client keeps no list of outstanding requests. Each `InferenceAnswer` names the
observation it answers and carries its capture time and the limits that applied, so
the SDK judges it when it arrives:

- `completed`: the actions arrived within the limits.
- `rejected`: the actions arrived but broke the timing or freshness limit. The
  actions are attached and `reason` names the limit.
- `failed`: reserved for a request the server ends without actions. The server does
  not send one today: an inference failure faults the stream until the robot
  reconnects.

Each stream holds one unread answer, and an answer to a newer observation replaces
it. Give each stream one reader at a time.

The server may drop an observation without telling the robot, for example when it is
past its limits, a newer one replaced it or the server's queue is full. The client then receives nothing for it,
so always wait with a timeout. `snapshot()` counts observations sent and answers
received per stream. `last_answer_ns` is when the last answer arrived; use it to
notice a server that has gone quiet.

The client acknowledges every answer as soon as it arrives. It reports that no
actions are queued, so the server treats each stream as ready for a new chunk.

## Playback client

`PlaybackClient` installs every completed answer into one `AlignedActionQueue` per
stream. Answers are decoded, installed and acknowledged by an SDK thread, so
actuation does not have to drive the transport.

Consume each tick exactly once with `pull_action(stream, tick)` or `skip_tick()`.
The SDK samples its clock under the lock that serializes installation. An
available pull contains a numeric row, source identity and queue depth.

Playback applies each chunk's effective limits, echoed in its outcome.
[Timing and freshness limits](https://github.com/distributedmachines/gatekeeper-client/blob/main/docs/CONTRACTS.md) follows both limits
through the server, installation and pulls. The two limits ask different questions:

- Timing: did the answer arrive in time? It is checked once, at installation. It
  does not limit how old the actions already playing may get.
- Freshness: is this action still young enough to play? It is checked at
  installation and again at every pull, because an installed chunk keeps ageing.

To bound the age of what the robot plays, declare a freshness limit. A chunk
that arrives more than `max_observation_to_install_ns` after its capture is
rejected with `timing_contract_exceeded` and is not installed. A chunk whose
source will be older than `max_action_age_ns` before any of its rows can play is
rejected with `freshness_contract_exceeded`.

A rejected chunk never replaces the one already playing. If the rejected
request declared a tighter freshness limit, that limit applies to the playing
chunk from then on, so older rows do not keep playing under a looser limit. A
looser freshness limit does not relax the playing chunk, and a timing limit never
affects it.

Freshness age runs in the robot clock from capture to the pull. When a pull finds
the active chunk's source older than `max_action_age_ns`, it discards the chunk's remaining rows and returns no row.
`elapsed_actions` counts every row a pull or skip discards, stale rows included,
and `stale_actions` says how many were freshness drops. Coverage sent to the
server already leaves out rows that will be stale by their tick.

Every tick without a row names why in `ControlPull::miss`:

- `awaiting_first_chunk`: nothing has been installed on the stream yet.
- `queue_empty`: the installed rows ran out before a replacement arrived.
- `freshness_contract`: the active chunk's source grew older than
  `max_action_age_ns`, or the replacement was too old to play and was rejected.
  `miss_detail` is `freshness_contract_exceeded` for a rejection. Later misses
  keep this reason until a chunk installs.
- `timing_contract`: the replacement arrived after
  `max_observation_to_install_ns` and was rejected.
- `chunk_rejected`: the replacement was rejected for another reason, given in
  `miss_detail`.
- `late_tick`: `run()` reached the tick after the next tick's deadline, or after
  `end_ns`.
- `skipped`: the application called `skip_tick()`.

`snapshot()` holds per-stream `pulls` counts by reason, `contracts` drop totals
(`stale_chunks`, `stale_actions`, `late_chunks`), and `streams` counts of
observations sent and answers received. To log each miss, set `PlaybackClientConfig::on_pull`; it runs after every consumed tick,
outside SDK locks.

`run(loop)` drives a whole session from the calling thread until `loop.end_ns`.
For each `ObservationSchedule` it calls `prepare` `prepare_lead_ns` ahead of each
publication time and publishes the result on time. It consumes every stream's
ticks in their windows, skips a tick as `late_tick` when its window has passed,
passes each tick to `loop.actuate` and sleeps between events. `keep_running`
cancels the loop.

If the loop falls behind, for example because `actuate` stalled, it skips the
observation slots it missed and prepares only the latest one already due. An
observation prepared before the stall is still sent. `prepare` sees the gap as a
jump in `index`. A later `run()` with the same schedule carries on from the
current slot and does not repeat one. `ControlLoopReport::missed_observations`
counts the slots each run missed, including any that found the unsent queue full. At `end_ns` the loop skips every tick that was
due earlier but not reached, so each one is still reported and counted. Cancelling
leaves those ticks unconsumed.

If the client fails, for example because the connection drops, the robot can finish
the actions it already has:

- `send()` throws at once, because no new actions can arrive.
- `pull_action()` and `skip_tick()` keep working while the stream has rows left to
  play, then throw. `snapshot().failure` names the failure in the meantime.
- `run()` stops preparing and sending observations, plays every stream's remaining
  rows until `end_ns`, then throws.

The freshness limit still applies, so set `max_action_age_ns` to bound how long a
disconnected robot keeps moving. Without it, every remaining row is played.

Close with a timeout; a false result is retryable. For host-local timestamps, use
`gatekeeper::host_monotonic_ns()`. Use installed CMake targets rather than
duplicating the SDK's static dependency link order.
