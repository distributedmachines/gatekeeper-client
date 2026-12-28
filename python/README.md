# Gatekeeper robot client for Python

Python bindings for the [C++ robot client](../README.md). Observations go in as
dicts of numpy arrays and actions come out as numpy arrays. Networking, action
decoding, installation and acknowledgements stay on C++ threads.

## Install

There are no prebuilt wheels yet, so pip compiles the client on your machine. You
need Python 3.10+, CMake 3.24+, a C++20 compiler and network access for the
pinned dependencies. From this folder:

```sh
pip install .
```

## Get actions for an observation

```python
import time

import gatekeeper_client as gk
import numpy as np

# Everything but the limits must repeat the server's configuration.
arm = gk.StreamContract(
    "arm",
    model_id="pi0.5",
    action_horizon=50,
    action_dim=32,
    actuation_rate_hz=30.0,
    tick_origin_ns=time.monotonic_ns(),
    contract=gk.ClientContract(max_action_age_ns=2_000_000_000),
)

with gk.InferenceClient(
    url="ws://127.0.0.1:9000/",
    authorization=f"Bearer {token}",
    robot_id="robot",
    streams=[arm],
    decoder=gk.DenseDecoder(),
) as client:
    observation = gk.PreparedObservation(
        {"state": np.zeros(32, np.float32), "prompt": "pick up the cup"},
        capture_ns=time.monotonic_ns(),
    )
    answer = client.infer("arm", observation, timeout=1.0)
    if answer is not None and answer.status is gk.AnswerStatus.completed:
        print(answer.actions.shape)  # (50, 32), float64
```

- **Field names, dtypes and shapes** come from the server's
  `backend.observation` configuration.
- **Arrays** must be `numpy.uint8` or `numpy.float32`, the two types the protocol
  carries. Others raise `TypeError` rather than being converted silently. One array
  holds at most 2,000,000 elements, so a 720x1280x3 image is too large: resize it first.
- **Other values** can be dicts, lists, strings, numbers and `None`, but not `bytes`,
  which the server refuses.
- **Decoders** match the server's `backend.reply` layout: `DenseDecoder()`, or
  `NamedArraysDecoder([("eef_9d", 9), ("gripper_position", 1)])`.
- **Times** are `time.monotonic_ns()` nanoseconds. Pass the time the sensors were
  read as `capture_ns`. Timeouts are in seconds.
- **Errors**: `ValueError` or `TypeError` for bad arguments, including an observation
  that is too large, `IndexError` for an unknown stream, `RuntimeError` for connection
  failures, and `UnsentQueueFull` when `unsent_observation_capacity` is reached.

## Choose how to play actions

| Use | When |
| --- | --- |
| `InferenceClient` | You want the whole action chunk and play it yourself. |
| `PlaybackClient.pull_action()` | You have a control loop and need one action per tick. |
| `PlaybackClient.run()` | You want the client to run the control loop. |

`PlaybackClient` queues each chunk as it arrives. With your own loop, ask for each
tick once it is due:

```python
client.send("arm", observation)
tick = arm.first_tick_after(time.monotonic_ns())
while running:
    time.sleep(max(0, arm.tick_time_ns(tick) - time.monotonic_ns()) / 1e9)
    pull = client.pull_action("arm", tick)
    if pull.action is not None:
        robot.move(pull.action)
    tick += 1
```

`run()` does the timing and calls your functions:

```python
def prepare(index, publish_ns):
    return gk.PreparedObservation(read_sensors(), capture_ns=time.monotonic_ns())

def actuate(pull):
    if pull.action is not None:
        robot.move(pull.action)
    else:
        print("no action:", pull.miss.name)

start = time.monotonic_ns()
client.run(
    end_ns=start + 60_000_000_000,
    observations=[gk.ObservationSchedule("arm", start, 500_000_000, prepare)],
    actuate=actuate,
)
```

The Python methods behave like the C++ ones. The
[C++ headers](../include/gatekeeper/robot_client/playback_client.h) document contracts,
misses and disconnects in full.

## Timing and safety

Python runs one thread at a time, under a lock called the GIL. The client releases
it whenever it waits, so your other threads keep running. Receiving, installing and
acknowledging actions never needs the GIL, so busy Python code does not delay them.
Your own functions do need it:

- `prepare`, `actuate` and `keep_running` run one at a time on the thread that
  called `run()`. A slow one delays the rest, and ticks missed by a full period are
  skipped as `late_tick`. Keep them short and do slow work, such as reading a
  camera, on another thread. On the main thread, `run()` also takes the GIL briefly to
  check for Ctrl-C.
- A library that holds the GIL for a long time delays `actuate`, so **an action can
  reach the motors late**. Use the C++ client if you need guaranteed timing.
- **An exception in `actuate` stops the loop**, and nothing more is sent to the
  motors. Your robot's controller needs a safe response to silence, such as holding
  position.
- **After a disconnect, the queued actions still play.** Set `max_action_age_ns` to
  bound how old an action may be.

Custom Python decoders and clocks are not supported, because the client would have to
run them on its own threads.

## Test

```sh
pip install ".[test]"
pytest
```

These tests need no server.
