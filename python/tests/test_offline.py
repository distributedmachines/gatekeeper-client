"""Checks that need no server: conversions, validation, errors and closing."""

import gc
import threading
import time
import weakref

import gatekeeper_client as gk
import numpy as np
import pytest


def stream(**changes):
    options = dict(
        model_id="model",
        action_horizon=4,
        action_dim=3,
        actuation_rate_hz=10.0,
        tick_origin_ns=1_000,
    )
    return gk.StreamContract("arm", **{**options, **changes})


def client(kind=gk.InferenceClient, **changes):
    options = dict(
        url="ws://127.0.0.1:1/",
        authorization="Bearer token",
        robot_id="robot",
        streams=[stream()],
        decoder=gk.DenseDecoder(),
    )
    return kind(**{**options, **changes})


def observe(value, name="field"):
    return gk.PreparedObservation({name: value}, capture_ns=1)


@pytest.mark.parametrize(
    "value",
    [
        np.zeros((2, 3), np.uint8),
        np.zeros((2, 3), np.float32),
        np.zeros((4, 4), np.float32)[::2, ::-1],
        np.asfortranarray(np.zeros((2, 3), np.float32)),
        np.float32(1.5),
        np.int64(3),
        np.bool_(True),
        {"nested": [1, -1, 2**64 - 1, 1.5, True, None, "text", (1, 2)]},
    ],
)
def test_supported_observation_values(value):
    assert observe(value).capture_ns == 1


@pytest.mark.parametrize("dtype", [np.float64, np.int32, np.float16, np.bool_, ">f4"])
def test_other_dtypes_name_the_field(dtype):
    with pytest.raises(TypeError, match=r'observation\["video"\]\["left"\] has dtype'):
        observe({"left": np.zeros(3, dtype)}, name="video")


def test_unsupported_values_are_refused():
    with pytest.raises(TypeError, match=r'observation\["field"\]\[1\] has unsupported type'):
        observe([1, object()])
    # The server refuses bytes without telling the robot.
    with pytest.raises(TypeError, match=r'observation\["field"\] has unsupported type .*bytes'):
        observe(b"bytes")
    with pytest.raises(TypeError, match="key that is not a string"):
        observe({1: 2})
    with pytest.raises(ValueError, match="64 bits"):
        observe(2**64)
    with pytest.raises(ValueError):
        observe(np.array([np.nan], np.float32))
    with pytest.raises(ValueError, match="nonnegative"):
        gk.PreparedObservation({"field": 1}, capture_ns=-1)
    endless = []
    endless.append(endless)
    with pytest.raises(ValueError, match="nested too deeply"):
        observe(endless)


def test_oversized_and_unencodable_values_raise_value_error():
    assert observe(np.zeros(2_000_000, np.uint8)).capture_ns == 1
    image = np.zeros((720, 1280, 3), np.uint8)
    with pytest.raises(ValueError, match=r'\["left"\] has 2764800 elements; the limit is 2000000'):
        observe({"left": image})
    with pytest.raises(ValueError, match="size_limit"):
        observe("x" * 70_000)
    with pytest.raises(ValueError, match=r'observation\["field"\]\[0\] cannot be encoded'):
        observe(["\ud800"])
    with pytest.raises(ValueError, match=r'a key of observation\["field"\] cannot be encoded'):
        observe({"\ud800": 1})


def test_from_openpi_refuses_bad_documents():
    with pytest.raises(ValueError):
        gk.PreparedObservation.from_openpi(b"not a document", capture_ns=1)


def test_dense_decoder():
    reply = np.arange(12, dtype=np.float32).reshape(4, 3)
    actions = gk.DenseDecoder().decode(reply, action_horizon=4, action_dim=3)
    assert actions.dtype == np.float64
    np.testing.assert_array_equal(actions, reply)
    # Element order must follow the array's shape, not its memory layout.
    np.testing.assert_array_equal(gk.DenseDecoder().decode(np.asfortranarray(reply), 4, 3), reply)
    np.testing.assert_array_equal(gk.DenseDecoder().decode(reply[::-1], 4, 3), reply[::-1])
    for wrong in (reply.T, reply.astype(np.uint8), reply[None], {"actions": reply}):
        with pytest.raises(ValueError, match="expected shape"):
            gk.DenseDecoder().decode(wrong, 4, 3)


def test_named_arrays_decoder_joins_in_the_given_order():
    arm = np.arange(8, dtype=np.float32).reshape(1, 4, 2)
    gripper = np.full((1, 4, 1), 9, np.float32)
    decoder = gk.NamedArraysDecoder([("gripper", 1), ("arm", 2)])
    actions = decoder.decode({"arm": arm, "gripper": gripper}, 4, 3)
    np.testing.assert_array_equal(actions, np.concatenate([gripper[0], arm[0]], axis=1))
    for wrong in ({"arm": arm}, {"arm": arm, "other": gripper}, {"arm": arm, "gripper": arm}):
        with pytest.raises(ValueError):
            decoder.decode(wrong, 4, 3)
    with pytest.raises(ValueError, match="add up"):
        decoder.decode({"arm": arm, "gripper": gripper}, 4, 4)
    for bad in ([], [("arm", 0)], [("arm", 1), ("arm", 1)]):
        with pytest.raises(ValueError):
            gk.NamedArraysDecoder(bad)


def test_contracts():
    limits = gk.ClientContract(max_action_age_ns=5)
    contract = stream(contract=limits)
    assert contract.contract == limits != gk.ClientContract()
    assert (contract.stream_id, contract.action_horizon, contract.action_dim) == ("arm", 4, 3)
    assert contract.tick_time_ns(2) == 200_001_000
    assert contract.first_tick_after(200_001_000) == 3
    with pytest.raises(ValueError, match="max_action_age_ns"):
        gk.ClientContract(max_action_age_ns=0)
    with pytest.raises(ValueError):
        stream(action_dim=0)
    with pytest.raises(ValueError):
        gk.ClockPolicy(probe_count=0)


@pytest.mark.parametrize("kind", [gk.InferenceClient, gk.PlaybackClient])
def test_client_options_and_close(kind):
    for bad in (dict(streams=[]), dict(robot_id=""), dict(connect_timeout=0.0)):
        with pytest.raises(ValueError):
            client(kind, **bad)
    # A Python decoder would have to run on a client thread.
    with pytest.raises(TypeError):
        client(kind, decoder=lambda reply, model: reply)
    unused = client(kind)
    assert unused.contracts() == []
    assert unused.close()
    with pytest.raises(RuntimeError):
        client(kind).connect()
    with pytest.raises(RuntimeError):
        with client(kind):
            pytest.fail("the body must not run without a connection")


def test_bad_calls():
    offline = client()
    with pytest.raises(IndexError):
        offline.receive("unknown", timeout=0)
    with pytest.raises(RuntimeError):
        offline.send("arm", observe(1))
    for timeout in (-1, float("nan")):
        with pytest.raises(ValueError, match="timeout"):
            offline.receive("arm", timeout)
    assert issubclass(gk.UnsentQueueFull, RuntimeError)
    offline.close()
    started = time.monotonic()
    assert offline.receive("arm", timeout=10) is None
    assert time.monotonic() - started < 1


def test_run_refuses_a_missing_schedule():
    with pytest.raises(TypeError, match="ObservationSchedule"):
        client(gk.PlaybackClient).run(1, [None])


def test_schedules_do_not_leak_their_owner():
    class Robot:
        def __init__(self):
            self.schedule = gk.ObservationSchedule("arm", 0, 1, self.prepare)

        def prepare(self, index, publish_ns):
            return None

    robot = weakref.ref(Robot())
    gc.collect()
    assert robot() is None
    with pytest.raises(TypeError):
        gk.ObservationSchedule("arm", 0, 1, None)


def test_waiting_lets_other_threads_run():
    ticks = []
    done = threading.Event()

    def work():
        while not done.wait(0.005):
            ticks.append(time.monotonic_ns())

    worker = threading.Thread(target=work)
    worker.start()
    assert client().receive("arm", timeout=0.5) is None
    done.set()
    worker.join()
    assert len(ticks) > 10
