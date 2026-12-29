# Gatekeeper robot client

The client a robot uses to talk to a Gatekeeper server, for C++ and
[Python](python/README.md). You send camera images and robot state, and the server
sends back actions from a robot policy model.

There are two clients:

- **`InferenceClient`** sends an observation and gives you the actions. You play them.
- **`PlaybackClient`** also queues the actions and gives you one per control tick. It can
  run the whole control loop.

You need a running Gatekeeper server to get actions. The server isn't part of this
repository.

## Add it to a CMake project

You need CMake 3.24+, a C++20 compiler and network access for the pinned dependencies.

```cmake
include(FetchContent)
FetchContent_Declare(gatekeeper_client
  GIT_REPOSITORY https://github.com/distributedmachines/gatekeeper-client.git
  GIT_TAG <full commit hash>)
FetchContent_MakeAvailable(gatekeeper_client)

target_link_libraries(robot PRIVATE Gatekeeper::robot_client)
```

## Or install it first

```sh
cmake --preset release
cmake --build --preset release --parallel 2
ctest --preset release
cmake --install build/release --prefix /path/to/install
```

Then, with `-DCMAKE_PREFIX_PATH=/path/to/install`:

```cmake
find_package(GatekeeperClient CONFIG REQUIRED)
target_link_libraries(robot PRIVATE Gatekeeper::robot_client)
```

[tests/consumer](tests/consumer) is a minimal program that uses the installed package.
The [client guide](docs/SDK.md) is installed as `share/gatekeeper-client/SDK.md`.

## Documentation

| Page | Contents |
| --- | --- |
| [Client guide](docs/SDK.md) | Connecting, sending observations, receiving and playing actions |
| [Timing and freshness limits](docs/CONTRACTS.md) | How to bound the age of the actions a robot plays |
| [Wire protocol](docs/PROTOCOL.md) | The handshake, message limits and validation |
| [Python bindings](python/README.md) | Installing and using the client from Python |
| [Public headers](include/gatekeeper/robot_client) | The full C++ API |

## Contributing

- Run the `release` and `sanitize` presets before opening a pull request. The `thread`
  preset runs ThreadSanitizer. Format C++ with `.clang-format`.
- The C++ client never needs Python. The Python client's own threads never run Python
  code or wait for the GIL.
- Public headers compile on their own and expose no MessagePack or Boost types.
- Pin a new dependency by version and SHA-256, and add its notice to
  [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
- The Gatekeeper server links this client and needs the same MessagePack, Boost and
  Catch2 versions. It accepts one exact client version. Raise the version in
  [CMakeLists.txt](CMakeLists.txt) for a change that can affect timing or that the server
  must match.
- `Gatekeeper::openpi_payload`, `Gatekeeper::client_headers`,
  `gatekeeper/openpi_payload/` and `gatekeeper/robot_protocol/ingress.h` exist only for
  the server and can change without notice.

## License

[Apache License 2.0](LICENSE). Dependencies keep their own terms; see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
