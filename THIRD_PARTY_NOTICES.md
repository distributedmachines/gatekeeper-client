# Third-party notices

This project is under the [Apache License 2.0](LICENSE). Its dependencies keep their own
terms. The build downloads them at pinned versions; their source isn't in this
repository. `licenses/` holds their unchanged notices.

| Dependency | Version | Notice |
| --- | --- | --- |
| Boost | 1.90.0 | [Boost Software License 1.0](licenses/boost.txt) |
| MessagePack C++ | cpp-7.0.0 | [Copyright](licenses/msgpack-copyright.txt), [bundled Boost notice](licenses/msgpack-notice.txt), [Boost Software License 1.0](licenses/boost.txt) |
| Catch2 (tests only) | 3.8.1 | [Boost Software License 1.0](licenses/catch2.txt) |

The Python bindings also compile these into their extension module.

| Dependency | Version | Notice |
| --- | --- | --- |
| nanobind | 3.1.0 | [BSD 3-Clause](licenses/nanobind.txt) |
| robin-map bundled with nanobind | bundled | [MIT](licenses/robin-map.txt) |

Keep these notices when you distribute a program built with this client.
