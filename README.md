# orcp-cpp

A C++17 client library for the [Open Robot Control Protocol](https://github.com/orcp-protocol/orcp)
(ORCP v1.2). No third-party dependencies, no ROS dependency, plain CMake.

**Status: pre-release.** The parser layer is implemented and tested; the
transport and client layers are not yet written. See [Scope](#scope).

## Why this exists

ORCP had no C++ client. The protocol's reference client,
[`orcp-python`](https://github.com/orcp-protocol/orcp-python), covers hosts that
can run Python, but a `ros2_control` hardware interface is a `pluginlib` plugin
and there is no Python API for one. `orcp-cpp` is that missing layer, written as
a standalone library rather than buried inside the plugin so anything else in C++
can use it too.

## Building

```sh
cmake -B build -DORCP_BUILD_TESTS=ON
cmake --build build
./build/test_parser
```

Requires CMake 3.16+ and a C++17 compiler. The library builds warning-clean under
`-Wall -Wextra -Wpedantic -Wshadow -Wconversion`.

To use it from another CMake project:

```cmake
find_package(orcp REQUIRED)
target_link_libraries(my_target PRIVATE orcp::orcp)
```

## The parser

Everything in `orcp/parser.hpp` is pure — no I/O, no device, no threads — which
is what lets it be tested against protocol lines captured from real hardware.

```cpp
#include <orcp/parser.hpp>

orcp::check_ok(line, "STATUS");               // throws CommandError on ERR
orcp::StatusResponse st = orcp::parse_status(line);
```

`check_ok` is deliberately separate from the typed parse. `orcp-python`'s
`parse_response()` returns `Any` and relies on the caller knowing what it asked
for; C++ cannot do that, and a single variant-returning function would push the
same guess onto every call site. Stating the expectation also catches a reply
that arrived against the wrong request, instead of parsing it into a
plausible-looking object.

Push messages are decoded by `parse_push`, which returns
`std::optional<std::variant<StreamData, WarnEvent, FaultEvent>>`. An
unrecognised push yields `nullopt` rather than an error: ORCP requires clients
to tolerate messages they do not know, so that a future protocol version adding
a push type does not break a client that predates it.

## Three things worth knowing before you use it

These are the cases that cost real debugging time on the Python side, so they are
called out here rather than left in the headers.

### Absent and zero are different answers

`StreamData::el` and `er`, and `StatusResponse::hold`, are
`std::optional`. The distinction is load-bearing:

| | `hold` | `el` / `er` |
|---|---|---|
| `nullopt` | controller has no hold feature | controller reports no encoder counts |
| `0` | has the feature, not currently holding | a real encoder count that happens to be zero |

A controller configured with `kin.counts_per_rev=0` MUST NOT emit `el`/`er`
(ORCP v1.2 §4), precisely so a host can tell these apart. Collapsing the two
with `.value_or(0)` produces a robot that looks permanently stalled instead of
one that cannot report position at all.

### An integer field may arrive in decimal form

ORCP v1.2 §2.3 lets an implementation render **any** numeric field in either
integer or decimal form, whatever type the field is declared with, and requires
hosts to accept both. This is not a hypothetical allowance: MC1 reports every
configuration value to six decimal places, so an `int`-typed parameter reads back
as `1000.000000`.

`parse_int` accepts that form and rejects a genuine fraction. `parse_get`
deliberately leaves values as strings, because only the caller knows which
parameter it asked for and therefore how to convert it.

### Encoder counts wrap, and are not continuous across a fault

The origin is arbitrary and the counter may wrap at an implementation-defined
magnitude — MC1 truncates its `int64_t` totals through a 32-bit cast, while the
reference simulator sends unbounded Python integers. Use **differences** between
successive values, never the absolute value, and maintain your own origin.

Counts also carry no continuity guarantee across an `ENCODER_STALL`: a
disconnected encoder input can count electrical noise. Treat a count series as
discontinuous across any such fault and re-establish your origin on recovery.

## Relationship to orcp-python

The two libraries are meant to stay recognisable as a pair. `orcp-python`'s
`src/orcp/` is the reference for naming and semantics, and the structs in
`models.hpp` mirror `models.py` field for field.

Where they diverge, it is because C++ can express something Python cannot — the
`check_ok` split above, and `std::optional` making absent-versus-zero a type
error rather than a convention. Building this library surfaced two defects in the
pair that the type system made unmissable: `orcp-python` 0.3.0 read a
decimal-form integer as absent (fixed in 0.3.1), and `orcp-sim` 0.4.0 emitted
`el=0 er=0` on a platform with no encoders (fixed in 0.4.1).

## Scope

Targeting the surface a `ros2_control` hardware interface needs, and no more:
`PING`, `INFO`, `STATUS`, `CMD_VEL`, `WHEEL`, `STOP`, `ENABLE`, `PRESET`,
`STREAM`, `GET`/`SET`, and heartbeat.

| Layer | Header | Status |
|---|---|---|
| Models | `orcp/models.hpp` | done |
| Exceptions | `orcp/exceptions.hpp` | done |
| Parser | `orcp/parser.hpp` | done, 28 test cases |
| Transport | `orcp/transport.hpp` | not started — POSIX `termios` + BSD sockets, plus a mock |
| Client | `orcp/client.hpp` | not started — reader thread, push callbacks, heartbeat |

## Testing

`tests/test_parser.cpp` runs against lines captured from a real MC1 controller
(FW 1.20.2) and from `orcp-sim` 0.4.1, including the cases that are easy to get
wrong: a frame with no `el`/`er`, a six-decimal integer, a quoted `msg=` with
spaces and parentheses, and a synthesised 32-bit wrap. Field order differs
between the two sources — MC1 leads with `t=`, the simulator trails with it —
which is itself worth testing.

The harness in `tests/check.hpp` is about sixty lines and has no dependencies,
so running the tests needs nothing beyond a compiler.

## Licence

MIT. See [LICENSE](LICENSE).
