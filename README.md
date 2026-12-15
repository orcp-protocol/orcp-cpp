# orcp-cpp

A C++17 client library for the [Open Robot Control Protocol](https://github.com/orcp-protocol/orcp)
(ORCP v1.2). No third-party dependencies, no ROS dependency, plain CMake.

**Status: pre-release.** Parser, transport and client are implemented and
tested. See [Scope](#scope).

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

To install it and use it from another CMake project:

```sh
cmake -B build -DORCP_BUILD_TESTS=OFF -DCMAKE_INSTALL_PREFIX=/your/prefix
cmake --build build --target install
```

```cmake
find_package(orcp REQUIRED)
target_link_libraries(my_target PRIVATE orcp::orcp)
```

`Threads` is linked `PUBLIC` and re-found by the package config, so a consumer
inherits `-pthread` without asking. macOS needs nothing there, which is exactly
why leaving it out builds locally and fails in the ROS 2 image.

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
`PING`, `INFO`, `STATUS`, `CAPS`, `CMD_VEL`, `WHEEL`, `STOP` (with position
hold), `ENABLE`, `PRESET`, `STREAM`, `GET`/`SET`, and heartbeat.

Not implemented: `SAVE`/`LOAD`/`DEFAULTS`, and the vendor commands `ENC`,
`SERIAL` and `BOOTLOADER`. A hardware interface needs none of them, and `ENC` is
request/response — polling it every control cycle is the thing `el`/`er` exist to
avoid.

| Layer | Header | Status |
|---|---|---|
| Models | `orcp/models.hpp` | done |
| Exceptions | `orcp/exceptions.hpp` | done |
| Parser | `orcp/parser.hpp` | done, 28 test cases |
| Transport | `orcp/transport.hpp` | done, 25 test cases |
| Client | `orcp/client.hpp` | done, 37 test cases |

## Transport

`SerialTransport` takes either a device path (`/dev/tty.usbmodem1234`) or
`socket://host:port` — the same two forms `orcp-python` accepts, so a port
string copied from one library's configuration works in the other. On POSIX both
reduce to a file descriptor, so they share one read path and need no
third-party library.

```cpp
orcp::SerialTransport t("socket://192.168.4.1:3333");
t.connect();
t.send("PING");
std::string reply = t.readline(2.0);     // one COMPLETE line, or TimeoutError
```

⚠️ **`readline` buffers, and that is a correctness requirement rather than an
optimisation.** The obvious implementation returns whatever bytes have arrived
when the timeout expires — including half a line. A reader thread polling at a
short interval while the device streams telemetry then splits a push mid-line,
and the tail does not begin with `!`, so it is taken for a command response and
handed to whichever command is waiting. `orcp-python` hit this against the
simulator as `Unexpected response: 'ttery=94% t=15764 el=0 er=0'`.

Buffering makes a timeout mean "no complete line yet", which is what callers
already assume. Measured against the simulator at 50 Hz with 20 ms polls over
eight seconds: the naive reader produced a fragment in ~400 frames, this one
produced none. One in four hundred is why the bug survives light testing and
why it gets worse with latency — worst over WiFi, on a real robot, under load.

`MockTransport` is the in-memory counterpart that makes the client testable
without hardware. It withholds a queued `OK`/`ERR` until a command has actually
been sent, because a real device does not answer before it is asked; pushes and
line noise are delivered immediately, since those genuinely do arrive
unsolicited.

## Client

```cpp
#include <orcp/client.hpp>

orcp::Client robot("/dev/tty.usbmodem1234");   // or socket://192.168.4.1:3333
robot.connect();
robot.preset("NORMAL");
robot.enable();
robot.start_heartbeat();
robot.cmd_vel(0.5, 0.0);
```

The destructor stops the heartbeat, joins every thread and closes the link, so
scope exit is the C++ equivalent of Python's `with`. `connect()` is separate from
construction because a constructor that opens a device can only report failure
by throwing from a half-built object — and a hardware interface wants to
construct in `on_init` and open in `on_configure`, which `ros2_control` keeps
apart for that reason.

### Reading telemetry

Two ways, for two different consumers:

```cpp
robot.stream_on(50);

auto frame = robot.last_stream();              // newest frame — for a control loop
robot.on_stream([](const orcp::StreamData& d) { /* … */ });   // every frame
```

`last_stream()` is what a `ros2_control` `read()` wants: it runs at control rate
and needs the latest state, not a backlog. Callbacks run on a dedicated dispatch
thread so a slow consumer delays telemetry rather than the whole link, and the
queue behind them is bounded — past 64 frames the **oldest** are dropped and
counted in `dropped_frames()`. Discarding the arriving frame to preserve a stale
one would be backwards, and an unbounded queue behind a slow callback is a
memory leak with extra steps.

⚠️ `on_warn` and `on_fault` run on the **reader** thread. Keep them quick.

### Why a reply cannot go to the wrong command

A background reader thread owns every read, and classifies each line: a push
goes to the callbacks, `OK HB` is discarded silently (the heartbeat is fire and
forget, so its ACK has no waiter), `OK`/`ERR` goes to the waiting command, and
anything else is **dropped and counted** in `dropped_lines()`.

That last case is not defensive padding. Every response begins `OK` or `ERR`, so
anything else is noise or a fragment, and handing it to a waiting command turns
someone else's garbage into that command's failure. The usual source is
connecting to a device that is already streaming, where the first read starts
part-way through a line — in `orcp-python` that landed on whichever command ran
first and was reproduced five times in six.

A command also discards anything queued before it writes, and then accepts only
a reply whose echoed command keyword matches — plus, for `GET`, one carrying the
key it asked for. The discard alone is not enough: a stale reply can still be
inside the transport when it runs, and arrive between the write and the wait.
Matching is what makes one slow round trip survivable rather than permanently
desynchronising.

⚠️ One case remains undecidable: an `ERR` echoes no command keyword (§2.6), only
`code=` and `msg=`, so a late `ERR` still goes to whoever is waiting. That is the
protocol's shape, not a choice here.

### Heartbeat

`start_heartbeat()` sends `HB` on its own thread, writing straight to the
transport without taking the command lock — a command waiting for its response
is exactly when the controller's heartbeat window is most likely to expire and
cut the motors. Write atomicity comes from the transport, which locks
internally. `stop_heartbeat()` wakes the thread rather than waiting out the
interval.

## Testing

`tests/test_parser.cpp` runs against lines captured from a real MC1 controller
(FW 1.20.2) and from `orcp-sim` 0.4.1, including the cases that are easy to get
wrong: a frame with no `el`/`er`, a six-decimal integer, a quoted `msg=` with
spaces and parentheses, and a synthesised 32-bit wrap. Field order differs
between the two sources — MC1 leads with `t=`, the simulator trails with it —
which is itself worth testing.

`tests/test_transport.cpp` drives a real loopback TCP server rather than a fake,
because the failures this layer exists to prevent are all about what the kernel
hands back: a line split across two reads, a timeout firing with a partial line
buffered, EOF arriving as a timeout. A mocked `read()` would be testing the
mock. The suite has also been run end to end against `orcp-sim` over a PTY,
which is what exercises the `termios` path.

`tests/test_client.cpp` drives the client through `MockTransport`, whose
withholding of unsolicited replies lets the awkward orderings be reproduced
deterministically — a late reply arriving after its command timed out, a push
landing mid-command, a reply belonging to a different command. The client has
also been run against `orcp-sim` with a 20 Hz heartbeat and 50 Hz telemetry while
polling `STATUS` and `GET` concurrently, which is the arrangement that produced
mis-delivered responses in `orcp-python`.

The harness in `tests/check.hpp` is about sixty lines and has no dependencies,
so running the tests needs nothing beyond a compiler.

## Licence

MIT. See [LICENSE](LICENSE).
