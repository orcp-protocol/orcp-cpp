// ORCP client: commands out, responses and pushes in, over any Transport.
//
// Mirrors orcp-python's client.py. The concurrency design is the part worth
// copying carefully, because most of it exists to fix a specific failure seen
// on real hardware rather than to be tidy:
//
//   * a background reader thread owns ALL reads, so a push arriving mid-command
//     cannot be mistaken for that command's response;
//   * a line that is neither a push nor OK/ERR is DROPPED and counted, never
//     handed to a waiting command;
//   * a stale response is discarded before each command goes out, so one slow
//     round-trip cannot desynchronise the link permanently;
//   * stream callbacks run on their own thread, so a slow consumer stalls
//     telemetry rather than the whole link.
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "orcp/models.hpp"
#include "orcp/transport.hpp"

namespace orcp {

/// Client for an ORCP-compliant motor controller.
///
/// Scope is deliberately the surface a `ros2_control` hardware interface needs:
/// PING, INFO, STATUS, CAPS, CMD_VEL, WHEEL, STOP, ENABLE, PRESET, STREAM,
/// GET/SET and the heartbeat.
///
/// ```cpp
/// orcp::Client robot("/dev/tty.usbmodem1234");
/// robot.connect();
/// robot.preset("NORMAL");
/// robot.enable();
/// robot.start_heartbeat();
/// robot.cmd_vel(0.5, 0.0);
/// ```
///
/// The destructor stops the robot's heartbeat, joins every thread and closes
/// the link, so a scope exit is the C++ equivalent of Python's `with`.
class Client {
public:
    /// @param url   device path or `socket://host:port`
    explicit Client(const std::string& url, unsigned baudrate = 115200,
                    double timeout = 2.0);

    /// Take an existing transport — this is how MockTransport gets injected,
    /// and how a caller supplies a transport of its own.
    explicit Client(std::unique_ptr<Transport> transport, double timeout = 2.0);

    ~Client();

    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;

    /// Open the link and start the reader thread.
    ///
    /// ⚠️ Unlike orcp-python's constructor, this does NOT connect implicitly.
    /// A constructor that opens a device cannot report failure except by
    /// throwing from a half-built object, and a hardware interface wants to
    /// construct during `on_init` and open during `on_configure` — which are
    /// separate lifecycle states in ros2_control for exactly this reason.
    void connect();

    /// Stop all threads and close the link. Idempotent.
    void close();

    /// True while the link is usable.
    ///
    /// ⚠️ Goes false when the READER detects the link has dropped, not only
    /// when close() is called. Without that, a client whose device was
    /// unplugged still reported itself connected, and last_stream() kept
    /// returning the final frame forever — a hardware interface would publish
    /// that stale position indefinitely rather than failing.
    bool is_connected() const;

    // ── System ───────────────────────────────────────────────────────

    /// `PING`. Returns true, or throws on failure.
    bool ping();

    InfoResponse info();
    StatusResponse status();

    /// `CAPS` — the commands this controller implements.
    ///
    /// ⚠️ Presence and absence are not equally trustworthy: v1.2 requires every
    /// supported STANDARD command to be listed, so a standard name's absence
    /// means unsupported — but a vendor command may be supported and simply not
    /// advertised.
    std::vector<std::string> caps();

    // ── Motion ───────────────────────────────────────────────────────

    /// `CMD_VEL` — unicycle velocity (m/s, rad/s).
    /// Releases any active position hold: motion supersedes it.
    void cmd_vel(double v, double w);

    /// `WHEEL` — per-side velocity in rad/s (closed loop by default).
    /// A vendor `mode` (e.g. `"DUTY"`) opts into another control mode.
    /// Releases any active position hold.
    void wheel(double left, double right, const std::string& mode = "");

    /// `WHEEL`, sent WITHOUT waiting for the acknowledgement.
    ///
    /// For callers on a real-time path, where blocking for a round trip is not
    /// an option. A `ros2_control` `write()` has the whole control period to
    /// finish in, and at 115200 baud a `! STREAM` frame of ~120 characters
    /// occupies the link for 10.4 ms on its own; a command issued mid-frame
    /// waits out the remainder before its reply can even begin. Measured on
    /// hardware at 50 Hz: `write()` took 21-23 ms against a 20 ms budget, with
    /// read at 40-52 us and update at 77-907 us, so the entire cost was this
    /// wait. Blocking on a round trip inside a control loop sharing a
    /// half-saturated link cannot meet a deadline, whatever the code does.
    ///
    /// ⚠️ **The acknowledgement is not discarded, it is deferred.** Call
    /// drain_async_replies() once a cycle to collect it; a rejected command is
    /// then reported one cycle late rather than not at all. A caller that never
    /// drains will have the replies cleared by the next synchronous command,
    /// counted in dropped_lines().
    ///
    /// ⚠️ Unlike wheel(), this takes only the transport lock, not the command
    /// lock, so it does not queue behind a synchronous command waiting for its
    /// own reply — including the heartbeat, which blocks for a full round trip
    /// every beat and would otherwise stall the control loop under any preset
    /// that requires one.
    void wheel_async(double left, double right, const std::string& mode = "");

    /// Collect replies left behind by wheel_async().
    ///
    /// Returns the number of `ERR` replies seen, and writes the first of them
    /// to `first_error` when one is given. Takes no lock on the transport and
    /// performs no I/O, so it is safe on a real-time path. Call it once per
    /// cycle, or the deque grows until the next synchronous command clears it.
    std::size_t drain_async_replies(std::string* first_error = nullptr);

    /// `STOP`. Never throws for the plain form — this is what you call in a
    /// failure path, so it must not fail there.
    void stop(const std::string& mode = "");

    /// `STOP … hold=1` — stop, then actively hold position.
    ///
    /// ⚠️ **This one DOES throw**, unlike plain stop(). Swallowing a refusal
    /// would leave the caller believing the robot is holding when nothing is,
    /// and a hold silently not happening on a slope is the entire risk.
    ///
    /// ⚠️ A refusal arrives two different ways and both throw HoldRefused: a
    /// controller that HAS the feature but cannot honour it now answers
    /// `OK STOP … hold=refused reason=<CODE>` (§STOP forbids STOP from
    /// failing), while one that lacks the feature rejects the unknown
    /// parameter with `ERR code=BAD_ARG`.
    ///
    /// @throws HoldRefused if the hold is declined by either route.
    void hold(const std::string& mode = "");

    void enable();
    void disable();

    /// `PRESET` — e.g. `"SLOW"`, `"NORMAL"`, `"FAST"`.
    ///
    /// Returns what the controller declared for that preset. ⚠️ Read
    /// `hb_required` from the response rather than inferring it from the name:
    /// §9 makes heartbeat monitoring an independent feature that a preset MAY
    /// require, and the controller declares it per preset. A host that assumes
    /// "NORMAL means heartbeat" sends one where it is not needed and, worse,
    /// sends none to a preset that does need one — which cuts the motors
    /// mid-drive.
    PresetResponse preset(const std::string& name);

    // ── Heartbeat ────────────────────────────────────────────────────

    /// Send one `HB`, fire and forget.
    void heartbeat();

    /// Send `HB` every `interval` seconds on a background thread.
    ///
    /// ⚠️ The heartbeat writes directly to the transport without taking the
    /// command lock. It must not block behind a command waiting for its
    /// response — that is precisely when the controller's heartbeat window is
    /// most likely to expire and cut the motors. Write atomicity comes from the
    /// transport, which locks internally.
    void start_heartbeat(double interval = 0.1);
    void stop_heartbeat();
    bool heartbeat_running() const;

    // ── Telemetry ────────────────────────────────────────────────────

    /// `STREAM ON <rate>`.
    void stream_on(int rate = 10);

    /// `STREAM OFF`. Does not throw.
    void stream_off();

    /// Most recent `! STREAM` frame, or nullopt if none has arrived.
    ///
    /// 📋 This, rather than a callback, is what a control loop wants: a
    /// `ros2_control` read() runs at control rate and needs the LATEST state,
    /// not a backlog of history.
    std::optional<StreamData> last_stream() const;

    /// Called for every `! STREAM` frame.
    ///
    /// ⚠️ Invoked on a dedicated dispatch thread, not the reader thread, so a
    /// slow callback delays telemetry instead of the whole link. It must still
    /// not block indefinitely: frames queue behind it, and the queue drops its
    /// OLDEST entries once full (see dropped_frames()).
    void on_stream(std::function<void(const StreamData&)> callback);

    /// Called for every `! WARN`. ⚠️ Runs on the READER thread — keep it quick.
    void on_warn(std::function<void(const WarnEvent&)> callback);

    /// Called for every `! FAULT`. ⚠️ Runs on the READER thread — keep it quick.
    void on_fault(std::function<void(const FaultEvent&)> callback);

    // ── Configuration ────────────────────────────────────────────────

    /// `GET <param>` as a number.
    ///
    /// ⚠️ Returns double even for an int-typed parameter, because §2.3 lets a
    /// controller render either form — MC1 reports every value to six decimal
    /// places. Round at the call site, where the parameter's type is known.
    double get(const std::string& param);

    /// `GET ALL`.
    std::map<std::string, double> get_all();

    /// `SET <param>=<value>`.
    ///
    /// ⚠️ An integral value is sent WITHOUT a decimal point. §2.2 forbids a host
    /// from sending `1996.0` for an int-typed field, and MC1 rejects it with
    /// `ERR code=BAD_ARG "value must be numeric"` — which made the natural
    /// round trip `set(p, get(p))` fail outright.
    void set(const std::string& param, double value);

    // ── Cached state ─────────────────────────────────────────────────

    /// Fault code last seen, from `! FAULT` or STATUS; nullopt when healthy.
    ///
    /// 📋 §6.3 makes a `! FAULT` push authoritative — the motors have already
    /// stopped — so this updates without waiting for the next STATUS.
    std::optional<std::string> fault() const;

    /// Lines received that were neither a push nor an OK/ERR response.
    ///
    /// Non-zero means the link delivered something unexpected: a flaky cable,
    /// or a connection made to a device that was already mid-stream. Useful
    /// enough when diagnosing that it is worth exposing.
    std::uint64_t dropped_lines() const;

    /// Stream frames discarded because the dispatch queue was full.
    std::uint64_t dropped_frames() const;

    /// Cap on undispatched stream frames. Past this the OLDEST are dropped:
    /// stale telemetry is worthless to a control loop, and an unbounded queue
    /// behind a slow callback is a memory leak with extra steps.
    static constexpr std::size_t kStreamQueueMax = 64;

private:
    void reader_loop();
    void stream_dispatch_loop();
    void heartbeat_loop(double interval);
    void handle_push(const std::string& line);
    /// Send `command` and return the reply.
    ///
    /// `expected` is the command keyword the `OK` response should echo; a
    /// non-matching reply is discarded and waited past, which is what stops one
    /// late reply from desynchronising every command after it.
    ///
    /// `required_key`, when given, is a `key=` the reply must also carry. The
    /// keyword alone cannot separate two commands of the SAME kind — `OK GET
    /// pid.kp=…` and `OK GET pid.ki=…` both echo `GET` — and accepting the
    /// wrong one would hand back another parameter's value as though it were
    /// the one asked for.
    std::string send_command(const std::string& command,
                             const std::string& expected = "",
                             const std::string& required_key = "");
    void start_stream_dispatch();
    void stop_stream_dispatch();

    std::unique_ptr<Transport> transport_;
    double timeout_;

    /// Serialises a whole command cycle (discard stale, write, await reply) so
    /// two callers cannot interleave and collect each other's answers.
    std::mutex cmd_mutex_;

    /// Serialises the WRITE alone, so that a line is never interleaved with
    /// another thread's line. Held for microseconds, unlike cmd_mutex_, which
    /// is held for a whole round trip. wheel_async() takes only this one, which
    /// is what keeps it off the round-trip path.
    std::mutex tx_mutex_;

    mutable std::mutex rx_mutex_;
    std::condition_variable rx_cv_;
    std::deque<std::string> responses_;

    std::thread reader_thread_;
    std::atomic<bool> reader_stop_{false};
    std::atomic<bool> link_failed_{false};

    std::thread stream_thread_;
    std::atomic<bool> stream_stop_{false};
    mutable std::mutex stream_mutex_;
    std::condition_variable stream_cv_;
    std::deque<StreamData> stream_queue_;

    std::thread heartbeat_thread_;
    std::atomic<bool> heartbeat_stop_{false};
    mutable std::mutex heartbeat_mutex_;
    std::condition_variable heartbeat_cv_;

    mutable std::mutex callback_mutex_;
    std::function<void(const StreamData&)> stream_callback_;
    std::function<void(const WarnEvent&)> warn_callback_;
    std::function<void(const FaultEvent&)> fault_callback_;

    mutable std::mutex state_mutex_;
    std::optional<StreamData> last_stream_;
    std::optional<std::string> fault_;

    std::atomic<std::uint64_t> dropped_lines_{0};
    std::atomic<std::uint64_t> dropped_frames_{0};
};

}  // namespace orcp
