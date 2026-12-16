// Client tests, driven through MockTransport.
//
// The concurrency here is the point: a reader thread, a stream dispatch thread
// and a heartbeat thread all touching one client. Most of these cases exist
// because the equivalent went wrong on real hardware in orcp-python.
// ⚠️ <cmath> for std::nan. libc++ on macOS pulls it in transitively through
// another header, so omitting it builds there and fails on libstdc++ — which
// is what the ROS 2 image uses.
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "check.hpp"
#include "orcp/client.hpp"
#include "orcp/exceptions.hpp"
#include "orcp/transport.hpp"

using namespace orcp;

namespace {

/// Build a client over a mock, keeping a borrowed pointer to the mock so the
/// test can queue replies and inspect what was sent.
struct Rig {
    MockTransport* mock;
    std::unique_ptr<Client> client;

    explicit Rig(double timeout = 1.0) {
        auto t = std::make_unique<MockTransport>();
        mock = t.get();
        client = std::make_unique<Client>(std::move(t), timeout);
        client->connect();
    }
};

/// Wait until `pred` holds, up to `limit` seconds. Returns whether it did.
///
/// 📋 Polling rather than sleeping a fixed time: the background threads make
/// these tests inherently asynchronous, and a fixed sleep is either slow or
/// flaky. This is both fast when things work and patient when the machine is
/// loaded.
template <typename Pred>
bool wait_until(Pred pred, double limit = 2.0) {
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(limit);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return pred();
}

}  // namespace

// ── Command round trips ──────────────────────────────────────────────────

TEST(ping_round_trip) {
    Rig r;
    r.mock->queue_response("OK PONG t=1234");
    CHECK(r.client->ping());
    CHECK_EQ(r.mock->sent().at(0), std::string("PING"));
}

TEST(info_is_parsed_and_returned) {
    Rig r;
    r.mock->queue_response(
        "OK INFO fw=1.20.1 bl=1.5.2 hw=MC1 proto=ORCP/1.2 level=2 uuid=DEADBEEF");
    const auto info = r.client->info();
    CHECK_EQ(info.hw, std::string("MC1"));
    CHECK_EQ(info.fw, std::string("1.20.1"));
    CHECK_EQ(info.proto, std::string("ORCP/1.2"));
}

TEST(status_is_parsed_and_caches_the_fault) {
    Rig r;
    r.mock->queue_response(
        "OK STATUS preset=SLOW mode=IDLE en=1 fault=OVERCURRENT estop=0 "
        "tl=0.000 tr=0.000 vl=0.000 vr=0.000 dl=0.000 dr=0.000 lim=0.300 "
        "vbat=11.900 battery=62%");
    const auto st = r.client->status();
    CHECK_EQ(st.preset, std::string("SLOW"));
    CHECK(st.enabled);
    CHECK(st.fault.has_value() && *st.fault == "OVERCURRENT");
    // Cached, so a caller can ask without another round trip.
    const auto cached = r.client->fault();
    CHECK(cached.has_value() && *cached == "OVERCURRENT");
}

TEST(caps_is_parsed_into_names) {
    Rig r;
    r.mock->queue_response("OK CAPS cmd=PING,CAPS,CMD_VEL,STOP,STATUS");
    const auto c = r.client->caps();
    CHECK_EQ(c.size(), std::size_t(5));
    CHECK_EQ(c.at(2), std::string("CMD_VEL"));
}

TEST(an_err_response_becomes_a_command_error) {
    Rig r;
    r.mock->queue_response("ERR code=BAD_CMD msg=\"unknown command: FLOOP\"");
    CHECK_THROWS(CommandError, r.client->ping());
}

TEST(no_response_times_out) {
    Rig r(0.1);
    CHECK_THROWS(TimeoutError, r.client->ping());
}

// ── Wire format ──────────────────────────────────────────────────────────

TEST(motion_commands_match_the_python_wire_format) {
    // Both libraries must put identical bytes on the wire for the same call,
    // or a device log stops being comparable between them.
    Rig r;
    r.mock->queue_response("OK CMD_VEL v=0.200 w=0.100 tl=1.0 tr=1.2");
    r.client->cmd_vel(0.2, 0.1);
    CHECK_EQ(r.mock->sent().at(0), std::string("CMD_VEL v=0.2000 w=0.1000"));

    r.mock->queue_response("OK WHEEL l=1.5 r=1.5");
    r.client->wheel(1.5, 1.5);
    CHECK_EQ(r.mock->sent().at(1), std::string("WHEEL l=1.5000 r=1.5000"));

    r.mock->queue_response("OK WHEEL l=0.5 r=0.5 mode=DUTY");
    r.client->wheel(0.5, 0.5, "DUTY");
    CHECK_EQ(r.mock->sent().at(2), std::string("WHEEL l=0.5000 r=0.5000 mode=DUTY"));
}

TEST(wheel_async_sends_the_same_bytes_without_waiting) {
    // The wire format must be identical to the blocking form, or a device log
    // stops being comparable between the two paths.
    Rig r;
    r.client->wheel_async(1.5, -1.5);
    CHECK_EQ(r.mock->sent().at(0), std::string("WHEEL l=1.5000 r=-1.5000"));

    // ⚠️ The point of the call: it returns with NO reply queued. The blocking
    // form would have thrown TimeoutError here.
    r.client->wheel_async(0.5, 0.5, "DUTY");
    CHECK_EQ(r.mock->sent().at(1), std::string("WHEEL l=0.5000 r=0.5000 mode=DUTY"));
}

TEST(drain_async_replies_reports_a_rejection_one_cycle_late) {
    Rig r;

    // Nothing outstanding: no errors, nothing to report.
    std::string first = "untouched";
    CHECK_EQ(r.client->drain_async_replies(&first), std::size_t(0));
    CHECK_EQ(first, std::string("untouched"));

    // ⚠️ queue_response only makes the line available; the reader thread still
    // has to pick it up. The blocking tests never see this because the command
    // itself waits for the reply, so an async test must wait explicitly or it
    // races the reader and reports nothing outstanding.
    const auto settle = [] {
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
    };

    // An accepted command leaves an OK behind, which is not an error.
    r.client->wheel_async(1.0, 1.0);
    r.mock->queue_response("OK WHEEL l=1.0 r=1.0");
    settle();
    CHECK_EQ(r.client->drain_async_replies(&first), std::size_t(0));
    CHECK_EQ(first, std::string("untouched"));

    // A rejected one is reported, with the reply itself.
    r.client->wheel_async(99.0, 99.0);
    r.mock->queue_response("ERR code=BAD_ARG msg=out of range");
    settle();
    CHECK_EQ(r.client->drain_async_replies(&first), std::size_t(1));
    CHECK_EQ(first, std::string("ERR code=BAD_ARG msg=out of range"));

    // ⚠️ Draining must EMPTY the queue, or one rejection would be re-reported
    // every cycle for the rest of the run.
    std::string again = "untouched";
    CHECK_EQ(r.client->drain_async_replies(&again), std::size_t(0));
    CHECK_EQ(again, std::string("untouched"));
}

TEST(set_sends_an_integral_value_without_a_decimal_point) {
    // ⚠️ §2.2 forbids a host from sending `1996.0` for an int-typed field, and
    // MC1 answers ERR BAD_ARG "value must be numeric". Since GET renders every
    // value to six decimal places, the natural round trip set(p, get(p)) sent
    // exactly that and failed outright.
    Rig r;
    r.mock->queue_response("OK SET kin.counts_per_rev=1996");
    r.client->set("kin.counts_per_rev", 1996.0);
    CHECK_EQ(r.mock->sent().at(0), std::string("SET kin.counts_per_rev=1996"));
}

TEST(set_preserves_a_fractional_value) {
    Rig r;
    r.mock->queue_response("OK SET batt.divider_ratio=7.267");
    r.client->set("batt.divider_ratio", 7.267);
    CHECK_EQ(r.mock->sent().at(0), std::string("SET batt.divider_ratio=7.267"));
}

TEST(set_never_sends_exponent_notation) {
    // §2.2 permits exponent form for float fields only, and set() cannot know
    // which kind of field it is addressing.
    Rig r;
    r.mock->queue_response("OK SET pid.kp=0.000001");
    r.client->set("pid.kp", 0.000001);
    const std::string sent = r.mock->sent().at(0);
    const std::string value = sent.substr(sent.find('=') + 1);   // "SET" has an E in it
    CHECK(value.find('e') == std::string::npos);
    CHECK(value.find('E') == std::string::npos);
    CHECK_EQ(value, std::string("0.000001"));
}

TEST(set_rejects_a_non_finite_value) {
    Rig r;
    CHECK_THROWS(Error, r.client->set("pid.kp", std::nan("")));
    CHECK_THROWS(Error, r.client->set("pid.kp", 1.0 / 0.0));
    // Nothing went out: a NaN must not reach the wire at all.
    CHECK_EQ(r.mock->sent().size(), std::size_t(0));
}

TEST(set_uses_key_equals_value_with_no_space) {
    // MC1 rejects `SET key value`.
    Rig r;
    r.mock->queue_response("OK SET hb.timeout_ms=500");
    r.client->set("hb.timeout_ms", 500);
    CHECK(r.mock->sent().at(0).find("=") != std::string::npos);
    CHECK(r.mock->sent().at(0).find(" 500") == std::string::npos);
}

TEST(get_returns_the_value_for_the_requested_parameter) {
    Rig r;
    r.mock->queue_response("OK GET kin.counts_per_rev=2249.000000");
    CHECK_EQ(r.client->get("kin.counts_per_rev"), 2249.0);
}

TEST(get_all_returns_every_pair) {
    Rig r;
    r.mock->queue_response("OK GET pid.kp=0.050000 pid.ki=0.200000 kin.wheel_radius=0.050000");
    const auto all = r.client->get_all();
    CHECK_EQ(all.size(), std::size_t(3));
    CHECK_EQ(all.at("pid.ki"), 0.2);
}

// ── Link discipline ──────────────────────────────────────────────────────

TEST(a_late_reply_does_not_desynchronise_the_link) {
    // ⭐ THE DESYNC BUG. A command times out; its reply arrives afterwards and
    // sits in the queue. Without discarding it, the NEXT command collects the
    // PREVIOUS command's answer — and so does every command after that, so one
    // slow round trip breaks the link permanently.
    Rig r(0.15);
    CHECK_THROWS(TimeoutError, r.client->get("pid.kp"));

    // The reply to that timed-out GET turns up late, and lands in the client's
    // queue while nothing is waiting for it.
    r.mock->queue_response("OK GET pid.kp=0.050000");
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    // Now a fresh command. It must get ITS answer, not the stale one.
    r.mock->queue_response("OK GET pid.ki=0.200000");
    CHECK_EQ(r.client->get("pid.ki"), 0.2);

    // And the stale reply was accounted for, not silently returned.
    CHECK(r.client->dropped_lines() >= 1);
}

TEST(a_stale_reply_still_in_the_transport_is_not_accepted) {
    // ⚠️ Discarding the client's queue is necessary but NOT sufficient: a stale
    // reply can still be inside the TRANSPORT when the discard runs, and arrive
    // in the window between the write and the wait. Draining cannot reach it —
    // it is not a byte that has arrived yet.
    //
    // ⭐ And the command keyword alone does not separate two GETs: both echo
    // `GET`. Verified by disabling the key check: this case then fails with
    // "GET pid.ki did not report that parameter" — get()'s own check catches
    // the mismatch, so the wrong value is never returned, but the call dies
    // instead of recovering. Requiring the key skips the stale reply and waits
    // for the real one.
    Rig r(0.3);
    CHECK_THROWS(TimeoutError, r.client->get("pid.kp"));

    // Queue BOTH before the next command goes out, so the stale one is ahead of
    // the fresh one in the transport rather than in the client.
    r.mock->queue_response("OK GET pid.kp=0.050000");
    r.mock->queue_response("OK GET pid.ki=0.200000");

    CHECK_EQ(r.client->get("pid.ki"), 0.2);     // NOT 0.05
}

TEST(a_reply_for_a_different_command_is_waited_past) {
    // A STATUS reply cannot be the answer to PING, whatever the ordering was.
    Rig r(0.5);
    CHECK_THROWS(TimeoutError, r.client->status());
    r.mock->queue_response("OK STATUS preset=SLOW mode=IDLE en=1 fault=OK estop=0 "
                           "tl=0 tr=0 vl=0 vr=0 dl=0 dr=0 lim=0.3 vbat=12.4 battery=94%");
    r.mock->queue_response("OK PONG t=7");
    CHECK(r.client->ping());
    CHECK(r.client->dropped_lines() >= 1);
}

TEST(a_line_that_is_not_a_response_is_dropped_and_counted) {
    // ⚠️ §2.3: every response begins OK or ERR, so anything else is noise or a
    // fragment. Handing it to a waiting command turns someone else's garbage
    // into this command's failure. The usual source is connecting to a device
    // already mid-stream, where the first read starts part-way through a line.
    Rig r(0.2);
    r.mock->queue_response("ttery=94% t=15764 el=0 er=0");   // a real fragment
    CHECK(wait_until([&] { return r.client->dropped_lines() >= 1; }));

    // And the link still works afterwards: dropping resynchronises.
    r.mock->queue_response("OK PONG t=1");
    CHECK(r.client->ping());
}

TEST(a_heartbeat_ack_is_not_offered_to_a_waiting_command) {
    // ⚠️ `OK HB` has no waiter — the heartbeat is fire-and-forget. Queueing it
    // would hand the next real command the wrong reply.
    Rig r(0.2);
    r.client->heartbeat();
    r.mock->queue_response("OK HB");
    std::this_thread::sleep_for(std::chrono::milliseconds(80));

    // The next command must time out rather than collect that ACK.
    CHECK_THROWS(TimeoutError, r.client->ping());
    CHECK_EQ(r.client->dropped_lines(), std::uint64_t(0));   // discarded, not "dropped"
}

TEST(the_heartbeat_does_not_block_behind_a_command) {
    // ⚠️ The heartbeat must not wait on the command lock. A command waiting for
    // a response is exactly when the controller's heartbeat window is most
    // likely to expire and cut the motors.
    Rig r(0.5);
    r.client->start_heartbeat(0.01);
    CHECK(r.client->heartbeat_running());

    // Issue a command that will time out, so the command lock is held for the
    // whole timeout; heartbeats must keep going throughout.
    const auto before = r.mock->sent().size();
    CHECK_THROWS(TimeoutError, r.client->ping());
    const auto after = r.mock->sent().size();

    r.client->stop_heartbeat();
    CHECK(!r.client->heartbeat_running());

    // Many HBs during that half second, not just the PING.
    CHECK(after - before > 5);
    const auto sent = r.mock->sent();
    int hbs = 0;
    for (const auto& line : sent) if (line == "HB") ++hbs;
    CHECK(hbs > 5);
}

TEST(stop_heartbeat_returns_promptly_not_after_one_more_interval) {
    // A condition variable, not a sleep loop: stopping a 5 s heartbeat must not
    // take 5 s.
    Rig r;
    r.client->start_heartbeat(5.0);
    const auto t0 = std::chrono::steady_clock::now();
    r.client->stop_heartbeat();
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    CHECK(elapsed < 1.0);
}

// ── Pushes ───────────────────────────────────────────────────────────────

TEST(a_stream_push_reaches_the_callback_and_the_cache) {
    Rig r;
    std::atomic<int> frames{0};
    std::atomic<long long> last_el{-1};
    r.client->on_stream([&](const StreamData& d) {
        ++frames;
        if (d.el) last_el = *d.el;
    });
    r.mock->queue_response(
        "! STREAM tl=1.0 tr=1.0 vl=0.998 vr=1.002 dl=0.3 dr=0.3 "
        "vbat=12.400 battery=94% el=18421 er=18447");
    CHECK(wait_until([&] { return frames.load() == 1; }));
    CHECK_EQ(last_el.load(), 18421LL);

    const auto cached = r.client->last_stream();
    CHECK(cached.has_value());
    if (cached) {
        CHECK(cached->el.has_value() && *cached->el == 18421);
        CHECK_EQ(cached->vbat, 12.4);
    }
}

TEST(a_stream_frame_without_encoders_keeps_them_unset_through_the_client) {
    // ⚠️ The absent-versus-zero distinction has to survive the whole path, not
    // just the parser: it is what the hardware interface uses to decide whether
    // to export position state at all.
    Rig r;
    r.mock->queue_response("! STREAM tl=0 tr=0 vl=0 vr=0 dl=0 dr=0 vbat=12.4 battery=94%");
    CHECK(wait_until([&] { return r.client->last_stream().has_value(); }));
    const auto d = r.client->last_stream();
    CHECK(d.has_value());
    if (d) {
        CHECK(!d->el.has_value());
        CHECK(!d->er.has_value());
    }
}

TEST(a_warn_push_reaches_its_callback) {
    Rig r;
    std::atomic<int> warns{0};
    std::string type;
    std::mutex m;
    r.client->on_warn([&](const WarnEvent& w) {
        std::lock_guard<std::mutex> lock(m);
        type = w.type;
        ++warns;
    });
    r.mock->queue_response("! WARN BATT level=LOW vbat=10.100");
    CHECK(wait_until([&] { return warns.load() == 1; }));
    std::lock_guard<std::mutex> lock(m);
    CHECK_EQ(type, std::string("BATT"));
}

TEST(a_fault_push_is_authoritative_without_a_status_round_trip) {
    // §6.3: the motors have already stopped by the time this arrives, so the
    // cached state must update immediately rather than waiting for STATUS.
    Rig r;
    std::atomic<int> faults{0};
    r.client->on_fault([&](const FaultEvent&) { ++faults; });
    r.mock->queue_response("! FAULT ENCODER_STALL");
    CHECK(wait_until([&] { return faults.load() == 1; }));
    const auto f = r.client->fault();
    CHECK(f.has_value() && *f == "ENCODER_STALL");
}

TEST(a_push_arriving_mid_command_is_not_mistaken_for_the_response) {
    // ⭐ Why the reader thread owns every read. A push landing between the
    // command going out and its reply coming back must not be handed over as
    // that command's answer.
    Rig r;
    r.mock->queue_response("! STREAM tl=0 tr=0 vl=0 vr=0 dl=0 dr=0 vbat=12.4 battery=94%");
    r.mock->queue_response("! WARN AUX5V state=warn i=6.000 v=5.000");
    r.mock->queue_response("OK PONG t=99");
    CHECK(r.client->ping());                       // gets the PONG, not the pushes
    CHECK_EQ(r.client->dropped_lines(), std::uint64_t(0));
}

TEST(a_slow_stream_callback_drops_the_oldest_frames) {
    // ⚠️ Bounded queue, oldest dropped. A control loop wants the most recent
    // state, so discarding the arriving frame to keep a stale one is backwards
    // — and an unbounded queue behind a slow callback is a memory leak.
    Rig r;
    std::atomic<bool> release{false};
    std::atomic<int> seen{0};
    r.client->on_stream([&](const StreamData&) {
        while (!release) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        ++seen;
    });
    for (int i = 0; i < 200; ++i) {
        r.mock->queue_response("! STREAM tl=0 tr=0 vl=0 vr=0 dl=0 dr=0 vbat=12.4 el=" +
                               std::to_string(i) + " er=" + std::to_string(i));
    }
    CHECK(wait_until([&] { return r.client->dropped_frames() > 0; }, 3.0));
    release = true;
    // The cache still tracks the newest frame regardless of the backlog.
    CHECK(wait_until([&] {
        const auto d = r.client->last_stream();
        return d && d->el && *d->el == 199;
    }, 3.0));
}

// ── Hold ─────────────────────────────────────────────────────────────────

TEST(a_plain_stop_never_throws) {
    // ⚠️ This is what a caller invokes from a failure path. A stop that throws
    // there leaves the robot driving.
    Rig r(0.1);
    r.mock->queue_response("ERR code=ESTOP msg=\"emergency stop active\"");
    r.client->stop();                   // must not throw
    r.client->stop();                   // nor when it times out
    CHECK(true);
}

TEST(a_refused_hold_inside_a_successful_stop_still_throws) {
    // ⚠️ §STOP forbids STOP from failing, so a controller that HAS the hold
    // feature but cannot honour it reports the refusal inside an OK. Checking
    // only for ERR would read that as a hold in effect — and a hold silently
    // not happening on a slope is the entire risk.
    Rig r;
    r.mock->queue_response("OK STOP mode=BRAKE hold=refused reason=NOT_ENABLED");
    CHECK_THROWS(HoldRefused, r.client->hold());
}

TEST(a_controller_without_the_hold_feature_also_throws_hold_refused) {
    // §4 requires an unknown parameter to be rejected, so a controller lacking
    // the feature answers ERR BAD_ARG. Same meaning to the caller: not holding.
    Rig r;
    r.mock->queue_response("ERR code=BAD_ARG msg=\"unknown parameter: hold\"");
    CHECK_THROWS(HoldRefused, r.client->hold());
}

TEST(an_accepted_hold_does_not_throw) {
    Rig r;
    r.mock->queue_response("OK STOP mode=BRAKE hold=on");
    r.client->hold();
    CHECK_EQ(r.mock->sent().at(0), std::string("STOP hold=1"));
}

// ── Lifecycle ────────────────────────────────────────────────────────────

TEST(close_is_idempotent_and_stops_every_thread) {
    Rig r;
    r.client->start_heartbeat(0.01);
    r.client->on_stream([](const StreamData&) {});
    r.client->close();
    r.client->close();                  // twice is safe
    CHECK(!r.client->is_connected());
    CHECK(!r.client->heartbeat_running());
}

TEST(destruction_while_threads_are_running_is_safe) {
    // The destructor must join everything without throwing, even mid-stream.
    auto t = std::make_unique<MockTransport>();
    MockTransport* mock = t.get();
    auto c = std::make_unique<Client>(std::move(t), 1.0);
    c->connect();
    c->start_heartbeat(0.005);
    c->on_stream([](const StreamData&) {});
    for (int i = 0; i < 20; ++i) {
        mock->queue_response("! STREAM tl=0 tr=0 vl=0 vr=0 dl=0 dr=0 vbat=12.4 el=1 er=1");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    c.reset();                          // must not hang, crash or throw
    CHECK(true);
}

TEST(connecting_twice_is_rejected_rather_than_crashing) {
    // ⚠️ Assigning to a joinable std::thread calls std::terminate(). Reachable
    // in ros2_control, where configure → cleanup → configure is a legal path.
    Rig r;
    CHECK_THROWS(Error, r.client->connect());
    CHECK(r.client->is_connected());        // and the first connection survives
    r.mock->queue_response("OK PONG t=1");
    CHECK(r.client->ping());
}

TEST(reconnecting_after_close_works) {
    Rig r;
    r.client->close();
    r.client->connect();                    // a clean reconnect is allowed
    CHECK(r.client->is_connected());
    r.mock->queue_response("OK PONG t=2");
    CHECK(r.client->ping());
}

TEST(a_dropped_link_stops_the_client_claiming_to_be_connected) {
    // ⚠️ Without this, an unplugged device still reads as connected and
    // last_stream() returns the final frame forever — a hardware interface
    // would publish that stale position indefinitely instead of failing.
    Rig r(0.2);
    CHECK(r.client->is_connected());
    r.mock->disconnect();                   // the device goes away under us
    CHECK(wait_until([&] { return !r.client->is_connected(); }));
}

TEST(commands_fail_cleanly_after_close) {
    Rig r(0.1);
    r.client->close();
    CHECK_THROWS(ConnectionError, r.client->ping());
}

// ── PRESET returns what the controller declared ──────────────────────────

TEST(preset_returns_the_controllers_heartbeat_requirement) {
    Rig r;
    r.mock->queue_response(
        "OK PRESET name=NORMAL timeout_ms=250 enable_required=1 hb_required=1 duty_limit=0.900");
    const auto pr = r.client->preset("NORMAL");
    CHECK_EQ(pr.name, std::string("NORMAL"));
    CHECK(pr.needs_heartbeat());
    CHECK(pr.duty_limit.has_value() && *pr.duty_limit == 0.9);
    CHECK_EQ(r.mock->sent().at(0), std::string("PRESET NORMAL"));
}

TEST(preset_reports_when_no_heartbeat_is_needed) {
    Rig r;
    r.mock->queue_response(
        "OK PRESET name=SLOW timeout_ms=0 enable_required=0 hb_required=0 duty_limit=0.300");
    const auto pr = r.client->preset("SLOW");
    CHECK(!pr.needs_heartbeat());
    CHECK(!pr.needs_heartbeat_or_unknown());
}

TEST(preset_still_throws_when_the_controller_rejects_it) {
    Rig r;
    r.mock->queue_response("ERR code=BAD_ARG msg=\"unknown preset\"");
    CHECK_THROWS(CommandError, r.client->preset("NONSENSE"));
}

TEST(an_undeclared_heartbeat_requirement_errs_toward_sending_one) {
    // ⚠️ A controller that omits hb_required has not said "no". The expensive
    // mistake is the silent one — no heartbeat where the controller wanted it
    // stops the robot — so silence reads as "send it".
    Rig r;
    r.mock->queue_response("OK PRESET name=SLOW");
    const auto pr = r.client->preset("SLOW");
    CHECK(!pr.hb_required.has_value());
    CHECK(!pr.needs_heartbeat());
    CHECK(pr.needs_heartbeat_or_unknown());
}

int main() { return check::run_all(); }
