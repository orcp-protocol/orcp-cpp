#include "orcp/client.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <utility>

#include "orcp/exceptions.hpp"
#include "orcp/parser.hpp"

namespace orcp {
namespace {

/// Format a value for a command argument.
///
/// ⚠️ An integral value MUST NOT carry a decimal point. §2.2 governs the
/// host-to-controller direction and forbids `1996.0` for an int-typed field;
/// MC1 answers `ERR code=BAD_ARG "value must be numeric"`. That made the
/// natural round trip `set(p, get(p))` fail outright, because GET renders every
/// value to six decimal places.
///
/// ⚠️ Never exponent notation. §2.2 permits it for float fields only, and the
/// caller of set() does not know which kind of field it is addressing.
std::string fmt_value(double value) {
    if (!std::isfinite(value)) {
        throw Error("cannot send a non-finite parameter value");
    }
    char buf[64];
    double integral = 0.0;
    if (std::modf(value, &integral) == 0.0 &&
        std::abs(value) < 9.0e15) {           // beyond this, not exactly integral anyway
        std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(value));
        return buf;
    }
    std::snprintf(buf, sizeof(buf), "%.9f", value);
    std::string s(buf);
    // Trim trailing zeros so 0.05 does not go out as 0.050000000. Harmless
    // either way — §2.2 allows a float field any number of decimals — but it
    // keeps a command log readable.
    const auto last = s.find_last_not_of('0');
    if (last != std::string::npos && s[last] == '.') {
        s.erase(last + 2);                    // keep one digit: "12." is not a number
    } else if (last != std::string::npos) {
        s.erase(last + 1);
    }
    return s;
}

/// Format a motion argument at the fixed precision orcp-python uses, so the
/// two libraries put identical bytes on the wire for the same call.
std::string fmt_fixed4(double value) {
    if (!std::isfinite(value)) {
        throw Error("cannot send a non-finite motion value");
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.4f", value);
    return buf;
}

}  // namespace

Client::Client(const std::string& url, unsigned baudrate, double timeout)
    : transport_(std::make_unique<SerialTransport>(url, baudrate)), timeout_(timeout) {}

Client::Client(std::unique_ptr<Transport> transport, double timeout)
    : transport_(std::move(transport)), timeout_(timeout) {}

Client::~Client() {
    // ⚠️ Must not throw. close() touches the transport, which can fail on a
    // link that has already gone away, and an exception escaping a destructor
    // during unwinding terminates the process.
    try {
        close();
    } catch (...) {
    }
}

void Client::connect() {
    // ⚠️ Guard against a second connect(). Assigning to a std::thread that is
    // still joinable calls std::terminate() — not a leak, an immediate crash.
    // A hardware interface can plausibly reach on_configure twice (configure,
    // cleanup, configure again is a legal ros2_control lifecycle path), so this
    // is reachable rather than theoretical.
    if (reader_thread_.joinable()) {
        throw Error("already connected — call close() before connecting again");
    }
    transport_->connect();
    reader_stop_ = false;
    link_failed_ = false;
    reader_thread_ = std::thread([this] { reader_loop(); });
}

void Client::close() {
    stop_heartbeat();

    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        stream_callback_ = nullptr;
    }
    stop_stream_dispatch();

    reader_stop_ = true;
    if (reader_thread_.joinable()) reader_thread_.join();

    if (transport_) transport_->disconnect();

    // Wake anything still waiting for a response it will never get.
    rx_cv_.notify_all();
}

bool Client::is_connected() const {
    return transport_ && transport_->is_connected() && !link_failed_;
}

// ── Background reader ────────────────────────────────────────────────────

void Client::reader_loop() {
    while (!reader_stop_) {
        std::string line;
        try {
            // A short poll so the stop flag is noticed promptly. The transport
            // buffers, so this never yields a partial line.
            line = transport_->readline(0.1);
        } catch (const TimeoutError&) {
            continue;
        } catch (const std::exception&) {
            // The link dropped. Mark it so is_connected() stops claiming
            // otherwise, and wake every waiter rather than leaving them to time
            // out one by one.
            link_failed_ = true;
            rx_cv_.notify_all();
            break;
        }

        if (line.empty()) continue;

        if (line[0] == '!') {
            handle_push(line);
        } else if (line == "OK HB") {
            // Discard silently. The heartbeat is fire-and-forget, so its ACK
            // has no waiter — queueing it would hand the NEXT command the
            // wrong reply.
        } else if (line.rfind("OK", 0) == 0 || line.rfind("ERR", 0) == 0) {
            {
                std::lock_guard<std::mutex> lock(rx_mutex_);
                responses_.push_back(std::move(line));
            }
            rx_cv_.notify_one();
        } else {
            // ⚠️ NOT A RESPONSE — DROP IT, never hand it to a waiting command.
            // §2.3: every response begins OK or ERR, so anything else is line
            // noise or a fragment, and passing it on turns someone else's
            // garbage into *this* command's failure.
            //
            // The common source is connecting to a device that is ALREADY
            // streaming: the first read starts mid-line, so the remainder
            // arrives looking like a response. In orcp-python it landed on
            // whichever command ran first — for the teleop app, an unguarded
            // preset("SLOW") that died before drawing a frame. Reproduced 5
            // times in 6 by reconnecting to a live simulator.
            //
            // Dropping resynchronises on the next newline, which is the
            // recovery wanted.
            dropped_lines_.fetch_add(1);
        }
    }
}

void Client::handle_push(const std::string& line) {
    const auto push = parse_push(line);
    if (!push) return;                        // unknown push type: tolerate it

    if (const auto* data = std::get_if<StreamData>(&*push)) {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_stream_ = *data;
        }
        std::function<void(const StreamData&)> cb;
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            cb = stream_callback_;
        }
        if (cb) {
            std::lock_guard<std::mutex> lock(stream_mutex_);
            // ⚠️ Drop the OLDEST, not the newest. A control loop wants the most
            // recent state; discarding the arriving frame to preserve a stale
            // one is backwards.
            if (stream_queue_.size() >= kStreamQueueMax) {
                stream_queue_.pop_front();
                dropped_frames_.fetch_add(1);
            }
            stream_queue_.push_back(*data);
            stream_cv_.notify_one();
        }
        return;
    }

    if (const auto* warn = std::get_if<WarnEvent>(&*push)) {
        std::function<void(const WarnEvent&)> cb;
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            cb = warn_callback_;
        }
        // ⚠️ Invoked with NO lock held. A callback that calls back into the
        // client — status(), stop() — would otherwise deadlock against the
        // very mutex that handed it over.
        if (cb) {
            try { cb(*warn); } catch (...) {}
        }
        return;
    }

    if (const auto* flt = std::get_if<FaultEvent>(&*push)) {
        // §6.3: a ! FAULT push is authoritative — the motors have already
        // stopped — so cache it without waiting for the next STATUS.
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            fault_ = flt->code;
        }
        std::function<void(const FaultEvent&)> cb;
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            cb = fault_callback_;
        }
        if (cb) {
            try { cb(*flt); } catch (...) {}
        }
    }
}

void Client::on_stream(std::function<void(const StreamData&)> callback) {
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        stream_callback_ = std::move(callback);
    }
    start_stream_dispatch();
}

void Client::on_warn(std::function<void(const WarnEvent&)> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    warn_callback_ = std::move(callback);
}

void Client::on_fault(std::function<void(const FaultEvent&)> callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    fault_callback_ = std::move(callback);
}

void Client::start_stream_dispatch() {
    if (stream_thread_.joinable()) return;
    stream_stop_ = false;
    stream_thread_ = std::thread([this] { stream_dispatch_loop(); });
}

void Client::stop_stream_dispatch() {
    if (!stream_thread_.joinable()) return;
    stream_stop_ = true;
    stream_cv_.notify_all();
    stream_thread_.join();
    std::lock_guard<std::mutex> lock(stream_mutex_);
    stream_queue_.clear();
}

void Client::stream_dispatch_loop() {
    while (true) {
        StreamData data;
        {
            std::unique_lock<std::mutex> lock(stream_mutex_);
            stream_cv_.wait(lock, [this] {
                return stream_stop_ || !stream_queue_.empty();
            });
            if (stream_stop_ && stream_queue_.empty()) return;
            if (stream_queue_.empty()) continue;
            data = std::move(stream_queue_.front());
            stream_queue_.pop_front();
        }
        std::function<void(const StreamData&)> cb;
        {
            std::lock_guard<std::mutex> lock(callback_mutex_);
            cb = stream_callback_;
        }
        // No lock held while the callback runs: it may call back into the
        // client, and it may be slow.
        if (cb) {
            try { cb(data); } catch (...) {}
        }
    }
}

// ── Command cycle ────────────────────────────────────────────────────────

namespace {

/// The command keyword an `OK` response echoes, or empty for a bare `OK`.
std::string reply_keyword(const std::string& line) {
    std::size_t i = line.find_first_not_of(" \t");
    if (i == std::string::npos) return "";
    i = line.find(' ', i);
    if (i == std::string::npos) return "";
    const std::size_t start = line.find_first_not_of(' ', i);
    if (start == std::string::npos) return "";
    const std::size_t end = line.find(' ', start);
    return line.substr(start, end == std::string::npos ? std::string::npos : end - start);
}

}  // namespace

std::string Client::send_command(const std::string& command,
                                 const std::string& expected,
                                 const std::string& required_key) {
    std::lock_guard<std::mutex> cmd_lock(cmd_mutex_);

    {
        // ⚠️ DISCARD anything already queued. A response sitting here before we
        // have sent anything cannot be the answer to what we are about to ask,
        // and handing it over desynchronises every command that follows — each
        // one receiving the previous one's reply.
        //
        // Two real sources, both seen on hardware:
        //   * a WiFi bridge keeps its link to the robot open across host
        //     connections, so a new client is handed the tail of the last
        //     session. Observed as `PRESET SLOW` answering
        //     `ERR BAD_ARG: missing w=<rad/s>` — CMD_VEL's error, from a
        //     session that had already ended.
        //   * a command times out and its reply arrives afterwards. Without
        //     this, ONE slow round trip desynchronises the link permanently.
        //
        // Draining the transport at connect() fixes neither: it clears only
        // bytes already arrived, not bytes still in flight, and does nothing
        // at all for the late reply.
        std::lock_guard<std::mutex> lock(rx_mutex_);
        if (!responses_.empty()) {
            dropped_lines_.fetch_add(responses_.size());
            responses_.clear();
        }
    }

    {
        std::lock_guard<std::mutex> tx_lock(tx_mutex_);
        transport_->send(command);
    }

    // ⚠️ Discarding the queue above is necessary but NOT sufficient: a stale
    // reply may still be inside the TRANSPORT when the discard runs, and
    // arrive in the window between the write and the wait. Draining cannot
    // reach it — it is not a byte that has arrived yet.
    //
    // So match the command keyword the protocol already echoes. `OK GET …`
    // cannot be the answer to `STATUS`, whatever the ordering was, and a reply
    // that does not match is dropped and waited past rather than returned.
    // This is strictly stronger than orcp-python, which discards on entry only
    // and so can still hand back a reply that landed a moment too late.
    //
    // ⚠️ An `ERR` cannot be matched — it echoes no command keyword (§2.6), only
    // `code=` and `msg=`. It therefore goes to whoever is waiting. That is the
    // one case this cannot disambiguate, and it is the protocol's shape rather
    // than a choice here.
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_);
    std::unique_lock<std::mutex> lock(rx_mutex_);
    while (true) {
        const bool got = rx_cv_.wait_until(lock, deadline,
                                           [this] { return !responses_.empty(); });
        if (!got) {
            throw TimeoutError("No response to command: '" + command + "'");
        }
        std::string reply = std::move(responses_.front());
        responses_.pop_front();

        if (reply.rfind("ERR", 0) == 0 || expected.empty()) return reply;
        const std::string keyword = reply_keyword(reply);
        if (keyword.empty() || keyword == expected) {
            // ⚠️ The keyword alone cannot separate two commands of the same
            // kind: `OK GET pid.kp=…` echoes `GET` just as a reply to
            // `GET pid.ki` would. get() does check that the key it asked for is
            // present, so a mismatch is caught rather than returned — but it is
            // caught by FAILING the call. Requiring the key here instead lets
            // the stale reply be skipped and the real one awaited, which turns
            // a hard error into correct recovery.
            if (required_key.empty() || parse_kv(reply).count(required_key) > 0) {
                return reply;
            }
        }

        dropped_lines_.fetch_add(1);     // a reply to some earlier command
    }
}

// ── System ───────────────────────────────────────────────────────────────

bool Client::ping() {
    check_ok(send_command("PING", "PONG"), "PONG");
    return true;
}

InfoResponse Client::info() {
    const std::string reply = send_command("INFO", "INFO");
    check_ok(reply, "INFO");
    return parse_info(reply);
}

StatusResponse Client::status() {
    const std::string reply = send_command("STATUS", "STATUS");
    check_ok(reply, "STATUS");
    StatusResponse st = parse_status(reply);
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        fault_ = st.fault;
    }
    return st;
}

std::vector<std::string> Client::caps() {
    const std::string reply = send_command("CAPS", "CAPS");
    check_ok(reply, "CAPS");
    return parse_caps(reply);
}

// ── Motion ───────────────────────────────────────────────────────────────

void Client::cmd_vel(double v, double w) {
    check_ok(send_command("CMD_VEL v=" + fmt_fixed4(v) + " w=" + fmt_fixed4(w), "CMD_VEL"),
             "CMD_VEL");
}

void Client::wheel(double left, double right, const std::string& mode) {
    std::string cmd = "WHEEL l=" + fmt_fixed4(left) + " r=" + fmt_fixed4(right);
    if (!mode.empty()) cmd += " mode=" + mode;
    check_ok(send_command(cmd, "WHEEL"), "WHEEL");
}

void Client::wheel_async(double left, double right, const std::string& mode) {
    std::string cmd = "WHEEL l=" + fmt_fixed4(left) + " r=" + fmt_fixed4(right);
    if (!mode.empty()) cmd += " mode=" + mode;

    // ⚠️ tx_mutex_ ONLY -- deliberately not cmd_mutex_. Taking the command
    // lock would make this wait for any synchronous command's full round trip,
    // which is exactly the stall being removed; the heartbeat alone would then
    // block the control loop for ~10 ms every beat.
    //
    // ⚠️ The cost is that this reply is not matched to this command. A reply
    // arriving while a synchronous command waits is discarded by that
    // command's keyword check -- `OK WHEEL` cannot be mistaken for `OK STATUS`
    // -- EXCEPT for `ERR`, which echoes no keyword (§2.6) and so may be handed
    // to whoever is waiting. That ambiguity is the protocol's shape rather than
    // a choice here, and it is confined to the windows where a synchronous
    // command overlaps a motion command: activate, deactivate and configure.
    std::lock_guard<std::mutex> tx_lock(tx_mutex_);
    transport_->send(cmd);
}

std::size_t Client::drain_async_replies(std::string* first_error) {
    std::size_t errors = 0;
    std::lock_guard<std::mutex> lock(rx_mutex_);
    while (!responses_.empty()) {
        const std::string reply = std::move(responses_.front());
        responses_.pop_front();
        if (reply.rfind("ERR", 0) == 0) {
            if (errors == 0 && first_error != nullptr) *first_error = reply;
            ++errors;
        }
    }
    return errors;
}

void Client::stop(const std::string& mode) {
    // ⚠️ Never throws. This is what a caller invokes from a failure path or a
    // destructor, and a stop that fails there leaves the robot driving.
    try {
        std::string cmd = "STOP";
        if (!mode.empty()) cmd += " mode=" + mode;
        check_ok(send_command(cmd, "STOP"), "STOP");
    } catch (...) {
    }
}

void Client::hold(const std::string& mode) {
    std::string cmd = "STOP";
    if (!mode.empty()) cmd += " mode=" + mode;
    cmd += " hold=1";

    std::string reply;
    try {
        reply = send_command(cmd, "STOP");
        // ⚠️ check_ok must be INSIDE the try. send_command returns an ERR line
        // rather than throwing — it is check_ok that converts it — so catching
        // around the send alone never sees the refusal it is there to catch.
        check_ok(reply, "STOP");
    } catch (const CommandError& e) {
        // A controller WITHOUT the feature rejects the unknown parameter, as
        // §4 requires. That is still a refused hold from the caller's side.
        throw HoldRefused(e.code().empty() ? std::string("BAD_ARG") : e.code());
    }

    // A controller WITH the feature that cannot honour it now reports the
    // refusal inside a SUCCESSFUL response, because §STOP forbids STOP from
    // failing. Checking only for ERR would read this as a hold in effect.
    if (const auto reason = hold_refusal(reply)) {
        throw HoldRefused(*reason);
    }
}

void Client::enable() { check_ok(send_command("ENABLE ON", "ENABLE"), "ENABLE"); }

void Client::disable() { check_ok(send_command("ENABLE OFF", "ENABLE"), "ENABLE"); }

PresetResponse Client::preset(const std::string& name) {
    const std::string reply = send_command("PRESET " + name, "PRESET");
    check_ok(reply, "PRESET");
    return parse_preset(reply);
}

// ── Heartbeat ────────────────────────────────────────────────────────────

void Client::heartbeat() {
    // ⚠️ Straight to the transport, bypassing the command lock: see
    // start_heartbeat(). Fire and forget — the reader discards `OK HB`.
    transport_->send("HB");
}

void Client::start_heartbeat(double interval) {
    if (heartbeat_thread_.joinable()) return;
    heartbeat_stop_ = false;
    heartbeat_thread_ = std::thread([this, interval] { heartbeat_loop(interval); });
}

void Client::stop_heartbeat() {
    if (!heartbeat_thread_.joinable()) return;
    heartbeat_stop_ = true;
    heartbeat_cv_.notify_all();      // ⚠️ wake it NOW, not after one more interval
    heartbeat_thread_.join();
}

bool Client::heartbeat_running() const {
    return heartbeat_thread_.joinable() && !heartbeat_stop_;
}

void Client::heartbeat_loop(double interval) {
    std::unique_lock<std::mutex> lock(heartbeat_mutex_);
    while (!heartbeat_stop_) {
        if (heartbeat_cv_.wait_for(lock, std::chrono::duration<double>(interval),
                                   [this] { return heartbeat_stop_.load(); })) {
            return;
        }
        lock.unlock();
        try {
            heartbeat();
        } catch (...) {
            // A transient failure must not kill the heartbeat: the next beat
            // retries, and a thread that exited here would silently stop
            // feeding the controller's watchdog.
        }
        lock.lock();
    }
}

// ── Telemetry ────────────────────────────────────────────────────────────

void Client::stream_on(int rate) {
    check_ok(send_command("STREAM ON " + std::to_string(rate), "STREAM"), "STREAM");
}

void Client::stream_off() {
    try {
        check_ok(send_command("STREAM OFF", "STREAM"), "STREAM");
    } catch (...) {
    }
}

std::optional<StreamData> Client::last_stream() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return last_stream_;
}

// ── Configuration ────────────────────────────────────────────────────────

double Client::get(const std::string& param) {
    const std::string reply = send_command("GET " + param, "GET", param);
    check_ok(reply, "GET");
    const auto kv = parse_get(reply);
    const auto value = lookup(kv, param);
    if (!value) {
        throw Error("GET " + param + " did not report that parameter: '" + reply + "'");
    }
    return parse_double(value);
}

std::map<std::string, double> Client::get_all() {
    const std::string reply = send_command("GET ALL", "GET");
    check_ok(reply, "GET");
    std::map<std::string, double> out;
    for (const auto& entry : parse_get(reply)) {
        out[entry.first] = parse_double(entry.second);
    }
    return out;
}

void Client::set(const std::string& param, double value) {
    // ⚠️ key=value with no space — MC1 rejects `SET key value`.
    check_ok(send_command("SET " + param + "=" + fmt_value(value), "SET"), "SET");
}

// ── Cached state ─────────────────────────────────────────────────────────

std::optional<std::string> Client::fault() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return fault_;
}

std::uint64_t Client::dropped_lines() const { return dropped_lines_.load(); }
std::uint64_t Client::dropped_frames() const { return dropped_frames_.load(); }

}  // namespace orcp
