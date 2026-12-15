// Transport tests.
//
// The socket tests use a real loopback TCP server rather than a fake, because
// the bugs this layer exists to prevent are all about what the KERNEL hands
// back — a line split across two reads, a timeout that fires with a partial
// line buffered, EOF reported as a timeout. A mocked read() would be testing
// the mock.
//
// 📋 No threads needed: on TCP, connect() completes as soon as the kernel
// finishes the handshake into the listen backlog, so the test can connect
// first and accept afterwards, in order, with nothing racing.
#include <algorithm>
#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "check.hpp"
#include "orcp/exceptions.hpp"
#include "orcp/transport.hpp"

using namespace orcp;

namespace {

/// A loopback TCP listener that hands the test the server side of the link.
class LoopbackServer {
public:
    LoopbackServer() {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        const int one = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;                      // ephemeral: no port collisions
        ::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
        ::listen(listen_fd_, 1);
        socklen_t len = sizeof(addr);
        ::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len);
        port_ = ntohs(addr.sin_port);
    }

    ~LoopbackServer() {
        if (client_fd_ >= 0) ::close(client_fd_);
        if (listen_fd_ >= 0) ::close(listen_fd_);
    }

    LoopbackServer(const LoopbackServer&) = delete;
    LoopbackServer& operator=(const LoopbackServer&) = delete;

    std::string url() const {
        return "socket://127.0.0.1:" + std::to_string(port_);
    }

    void accept_one() { client_fd_ = ::accept(listen_fd_, nullptr, nullptr); }

    void write(const std::string& data) {
        ssize_t off = 0;
        while (off < static_cast<ssize_t>(data.size())) {
            const ssize_t n = ::write(client_fd_, data.data() + off,
                                      data.size() - static_cast<std::size_t>(off));
            if (n <= 0) break;
            off += n;
        }
    }

    void close_client() {
        if (client_fd_ >= 0) {
            ::close(client_fd_);
            client_fd_ = -1;
        }
    }

private:
    int listen_fd_ = -1;
    int client_fd_ = -1;
    unsigned short port_ = 0;
};

/// Give the kernel a moment to move loopback bytes across. Loopback delivery is
/// immediate in practice; this is only so a negative assertion ("nothing
/// complete has arrived yet") is not asserting on a scheduling accident.
void settle() { std::this_thread::sleep_for(std::chrono::milliseconds(50)); }

}  // namespace

// ── MockTransport ────────────────────────────────────────────────────────

TEST(mock_rejects_use_before_connect) {
    MockTransport t;
    CHECK(!t.is_connected());
    CHECK_THROWS(ConnectionError, t.send("PING"));
    CHECK_THROWS(ConnectionError, t.readline(0.01));
}

TEST(mock_records_what_was_sent_in_order) {
    MockTransport t;
    t.connect();
    t.send("PING");
    t.send("STATUS");
    const auto sent = t.sent();
    CHECK_EQ(sent.size(), std::size_t(2));
    CHECK_EQ(sent[0], std::string("PING"));
    CHECK_EQ(sent[1], std::string("STATUS"));
}

TEST(mock_withholds_a_reply_until_a_command_is_sent) {
    // ⚠️ A real device does not answer before it is asked. The client discards
    // anything that arrives before a command goes out, because such a line
    // cannot be the answer to the next question — a mock that replied early
    // would make every test race that behaviour instead of exercising it.
    MockTransport t;
    t.connect();
    t.queue_response("OK PONG t=1");
    CHECK_THROWS(TimeoutError, t.readline(0.05));   // nothing asked yet
    CHECK_EQ(t.pending(), std::size_t(1));          // still queued, not dropped

    t.send("PING");
    CHECK_EQ(t.readline(0.5), std::string("OK PONG t=1"));
    CHECK_EQ(t.pending(), std::size_t(0));
}

TEST(mock_delivers_a_push_without_any_command) {
    // Pushes genuinely do arrive unsolicited; the tests that queue them depend
    // on getting them straight back.
    MockTransport t;
    t.connect();
    t.queue_response("! STREAM vl=1.0 vr=1.0 el=10 er=10 vbat=12.4");
    CHECK_EQ(t.readline(0.5).rfind("! STREAM", 0), std::size_t(0));
}

TEST(mock_err_is_withheld_like_ok) {
    // ERR is a reply too. Treating only OK as one would let an error through
    // unsolicited, which is the harder case to debug of the two.
    MockTransport t;
    t.connect();
    t.queue_response("ERR code=BAD_CMD msg=\"unknown command: FLOOP\"");
    CHECK_THROWS(TimeoutError, t.readline(0.05));
    t.send("FLOOP");
    CHECK_EQ(t.readline(0.5).rfind("ERR", 0), std::size_t(0));
}

TEST(mock_one_command_releases_only_one_reply) {
    MockTransport t;
    t.connect();
    t.queue_response("OK PONG t=1");
    t.queue_response("OK PONG t=2");
    t.send("PING");
    CHECK_EQ(t.readline(0.5), std::string("OK PONG t=1"));
    CHECK_THROWS(TimeoutError, t.readline(0.05));   // second needs its own command
    t.send("PING");
    CHECK_EQ(t.readline(0.5), std::string("OK PONG t=2"));
}

TEST(mock_timeout_when_nothing_is_queued) {
    MockTransport t;
    t.connect();
    CHECK_THROWS(TimeoutError, t.readline(0.02));
}

// ── SerialTransport: URL handling ────────────────────────────────────────

TEST(socket_urls_are_recognised) {
    CHECK(SerialTransport::is_socket_url("socket://192.168.4.1:3333"));
    CHECK(!SerialTransport::is_socket_url("/dev/tty.usbmodem1234"));
    CHECK(!SerialTransport::is_socket_url("/dev/ttyACM0"));
    // Not a prefix match anywhere but the start.
    CHECK(!SerialTransport::is_socket_url("/dev/socket://nope"));
}

TEST(a_socket_url_without_a_port_is_rejected) {
    SerialTransport t("socket://192.168.4.1");
    CHECK_THROWS(ConnectionError, t.connect());
    CHECK(!t.is_connected());
}

TEST(a_socket_url_without_a_host_is_rejected) {
    SerialTransport t("socket://:3333");
    CHECK_THROWS(ConnectionError, t.connect());
}

TEST(a_missing_serial_device_is_a_connection_error) {
    SerialTransport t("/dev/tty.orcp-does-not-exist");
    CHECK_THROWS(ConnectionError, t.connect());
    CHECK(!t.is_connected());
}

TEST(an_unsupported_baud_rate_is_rejected) {
    // ⚠️ Caught at connect() rather than silently misconfiguring the port. A
    // baud rate that is not a Bxxx constant would otherwise leave the port at
    // whatever it was, and the device then reads as line noise.
    SerialTransport t("/dev/tty.orcp-does-not-exist", 123456);
    CHECK_THROWS(ConnectionError, t.connect());
}

TEST(sending_before_connect_is_a_connection_error) {
    SerialTransport t("socket://127.0.0.1:1");
    CHECK_THROWS(ConnectionError, t.send("PING"));
    CHECK_THROWS(ConnectionError, t.readline(0.01));
}

// ── SerialTransport: real socket behaviour ───────────────────────────────

TEST(socket_round_trip_sends_and_receives_a_line) {
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    CHECK(t.is_connected());

    t.send("PING");
    server.write("OK PONG t=1234\n");
    CHECK_EQ(t.readline(1.0), std::string("OK PONG t=1234"));

    t.disconnect();
    CHECK(!t.is_connected());
}

TEST(the_newline_terminator_is_added_by_send) {
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    t.send("STATUS");
    // Read it back from the server side exactly as the device would see it.
    server.write("OK\n");
    CHECK_EQ(t.readline(1.0), std::string("OK"));
}

TEST(a_line_split_across_two_reads_is_reassembled) {
    // ⭐ THE REGRESSION THIS LAYER EXISTS TO PREVENT.
    //
    // orcp-python returned whatever bytes were available when its timeout
    // expired, including a partial line. Under `STREAM ON` with a short poll a
    // push got split mid-line, and the tail — which does not start with `!` —
    // was taken for a command response:
    //
    //     ORCPError: Unexpected response: 'ttery=94% t=15764 el=0 er=0'
    //
    // So: a timeout with a partial line buffered must TIME OUT, and the line
    // must arrive whole once the rest lands.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();

    server.write("! STREAM tl=1.000 tr=1.000 vl=0.998 vr=1.002 bat");
    settle();
    CHECK_THROWS(TimeoutError, t.readline(0.1));    // partial: not a line yet

    server.write("tery=94% t=15764 el=0 er=0\n");
    CHECK_EQ(t.readline(1.0),
             std::string("! STREAM tl=1.000 tr=1.000 vl=0.998 vr=1.002 "
                         "battery=94% t=15764 el=0 er=0"));
}

TEST(a_partial_line_survives_repeated_timeouts) {
    // The reader thread polls in a loop, so the partial must survive many
    // expired timeouts, not just one.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();

    server.write("OK STAT");
    settle();
    for (int i = 0; i < 5; ++i) CHECK_THROWS(TimeoutError, t.readline(0.02));
    server.write("US preset=SLOW en=1\n");
    CHECK_EQ(t.readline(1.0), std::string("OK STATUS preset=SLOW en=1"));
}

TEST(several_lines_in_one_chunk_come_back_one_at_a_time) {
    // A burst of telemetry arrives as a single read. Each line must be handed
    // over separately, and without a trip through the kernel for the ones
    // already buffered.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();

    server.write("! STREAM vl=1.0 vr=1.0 vbat=12.4\n"
                 "! WARN BATT level=LOW vbat=10.100\n"
                 "! FAULT ENCODER_STALL\n");
    CHECK_EQ(t.readline(1.0), std::string("! STREAM vl=1.0 vr=1.0 vbat=12.4"));
    CHECK_EQ(t.readline(1.0), std::string("! WARN BATT level=LOW vbat=10.100"));
    CHECK_EQ(t.readline(1.0), std::string("! FAULT ENCODER_STALL"));
    CHECK_THROWS(TimeoutError, t.readline(0.02));
}

TEST(a_crlf_terminator_does_not_ride_into_the_last_field) {
    // ⚠️ A device may send CRLF. An unstripped CR ends up inside the last
    // value, so `el=0\r` parses as a count of 0 only by luck of strtoll and
    // compares unequal to "0" as a string.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    server.write("OK STATUS preset=SLOW en=1\r\n");
    const std::string line = t.readline(1.0);
    CHECK_EQ(line, std::string("OK STATUS preset=SLOW en=1"));
    CHECK(line.find('\r') == std::string::npos);
}

TEST(an_empty_line_is_returned_not_skipped) {
    // A bare newline is a real thing on the wire. Returning it lets the client
    // decide to ignore it; swallowing it here would hide line noise.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    server.write("\nOK\n");
    CHECK_EQ(t.readline(1.0), std::string(""));
    CHECK_EQ(t.readline(1.0), std::string("OK"));
}

TEST(eof_is_a_connection_error_not_a_timeout) {
    // ⚠️ Reporting a closed link as a timeout sends a caller hunting a slow
    // device. The robot being unplugged and the robot being slow need different
    // responses, so they must not arrive as the same exception.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    server.close_client();
    CHECK_THROWS(ConnectionError, t.readline(1.0));
}

TEST(buffered_lines_are_still_delivered_after_the_peer_closes) {
    // The close must not discard bytes already received — a device that sends
    // its last response and then drops the link has still answered.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    server.write("OK STOP mode=BRAKE\n");
    settle();
    server.close_client();
    CHECK_EQ(t.readline(1.0), std::string("OK STOP mode=BRAKE"));
    CHECK_THROWS(ConnectionError, t.readline(0.5));   // then the EOF
}

TEST(the_receive_buffer_is_bounded) {
    // ⚠️ A device emitting no newline at all must not grow the buffer without
    // limit. The oldest bytes are dropped, so a line completing AFTER the cap
    // is reached still arrives — truncated, but the link keeps working rather
    // than consuming memory until it is killed.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();

    const std::string filler(8192, 'x');
    for (int i = 0; i < 12; ++i) {       // 96 kB, past the 64 kB cap
        server.write(filler);
        settle();
        CHECK_THROWS(TimeoutError, t.readline(0.02));
    }
    server.write("\nOK PONG t=1\n");
    const std::string junk = t.readline(1.0);
    CHECK(junk.size() <= kRxMax);        // bounded, not 96 kB
    CHECK_EQ(t.readline(1.0), std::string("OK PONG t=1"));   // link still usable
}

TEST(disconnect_then_reconnect_starts_clean) {
    // ⚠️ Stale bytes from a previous session are the hazard here. A WiFi bridge
    // keeps its link to the robot open across host connections, so a fresh
    // client can be handed the tail of someone else's session — and if it forms
    // a complete `ERR …` line it looks like a valid response and goes to the
    // first command that asks. Observed on hardware as `PRESET SLOW` answering
    // `ERR BAD_ARG: missing w=<rad/s>`, which is CMD_VEL's error.
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    server.write("ERR code=BAD_ARG msg=\"missing w=<rad/s>\"\n");
    settle();
    t.disconnect();

    LoopbackServer server2;
    SerialTransport t2(server2.url());
    t2.connect();
    server2.accept_one();
    t2.send("PRESET SLOW");
    server2.write("OK PRESET name=SLOW\n");
    // Must be THIS session's answer, not the previous session's error.
    CHECK_EQ(t2.readline(1.0), std::string("OK PRESET name=SLOW"));
}

TEST(connect_is_idempotent) {
    LoopbackServer server;
    SerialTransport t(server.url());
    t.connect();
    server.accept_one();
    t.connect();                    // second call is a no-op, not a leak
    CHECK(t.is_connected());
    t.disconnect();
    t.disconnect();                 // and disconnect is safe twice
    CHECK(!t.is_connected());
}

int main() { return check::run_all(); }
