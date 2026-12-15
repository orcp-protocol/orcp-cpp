// Byte transport for ORCP: USB serial, TCP socket, and an in-memory mock.
//
// Mirrors orcp-python's transport.py. The Python version leans on pyserial's
// serial_for_url() to cover both USB and TCP; there is no such library here and
// adding one would break the no-third-party-dependency rule, so both are opened
// by hand. That turns out to cost very little: on POSIX a serial port and a
// socket are both file descriptors, so once opened they are read identically
// and the line buffering below is written once rather than twice.
//
// ⚠️ The line buffering is REQUIRED FOR CORRECTNESS. See readline().
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace orcp {

/// Cap on unparsed received bytes.
///
/// Generous next to the longest real line — ORCP §2.2 caps commands at 256
/// bytes, and a `GET ALL` response is about 1.5 kB on a 63-key device — while
/// still bounding a device that never sends a newline at all.
inline constexpr std::size_t kRxMax = 65536;

/// A line-oriented byte transport.
///
/// Implementations deal in whole lines. A caller never sees a partial one, and
/// a timeout always means "no COMPLETE line yet" — see SerialTransport for why
/// that distinction is not merely tidy.
class Transport {
public:
    virtual ~Transport() = default;

    Transport(const Transport&) = delete;
    Transport& operator=(const Transport&) = delete;

    /// Open the link. Throws ConnectionError if it cannot be opened.
    virtual void connect() = 0;

    /// Close the link. Safe to call when already disconnected.
    virtual void disconnect() = 0;

    /// Send one line; the newline terminator is added here.
    /// @throws ConnectionError if not connected or the write fails.
    virtual void send(const std::string& line) = 0;

    /// Return one complete line, newline stripped.
    /// @throws TimeoutError if no complete line arrives within `timeout`.
    /// @throws ConnectionError if not connected or the link drops.
    virtual std::string readline(double timeout = 2.0) = 0;

    virtual bool is_connected() const = 0;

protected:
    Transport() = default;
};

/// Transport over USB serial or a TCP socket.
///
/// `url` is either a device path (`/dev/tty.usbmodem1234`) or `socket://host:port`
/// — the same two forms orcp-python accepts, so a port string copied from one
/// library's configuration works in the other.
class SerialTransport : public Transport {
public:
    explicit SerialTransport(std::string url, unsigned baudrate = 115200);
    ~SerialTransport() override;

    void connect() override;
    void disconnect() override;
    void send(const std::string& line) override;

    /// Return one complete line, or throw TimeoutError if none arrives.
    ///
    /// ⚠️ **The buffering here is required for correctness, not speed.** The
    /// obvious implementation — read whatever has arrived when the timeout
    /// expires and return it — hands back a PARTIAL line. The client's reader
    /// thread polls with a short timeout while a device is streaming telemetry,
    /// so a push message gets split mid-line, and the second half does not
    /// start with `!`: it is taken for a command response and handed to
    /// whichever command is waiting. orcp-python hit exactly this against the
    /// simulator with `STREAM ON` and a 0.1 s poll:
    ///
    ///     ORCPError: Unexpected response: 'ttery=94% t=15764 el=0 er=0'
    ///
    /// — the tail of `! STREAM … battery=94% …`, split inside "battery". It is
    /// timing-dependent, so it survives light testing and gets worse with
    /// latency: worst over WiFi, on a real robot, under streaming load.
    ///
    /// Holding the remainder in `rx_` makes a timeout mean "no COMPLETE line
    /// yet", which is what every caller already assumes it means.
    std::string readline(double timeout = 2.0) override;

    bool is_connected() const override;

    /// True when the URL names a TCP socket rather than a serial device.
    static bool is_socket_url(const std::string& url);

private:
    void open_serial();
    void open_socket();
    void drain_input();

    std::string url_;
    unsigned baudrate_;
    int fd_ = -1;
    std::vector<char> rx_;
    mutable std::mutex write_mutex_;
};

/// In-memory transport for unit tests — no hardware, no sockets, no threads.
///
/// 📋 This is what makes the client testable at all. The parser can be tested
/// against captured text, but anything involving request/response ordering,
/// timeouts or heartbeats needs something that behaves like a device, and a
/// real device makes those tests slow, flaky and dependent on hardware being
/// plugged in.
class MockTransport : public Transport {
public:
    MockTransport() = default;

    void connect() override;
    void disconnect() override;
    void send(const std::string& line) override;

    /// Return the next queued line.
    ///
    /// ⚠️ **A queued `OK`/`ERR` reply is withheld until a command has been
    /// sent.** A real device does not answer before it is asked, and a reply
    /// that arrives unsolicited cannot be the answer to the next question —
    /// passing it on desynchronises the link, so the client discards it. A mock
    /// that replied early would make every test race that behaviour instead of
    /// exercising it.
    ///
    /// Push messages and line noise are delivered immediately: those genuinely
    /// do arrive unsolicited, and the tests that queue them depend on it.
    std::string readline(double timeout = 2.0) override;

    bool is_connected() const override;

    /// Enqueue a line for a later readline().
    void queue_response(const std::string& line);

    /// Every line sent so far, in order.
    std::vector<std::string> sent() const;

    /// Number of queued lines not yet consumed.
    std::size_t pending() const;

private:
    mutable std::mutex mutex_;
    bool connected_ = false;
    std::deque<std::string> responses_;
    std::vector<std::string> sent_;
    int outstanding_ = 0;
};

}  // namespace orcp
