#include "orcp/transport.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include "orcp/exceptions.hpp"

namespace orcp {
namespace {

/// Monotonic seconds. ⚠️ Steady, not system: a clock step mid-command must not
/// turn a 2 s timeout into an hour or into an instant failure.
double now_seconds() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::string errno_message(const std::string& context) {
    return context + ": " + std::strerror(errno);
}

/// Map a numeric baud rate to its termios constant.
///
/// ⚠️ On POSIX a baud rate is an opaque Bxxx constant, NOT the integer itself —
/// B115200 happens to be 17 on Linux and 115200 on macOS. Passing the integer
/// works by accident on macOS and silently misconfigures the port on Linux,
/// which then reads garbage at the wrong rate rather than failing outright.
speed_t baud_constant(unsigned baudrate) {
    switch (baudrate) {
        case 9600:    return B9600;
        case 19200:   return B19200;
        case 38400:   return B38400;
        case 57600:   return B57600;
        case 115200:  return B115200;
        case 230400:  return B230400;
#ifdef B460800
        case 460800:  return B460800;
#endif
#ifdef B921600
        case 921600:  return B921600;
#endif
        default:      return 0;
    }
}

}  // namespace

// ── SerialTransport ──────────────────────────────────────────────────────

SerialTransport::SerialTransport(std::string url, unsigned baudrate)
    : url_(std::move(url)), baudrate_(baudrate) {}

SerialTransport::~SerialTransport() {
    // Never throws: a destructor that threw during stack unwinding would
    // terminate, and a failed close has nothing useful to report anyway.
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialTransport::is_socket_url(const std::string& url) {
    return url.rfind("socket://", 0) == 0;
}

void SerialTransport::open_socket() {
    // socket://host:port
    const std::string rest = url_.substr(std::strlen("socket://"));
    const auto colon = rest.rfind(':');
    if (colon == std::string::npos || colon + 1 >= rest.size()) {
        throw ConnectionError("socket URL needs host:port — got '" + url_ + "'");
    }
    const std::string host = rest.substr(0, colon);
    const std::string port = rest.substr(colon + 1);
    if (host.empty()) {
        throw ConnectionError("socket URL needs a host — got '" + url_ + "'");
    }

    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;         // v4 or v6, whichever resolves
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* result = nullptr;
    const int rc = ::getaddrinfo(host.c_str(), port.c_str(), &hints, &result);
    if (rc != 0 || result == nullptr) {
        throw ConnectionError("cannot resolve '" + host + ":" + port + "': " +
                              ::gai_strerror(rc));
    }

    int sock = -1;
    std::string last_error = "no address succeeded";
    for (addrinfo* ai = result; ai != nullptr; ai = ai->ai_next) {
        sock = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (sock < 0) {
            last_error = errno_message("socket()");
            continue;
        }
        if (::connect(sock, ai->ai_addr, ai->ai_addrlen) == 0) break;
        last_error = errno_message("connect()");
        ::close(sock);
        sock = -1;
    }
    ::freeaddrinfo(result);

    if (sock < 0) {
        throw ConnectionError("cannot connect to '" + host + ":" + port + "': " +
                              last_error);
    }

    // ⚠️ Disable Nagle. ORCP is a request/response protocol of short lines, so
    // Nagle's coalescing delay adds up to 40 ms to every command for no gain —
    // and a control loop issuing one command per cycle pays it every cycle.
    const int one = 1;
    ::setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

    // ⚠️ Non-blocking, to match the serial path. ::socket() returns a BLOCKING
    // fd, and everything downstream assumes otherwise: drain_input() reads
    // until it would block, and send() recovers from a partial write by waiting
    // for EAGAIN. Without this, connect() hangs forever in the drain on a link
    // that is open and simply has nothing to say yet — which is the normal
    // case. readline() is unaffected either way, since poll() runs first, so
    // the omission hides from any test that only exercises reads.
    const int flags = ::fcntl(sock, F_GETFL, 0);
    if (flags < 0 || ::fcntl(sock, F_SETFL, flags | O_NONBLOCK) < 0) {
        const std::string msg = errno_message("cannot set O_NONBLOCK");
        ::close(sock);
        throw ConnectionError(msg);
    }

    fd_ = sock;
}

void SerialTransport::open_serial() {
    // O_NONBLOCK on open so a serial port with no carrier does not block here;
    // reads are driven by poll() regardless, so it stays set.
    const int fd = ::open(url_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        throw ConnectionError(errno_message("cannot open '" + url_ + "'"));
    }

    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        const std::string msg = errno_message("tcgetattr('" + url_ + "')");
        ::close(fd);
        throw ConnectionError(msg);
    }

    ::cfmakeraw(&tio);
    // The casts are for -Wconversion: these constants are int, while c_cflag
    // is an unsigned tcflag_t, so ~CRTSCTS changes signedness on the way in.
    tio.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);  // ignore modem lines, enable rx
    tio.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);        // no hardware flow control
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;                // non-blocking; poll() does the waiting

    const speed_t speed = baud_constant(baudrate_);
    if (speed == 0) {
        ::close(fd);
        throw ConnectionError("unsupported baud rate " + std::to_string(baudrate_));
    }
    if (::cfsetispeed(&tio, speed) != 0 || ::cfsetospeed(&tio, speed) != 0) {
        const std::string msg = errno_message("cfsetspeed");
        ::close(fd);
        throw ConnectionError(msg);
    }

    if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
        const std::string msg = errno_message("tcsetattr('" + url_ + "')");
        ::close(fd);
        throw ConnectionError(msg);
    }

    fd_ = fd;

    // ⚠️ Opening a USB CDC port asserts DTR, which resets the microcontroller.
    // Commands sent before it finishes booting are simply lost — and the
    // failure looks like an unresponsive device, not a timing problem. A socket
    // gets no such wait: a bridge does not reset the robot when a host
    // connects, and a 2 s stall on every connection would be felt.
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
}

void SerialTransport::connect() {
    if (fd_ >= 0) return;
    rx_.clear();

    if (is_socket_url(url_)) {
        open_socket();
    } else {
        open_serial();
    }

    // ⚠️ ALWAYS drain, socket included. A WiFi bridge keeps its link to the
    // robot open across host connections, so a freshly-connected client can be
    // handed bytes left over from the PREVIOUS session — and if those form a
    // complete `ERR …` line they look like a valid response and go to the first
    // command that asks.
    //
    // Observed on hardware via orcp-python: `PRESET SLOW` answering
    // `ERR BAD_ARG: missing w=<rad/s>` — CMD_VEL's error, from a session that
    // had already ended. That flush used to sit inside the USB branch, so
    // socket:// never got one. It belongs here, after both.
    drain_input();
}

void SerialTransport::drain_input() {
    if (fd_ < 0) return;
    if (!is_socket_url(url_)) {
        ::tcflush(fd_, TCIFLUSH);
    }
    // tcflush does not cover a socket, and on some drivers does not cover
    // everything already copied into the kernel's buffer either. Read until
    // empty; the fd is non-blocking, so this cannot stall.
    char scratch[1024];
    while (true) {
        const ssize_t n = ::read(fd_, scratch, sizeof(scratch));
        if (n <= 0) break;
    }
    rx_.clear();
}

void SerialTransport::disconnect() {
    std::lock_guard<std::mutex> lock(write_mutex_);
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    rx_.clear();
}

void SerialTransport::send(const std::string& line) {
    std::lock_guard<std::mutex> lock(write_mutex_);
    if (fd_ < 0) throw ConnectionError("Not connected");

    const std::string payload = line + "\n";
    std::size_t written = 0;
    while (written < payload.size()) {
        const ssize_t n = ::write(fd_, payload.data() + written, payload.size() - written);
        if (n > 0) {
            written += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            // ⚠️ A partial write must be finished, not abandoned. Half a
            // command left in the device's buffer makes the NEXT command
            // arrive glued to it, and the device rejects both. Wait for
            // writability and continue from where we stopped.
            pollfd pfd{fd_, POLLOUT, 0};
            if (::poll(&pfd, 1, 1000) <= 0) {
                throw ConnectionError("write timed out after " +
                                      std::to_string(written) + " of " +
                                      std::to_string(payload.size()) + " bytes");
            }
            continue;
        }
        throw ConnectionError(errno_message("write failed"));
    }
}

std::string SerialTransport::readline(double timeout) {
    if (fd_ < 0) throw ConnectionError("Not connected");

    const double deadline = now_seconds() + timeout;
    while (true) {
        // A complete line already buffered? Return it without touching the fd.
        const auto nl = std::find(rx_.begin(), rx_.end(), '\n');
        if (nl != rx_.end()) {
            std::string line(rx_.begin(), nl);
            rx_.erase(rx_.begin(), nl + 1);
            // Strip a trailing CR: a device may send CRLF, and the CR would
            // otherwise ride along into the last field's value.
            if (!line.empty() && line.back() == '\r') line.pop_back();
            return line;
        }

        const double remaining = deadline - now_seconds();
        if (remaining <= 0.0) throw TimeoutError("No data received");

        pollfd pfd{fd_, POLLIN, 0};
        const int ms = static_cast<int>(remaining * 1000.0) + 1;
        const int rc = ::poll(&pfd, 1, ms);
        if (rc < 0) {
            if (errno == EINTR) continue;   // a signal is not a failure
            throw ConnectionError(errno_message("poll failed"));
        }
        if (rc == 0) continue;              // re-check the deadline and loop

        if (pfd.revents & (POLLERR | POLLNVAL)) {
            throw ConnectionError("link error on '" + url_ + "'");
        }

        char buffer[4096];
        const ssize_t n = ::read(fd_, buffer, sizeof(buffer));
        if (n > 0) {
            rx_.insert(rx_.end(), buffer, buffer + n);
            // ⚠️ Bound the buffer. A device emitting no newline at all must not
            // grow this without limit; drop the OLDEST bytes, which are the
            // least likely to still be useful.
            if (rx_.size() > kRxMax) {
                rx_.erase(rx_.begin(),
                          rx_.begin() + static_cast<std::ptrdiff_t>(rx_.size() - kRxMax));
            }
            continue;
        }
        if (n == 0) {
            // EOF. On a socket the peer closed; on a serial port the device
            // went away (unplugged). Either way it is not a timeout, and
            // reporting it as one would send a caller hunting a slow device.
            if (pfd.revents & POLLHUP) {
                throw ConnectionError("link closed by peer on '" + url_ + "'");
            }
            throw ConnectionError("link closed on '" + url_ + "'");
        }
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
        throw ConnectionError(errno_message("read failed"));
    }
}

bool SerialTransport::is_connected() const {
    return fd_ >= 0;
}

// ── MockTransport ────────────────────────────────────────────────────────

void MockTransport::connect() {
    std::lock_guard<std::mutex> lock(mutex_);
    connected_ = true;
}

void MockTransport::disconnect() {
    std::lock_guard<std::mutex> lock(mutex_);
    connected_ = false;
}

void MockTransport::send(const std::string& line) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!connected_) throw ConnectionError("Not connected");
    sent_.push_back(line);
    ++outstanding_;
}

std::string MockTransport::readline(double timeout) {
    const double deadline = now_seconds() + timeout;
    while (true) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!connected_) throw ConnectionError("Not connected");
            if (!responses_.empty()) {
                const std::string& next = responses_.front();
                // Only a genuine OK/ERR reply consumes an outstanding command.
                // Pushes and line noise arrive whenever they like, which is the
                // whole point of the tests that queue them.
                const bool is_reply = next.rfind("OK", 0) == 0 || next.rfind("ERR", 0) == 0;
                if (!is_reply || outstanding_ > 0) {
                    if (is_reply) --outstanding_;
                    std::string line = std::move(responses_.front());
                    responses_.pop_front();
                    return line;
                }
            }
        }
        if (now_seconds() >= deadline) throw TimeoutError("No response queued");
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

bool MockTransport::is_connected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return connected_;
}

void MockTransport::queue_response(const std::string& line) {
    std::lock_guard<std::mutex> lock(mutex_);
    responses_.push_back(line);
}

std::vector<std::string> MockTransport::sent() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return sent_;
}

std::size_t MockTransport::pending() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return responses_.size();
}

}  // namespace orcp
