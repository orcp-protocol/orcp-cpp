// Exceptions and standard error codes, mirroring orcp-python's exceptions.py.
#pragma once

#include <stdexcept>
#include <string>

namespace orcp {

/// Standard ORCP v1.2 error codes (§2.6). Implementations MAY define more, so
/// never treat an unrecognised code as impossible — compare, don't switch.
namespace error_code {
inline constexpr const char* BAD_CMD         = "BAD_CMD";
inline constexpr const char* BAD_ARG         = "BAD_ARG";
inline constexpr const char* BAD_VAL         = "BAD_VAL";
inline constexpr const char* TOO_LONG        = "TOO_LONG";
inline constexpr const char* NOT_ENABLED     = "NOT_ENABLED";
inline constexpr const char* ESTOP           = "ESTOP";
inline constexpr const char* LOWBATT         = "LOWBATT";
inline constexpr const char* HEARTBEAT       = "HEARTBEAT";
inline constexpr const char* TIMEOUT         = "TIMEOUT";
inline constexpr const char* NO_FEEDBACK     = "NO_FEEDBACK";
inline constexpr const char* BUSY            = "BUSY";
inline constexpr const char* CONFIG_CONFLICT = "CONFIG_CONFLICT";
inline constexpr const char* FLASH_ERR       = "FLASH_ERR";
}  // namespace error_code

/// Base for every error this library raises.
class Error : public std::runtime_error {
public:
    explicit Error(const std::string& what) : std::runtime_error(what) {}
};

/// The controller returned an `ERR` response.
class CommandError : public Error {
public:
    CommandError(std::string code, std::string message)
        : Error(code + ": " + message),
          code_(std::move(code)),
          message_(std::move(message)) {}

    const std::string& code() const noexcept { return code_; }
    const std::string& message() const noexcept { return message_; }

private:
    std::string code_;
    std::string message_;
};

/// The transport could not connect, or lost the connection.
class ConnectionError : public Error {
public:
    explicit ConnectionError(const std::string& what) : Error(what) {}
};

/// A command received no response in time.
class TimeoutError : public Error {
public:
    explicit TimeoutError(const std::string& what) : Error(what) {}
};

/// A controller declined a requested position hold.
///
/// ⚠️ **The stop still happened.** This says the *hold* did not engage, not
/// that the robot is still moving.
///
/// ⚠️ **It is not a wire error.** ORCP §STOP requires STOP to be accepted
/// regardless of safety state — it never fails — so a controller reports a
/// declined hold as `OK STOP … hold=refused reason=<CODE>`, not as `ERR`.
/// The library throws so that calling code cannot quietly carry on believing
/// the robot is holding position when nothing is holding it. The protocol
/// keeps its guarantee; the library keeps you honest.
///
/// `reason()` is the controller's code — commonly `NOT_ENABLED`,
/// `NO_ENCODERS` or `UNSUPPORTED` — but vendors MAY define others, so treat an
/// unrecognised value as a refusal rather than assuming it is not one.
class HoldRefused : public Error {
public:
    explicit HoldRefused(std::string reason)
        : Error("hold refused: " + reason), reason_(std::move(reason)) {}

    const std::string& reason() const noexcept { return reason_; }

private:
    std::string reason_;
};

}  // namespace orcp
