// Parse ORCP v1.2 protocol lines into typed objects.
//
// Mirrors orcp-python's parser.py in semantics, but not in signature. Python's
// parse_response() returns Any and leans on the caller knowing what it asked
// for; C++ cannot, and faking it with a big variant would push that same guess
// onto every call site. Instead the ERR check is separated from the typed
// parse, so a caller states what it expects and gets it:
//
//     check_ok(line, "STATUS");          // throws CommandError on ERR
//     StatusResponse st = parse_status(line);
//
// Everything below is pure: no I/O, no device, no threads. That is what makes
// it testable against captured lines, which is how the awkward cases — a
// missing el=, a six-decimal integer, a quoted msg= — get covered at all.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "orcp/models.hpp"

namespace orcp {

/// Parsed `key=value` pairs. Keys may contain dots (`pid.kp=0.08`); values may
/// be double-quoted, which is how `msg="…"` carries spaces.
using KeyValues = std::map<std::string, std::string>;

/// Split a line's `key=value` pairs, honouring quoted values.
KeyValues parse_kv(const std::string& text);

/// Throw if `line` is an `ERR` response; return normally if it is `OK`.
///
/// When `expected_command` is non-empty the command keyword is checked too, so
/// a reply that arrived against the wrong request is caught at the boundary
/// rather than silently parsed into a plausible-looking object.
///
/// @throws CommandError on `ERR code=… msg="…"`.
/// @throws Error if the line is neither `OK` nor `ERR`, or echoes a different
///         command.
void check_ok(const std::string& line, const std::string& expected_command = "");

/// Parse `OK INFO …`. Call check_ok() first.
InfoResponse parse_info(const std::string& line);

/// Parse `OK STATUS …`. Call check_ok() first.
StatusResponse parse_status(const std::string& line);

/// Parse an `OK PRESET …` response.
PresetResponse parse_preset(const std::string& line);

/// Parse `OK CAPS cmd=A,B,C` into the command names (ORCP v1.2 §4).
///
/// An absent or empty `cmd=` yields an empty vector rather than one empty
/// string, so the result is usable as a plain membership test.
///
/// ⚠️ Presence and absence are not equally trustworthy. v1.2 requires an
/// implementation to list every STANDARD command it supports, so a standard
/// name's absence means unsupported — but a VENDOR command may be supported
/// and left unadvertised, so absence proves nothing about those.
std::vector<std::string> parse_caps(const std::string& line);

/// Parse `OK GET <param>=<value> …` into its pairs, values unconverted.
///
/// ⚠️ Values stay as strings on purpose. ORCP v1.2 §2.3 lets an implementation
/// render any numeric field in either integer or decimal form regardless of
/// the field's declared type — MC1 reports every configuration value to six
/// decimal places, so an `int`-typed parameter reads back as `1000.000000`.
/// Converting here would have to guess; parse_double()/parse_int() let the
/// caller decide, since only the caller knows which parameter it asked for.
KeyValues parse_get(const std::string& line);

/// The refusal reason from an `OK STOP … hold=refused reason=X` line, or
/// nullopt if the line is not a refused hold.
///
/// Lives here rather than in the client because it is a protocol detail: a
/// declined hold is reported inside a SUCCESSFUL response, since §STOP forbids
/// STOP from failing.
std::optional<std::string> hold_refusal(const std::string& line);

/// A decoded push message.
using Push = std::variant<StreamData, WarnEvent, FaultEvent>;

/// Parse a push message (a line starting with `!`); nullopt if unrecognised.
///
/// Unrecognised is not an error: §2.3 requires clients to tolerate fields and
/// messages they do not know, and a future protocol version adding a push type
/// must not break a client that predates it.
std::optional<Push> parse_push(const std::string& line);

// ── Field helpers ────────────────────────────────────────────────────────
// Exposed because callers of parse_get() need exactly these semantics, and a
// caller rolling its own std::stod is how the absent-versus-zero distinction
// gets lost.

/// Parse a floating-point value; `fallback` when absent or unparseable.
double parse_double(const std::optional<std::string>& value, double fallback = 0.0);

/// Parse an integer value, preserving absent as nullopt.
///
/// ⚠️ Absent must NOT collapse to 0. For `hold=`, 0 means "has the feature,
/// not holding" and absent means "no such feature". For `el=`, 0 is a real
/// encoder count and absent means the controller reports no counts at all.
///
/// ⭐ Accepts an integral value written in decimal form (`18421.000000`), which
/// §2.3 explicitly permits a controller to send for an integer-typed field. It
/// rejects a genuinely fractional value, which is not an integer by any
/// reading. orcp-python >= 0.3.1 agrees on every form; 0.3.0 and earlier used a
/// bare int() and read `18421.000000` as absent.
std::optional<std::int64_t> parse_int(const std::optional<std::string>& value);

/// Parse a 0/1 field, preserving absent as nullopt (see parse_int()).
std::optional<bool> parse_bool(const std::optional<std::string>& value);

/// Look a key up in a KeyValues map, returning nullopt when absent.
std::optional<std::string> lookup(const KeyValues& kv, const std::string& key);

}  // namespace orcp
