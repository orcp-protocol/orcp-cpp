// Typed representations of ORCP v1.2 responses and push events.
//
// Deliberately mirrors orcp-python's models.py field for field, so the two
// libraries read as a pair. Where Python uses Optional[T], this uses
// std::optional<T> — and for the same reason: absent and zero are different
// answers, and collapsing them is the bug these types exist to prevent.
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>

namespace orcp {

/// Extra fields a device sent that this library does not model, preserved
/// verbatim. ORCP requires clients to ignore unrecognised fields (§2.3); it
/// does not require them to discard the values, and a vendor field is often
/// exactly what a bring-up script needs.
using Extra = std::map<std::string, std::string>;

/// Response to INFO (ORCP v1.2 §4).
struct InfoResponse {
    std::string fw;                       ///< firmware version
    std::string hw;                       ///< hardware identifier
    std::string proto;                    ///< protocol version, e.g. "ORCP/1.2"
    std::optional<int> level;             ///< declared conformance level (1/2/3)
    std::optional<std::string> vendor;
    std::optional<std::string> model;
    Extra extra;                          ///< e.g. bl=, uuid=, serial=
};

/// Response to STATUS (ORCP v1.2 §4).
struct StatusResponse {
    std::string preset;
    std::string mode;                     ///< IDLE / VELOCITY / OPEN_LOOP
    bool enabled = false;                 ///< en=
    std::optional<std::string> fault;     ///< nullopt when fault=OK
    bool estop = false;
    double target_l = 0.0;                ///< tl= (rad/s)
    double target_r = 0.0;                ///< tr=
    double vl = 0.0;                      ///< measured velocity (rad/s)
    double vr = 0.0;
    double dl = 0.0;                      ///< duty cycle (-1..1)
    double dr = 0.0;
    double duty_limit = 0.0;              ///< lim=
    double vbat = 0.0;                    ///< battery voltage (V)
    std::string battery;                  ///< band label or percentage

    // ── Vendor extensions ────────────────────────────────────────────────
    // Not ORCP. Both are nullopt when the device does not report the field.
    //
    // ⚠️ nullopt and 0 are DIFFERENT ANSWERS and must not be conflated:
    // !hold.has_value() means the controller has no position-hold feature,
    // while *hold == 0 means it has one and is not currently holding. Code
    // that reads a missing field as "not holding" reads a controller that
    // CANNOT hold as one that simply is not holding right now.
    std::optional<bool> coast;            ///< coast= — rolling to a parking brake
    std::optional<int> hold;              ///< 0 not holding · 1 holding ·
                                          ///< 2 ended by fault or timeout
    Extra extra;

    /// True only while actively holding position (hold=1).
    bool is_holding() const { return hold.has_value() && *hold == 1; }

    /// True when a hold ended on a fault or the thermal timeout (hold=2).
    ///
    /// ⚠️ This is the state worth alerting a human about: the robot was under
    /// active position control — possibly on a gradient — and is not any more.
    bool hold_broken() const { return hold.has_value() && *hold == 2; }
};

/// Response to PRESET (ORCP v1.2 §4).
///
/// ⚠️ `hb_required` is the field worth having, and the reason this type exists
/// at all. §9 makes heartbeat monitoring an independent safety feature that a
/// preset MAY require, and the controller "declares this per preset via the
/// `hb_required` field rather than it being implied by the preset being full".
/// Guessing from the preset NAME gets this wrong in both directions: a Level 1
/// full preset reports `hb_required=0` and needs none, while a vendor preset
/// may require one under any name. Guessing wrong in the second direction cuts
/// the motors mid-drive.
struct PresetResponse {
    std::string name;
    std::optional<int> timeout_ms;        ///< command timeout for this preset
    std::optional<bool> enable_required;  ///< whether ENABLE is needed first
    std::optional<bool> hb_required;      ///< whether a heartbeat is required
    std::optional<double> duty_limit;     ///< lim= for this preset
    Extra extra;

    /// True only when the controller explicitly said a heartbeat is required.
    ///
    /// ⚠️ nullopt means the controller did not declare the field, which is not
    /// the same as declaring 0. Use needs_heartbeat_or_unknown() where the safe
    /// reading of silence is to send one anyway.
    bool needs_heartbeat() const { return hb_required.has_value() && *hb_required; }

    /// True when a heartbeat is required OR the controller did not say.
    ///
    /// 📋 Sending an unnecessary heartbeat costs a few bytes per interval;
    /// failing to send a required one stops the robot. Where the cost of being
    /// wrong is that lopsided, silence should be read as the expensive answer.
    bool needs_heartbeat_or_unknown() const {
        return !hb_required.has_value() || *hb_required;
    }
};

/// Telemetry from a `! STREAM` push message (ORCP v1.2 §4, §6.1).
struct StreamData {
    double target_l = 0.0;                ///< tl=
    double target_r = 0.0;                ///< tr=
    double vl = 0.0;
    double vr = 0.0;
    double dl = 0.0;
    double dr = 0.0;
    double vbat = 0.0;
    std::string battery;

    // Standard as of ORCP v1.2 §4, and optional there.
    //
    // ⚠️ nullopt means the controller does not report counts at all — v1.2
    // requires a controller configured kin.counts_per_rev=0 to omit them —
    // whereas 0 is a real count. `if (d.el)` is a bug; `if (d.el.has_value())`
    // is meant.
    //
    // ⚠️ int64_t, not int32_t, although MC1 truncates to 32 bits on the wire.
    // The width here is the CLIENT's accumulator, and a client is required to
    // tolerate a wrap at an implementation-defined magnitude: it must unwrap
    // the device's narrow counter into something wider of its own.
    std::optional<std::int64_t> el;       ///< cumulative encoder count, left
    std::optional<std::int64_t> er;       ///< cumulative encoder count, right
    Extra extra;
};

/// A `! WARN <type> [field=value …]` push message (ORCP v1.2 §6.2).
struct WarnEvent {
    std::string type;                     ///< e.g. "BATT", "AUX5V"
    Extra fields;
};

/// A `! FAULT <fault_code>` push message (ORCP v1.2 §6.3).
struct FaultEvent {
    std::string code;
};

}  // namespace orcp
