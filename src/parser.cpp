#include "orcp/parser.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <set>

#include "orcp/exceptions.hpp"

namespace orcp {
namespace {

// Field names handled explicitly, so anything else lands in `extra`.
// These mirror orcp-python's _INFO_KNOWN / _STATUS_KNOWN / _STREAM_KNOWN.
const std::set<std::string> kInfoKnown = {
    "fw", "hw", "proto", "level", "vendor", "model"};

const std::set<std::string> kStatusKnown = {
    "preset", "mode", "en", "fault", "estop", "tl", "tr",
    "vl", "vr", "dl", "dr", "lim", "vbat", "battery",
    // Vendor extensions promoted to typed fields; absent on devices that do
    // not implement them, which is why the models default to nullopt.
    "coast", "hold"};

const std::set<std::string> kPresetKnown = {
    "name", "timeout_ms", "enable_required", "hb_required", "duty_limit", "lim"};
const std::set<std::string> kStreamKnown = {
    "tl", "tr", "vl", "vr", "dl", "dr", "vbat", "battery",
    // Standard as of ORCP v1.2 §4. Optional: a controller with
    // kin.counts_per_rev=0 MUST NOT emit them, so the typed fields stay
    // nullopt rather than 0 — 0 is a real count.
    "el", "er"};

bool is_space(char c) {
    return std::isspace(static_cast<unsigned char>(c)) != 0;
}

std::string trim(const std::string& s) {
    auto b = s.begin();
    auto e = s.end();
    while (b != e && is_space(*b)) ++b;
    while (e != b && is_space(*(e - 1))) --e;
    return std::string(b, e);
}

/// Split on whitespace into at most `limit` pieces; the last keeps its spaces.
/// Equivalent to Python's str.split(None, limit - 1).
std::vector<std::string> split_n(const std::string& s, std::size_t limit) {
    std::vector<std::string> out;
    std::size_t i = 0;
    const std::size_t n = s.size();
    while (i < n) {
        while (i < n && is_space(s[i])) ++i;
        if (i >= n) break;
        if (out.size() + 1 == limit) {       // last piece: take the remainder
            out.push_back(trim(s.substr(i)));
            return out;
        }
        std::size_t start = i;
        while (i < n && !is_space(s[i])) ++i;
        out.push_back(s.substr(start, i - start));
    }
    return out;
}

bool is_key_char(char c) {
    return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_' || c == '.';
}

Extra extra_from(const KeyValues& kv, const std::set<std::string>& known) {
    Extra out;
    for (const auto& [k, v] : kv) {
        if (known.count(k) == 0) out.emplace(k, v);
    }
    return out;
}

}  // namespace

KeyValues parse_kv(const std::string& text) {
    // Hand-rolled rather than std::regex, which is notoriously slow and would
    // run on every streamed line at up to 50 Hz. Mirrors the Python regex
    // ([\w.]+)=(?:"([^"]*)"|(\S*)) exactly, including that an unterminated
    // quote swallows the rest of the line.
    KeyValues out;
    std::size_t i = 0;
    const std::size_t n = text.size();
    while (i < n) {
        while (i < n && !is_key_char(text[i])) ++i;
        const std::size_t key_start = i;
        while (i < n && is_key_char(text[i])) ++i;
        if (i >= n || text[i] != '=' || i == key_start) continue;
        std::string key = text.substr(key_start, i - key_start);
        ++i;                                  // skip '='
        std::string value;
        if (i < n && text[i] == '"') {
            ++i;
            const std::size_t vs = i;
            while (i < n && text[i] != '"') ++i;
            value = text.substr(vs, i - vs);
            if (i < n) ++i;                   // closing quote
        } else {
            const std::size_t vs = i;
            while (i < n && !is_space(text[i])) ++i;
            value = text.substr(vs, i - vs);
        }
        out[key] = value;                     // last wins, as in Python
    }
    return out;
}

std::optional<std::string> lookup(const KeyValues& kv, const std::string& key) {
    auto it = kv.find(key);
    if (it == kv.end()) return std::nullopt;
    return it->second;
}

double parse_double(const std::optional<std::string>& value, double fallback) {
    if (!value || value->empty()) return fallback;
    char* end = nullptr;
    const double d = std::strtod(value->c_str(), &end);
    if (end == value->c_str() || *end != '\0') return fallback;
    return d;
}

std::optional<std::int64_t> parse_int(const std::optional<std::string>& value) {
    if (!value || value->empty()) return std::nullopt;
    const std::string& s = *value;
    char* end = nullptr;
    const long long n = std::strtoll(s.c_str(), &end, 10);
    if (end == s.c_str()) return std::nullopt;        // no digits at all
    if (*end == '\0') return static_cast<std::int64_t>(n);

    // ORCP v1.2 §2.3: a response MAY render an integer-typed field in decimal
    // form, so "18421.000000" is a conformant way to send 18421. Accept it
    // when the fractional part is all zeros; reject a real fraction, which is
    // not an integer however it is written.
    if (*end != '.') return std::nullopt;
    for (const char* p = end + 1; *p != '\0'; ++p) {
        if (*p != '0') return std::nullopt;
    }
    return static_cast<std::int64_t>(n);
}

std::optional<bool> parse_bool(const std::optional<std::string>& value) {
    if (!value) return std::nullopt;
    return *value == "1";
}

void check_ok(const std::string& line, const std::string& expected_command) {
    const std::string t = trim(line);
    if (t.rfind("ERR", 0) == 0) {
        const KeyValues kv = parse_kv(t);
        const auto code = lookup(kv, "code");
        const auto msg = lookup(kv, "msg");
        throw CommandError(code.value_or("UNKNOWN"), msg.value_or(""));
    }
    if (t.rfind("OK", 0) != 0) {
        throw Error("Unexpected response: '" + t + "'");
    }
    if (!expected_command.empty()) {
        const auto parts = split_n(t, 3);
        // "OK" alone is a valid acknowledgement in v1.2 §2.3; only complain
        // when a command keyword is present AND disagrees.
        if (parts.size() >= 2 && parts[1] != expected_command) {
            throw Error("Expected 'OK " + expected_command + "', got: '" + t + "'");
        }
    }
}

InfoResponse parse_info(const std::string& line) {
    const auto parts = split_n(trim(line), 3);
    const KeyValues kv = parts.size() > 2 ? parse_kv(parts[2]) : KeyValues{};

    InfoResponse r;
    r.fw = lookup(kv, "fw").value_or("");
    r.hw = lookup(kv, "hw").value_or("");
    r.proto = lookup(kv, "proto").value_or("");
    if (const auto lvl = lookup(kv, "level")) {
        // Python guards with str.isdigit(), so a non-numeric level becomes
        // None rather than 0 — a controller declaring a level we cannot read
        // is not a controller declaring Level 0.
        const bool all_digits = !lvl->empty() &&
            std::all_of(lvl->begin(), lvl->end(),
                        [](char c) { return std::isdigit(static_cast<unsigned char>(c)) != 0; });
        if (all_digits) r.level = static_cast<int>(std::strtol(lvl->c_str(), nullptr, 10));
    }
    r.vendor = lookup(kv, "vendor");
    r.model = lookup(kv, "model");
    r.extra = extra_from(kv, kInfoKnown);
    return r;
}

PresetResponse parse_preset(const std::string& line) {
    const auto parts = split_n(trim(line), 3);
    const KeyValues kv = parts.size() > 2 ? parse_kv(parts[2]) : KeyValues{};

    PresetResponse r;
    r.name = lookup(kv, "name").value_or("");
    if (const auto t = parse_int(lookup(kv, "timeout_ms"))) {
        r.timeout_ms = static_cast<int>(*t);
    }
    r.enable_required = parse_bool(lookup(kv, "enable_required"));
    r.hb_required = parse_bool(lookup(kv, "hb_required"));
    // §4 shows this as duty_limit on PRESET and lim on STATUS; accept either
    // rather than silently reporting no limit because of the spelling.
    if (const auto d = lookup(kv, "duty_limit")) {
        r.duty_limit = parse_double(d);
    } else if (const auto l = lookup(kv, "lim")) {
        r.duty_limit = parse_double(l);
    }
    r.extra = extra_from(kv, kPresetKnown);
    return r;
}

StatusResponse parse_status(const std::string& line) {
    const auto parts = split_n(trim(line), 3);
    const KeyValues kv = parts.size() > 2 ? parse_kv(parts[2]) : KeyValues{};

    StatusResponse s;
    s.preset = lookup(kv, "preset").value_or("");
    s.mode = lookup(kv, "mode").value_or("");
    s.enabled = lookup(kv, "en").value_or("0") == "1";
    const std::string fault = lookup(kv, "fault").value_or("OK");
    if (fault != "OK") s.fault = fault;
    s.estop = lookup(kv, "estop").value_or("0") == "1";
    s.target_l = parse_double(lookup(kv, "tl"));
    s.target_r = parse_double(lookup(kv, "tr"));
    s.vl = parse_double(lookup(kv, "vl"));
    s.vr = parse_double(lookup(kv, "vr"));
    s.dl = parse_double(lookup(kv, "dl"));
    s.dr = parse_double(lookup(kv, "dr"));
    s.duty_limit = parse_double(lookup(kv, "lim"));
    s.vbat = parse_double(lookup(kv, "vbat"));
    s.battery = lookup(kv, "battery").value_or("");
    s.coast = parse_bool(lookup(kv, "coast"));
    if (const auto h = parse_int(lookup(kv, "hold"))) s.hold = static_cast<int>(*h);
    s.extra = extra_from(kv, kStatusKnown);
    return s;
}

std::vector<std::string> parse_caps(const std::string& line) {
    const auto parts = split_n(trim(line), 3);
    const KeyValues kv = parts.size() > 2 ? parse_kv(parts[2]) : KeyValues{};
    const std::string raw = lookup(kv, "cmd").value_or("");

    std::vector<std::string> out;
    std::size_t start = 0;
    while (start <= raw.size()) {
        const std::size_t comma = raw.find(',', start);
        const std::string piece = raw.substr(
            start, comma == std::string::npos ? std::string::npos : comma - start);
        if (!piece.empty()) out.push_back(piece);
        if (comma == std::string::npos) break;
        start = comma + 1;
    }
    return out;
}

KeyValues parse_get(const std::string& line) {
    const auto parts = split_n(trim(line), 3);
    return parts.size() > 2 ? parse_kv(parts[2]) : KeyValues{};
}

std::optional<std::string> hold_refusal(const std::string& line) {
    const KeyValues kv = parse_kv(line);
    const auto hold = lookup(kv, "hold");
    if (!hold || *hold != "refused") return std::nullopt;
    return lookup(kv, "reason").value_or("UNKNOWN");
}

std::optional<Push> parse_push(const std::string& line) {
    const auto parts = split_n(trim(line), 3);
    if (parts.size() < 2) return std::nullopt;
    const std::string& type = parts[1];
    const std::string rest = parts.size() > 2 ? parts[2] : "";

    if (type == "STREAM") {
        const KeyValues kv = parse_kv(rest);
        StreamData d;
        d.target_l = parse_double(lookup(kv, "tl"));
        d.target_r = parse_double(lookup(kv, "tr"));
        d.vl = parse_double(lookup(kv, "vl"));
        d.vr = parse_double(lookup(kv, "vr"));
        d.dl = parse_double(lookup(kv, "dl"));
        d.dr = parse_double(lookup(kv, "dr"));
        d.vbat = parse_double(lookup(kv, "vbat"));
        d.battery = lookup(kv, "battery").value_or("");
        d.el = parse_int(lookup(kv, "el"));
        d.er = parse_int(lookup(kv, "er"));
        d.extra = extra_from(kv, kStreamKnown);
        return Push{d};
    }
    if (type == "WARN") {
        const auto sub = split_n(rest, 2);
        WarnEvent w;
        w.type = sub.empty() ? "" : sub[0];
        if (sub.size() > 1) {
            const KeyValues kv = parse_kv(sub[1]);
            w.fields = Extra(kv.begin(), kv.end());
        }
        return Push{w};
    }
    if (type == "FAULT") {
        const auto sub = split_n(rest, 2);
        FaultEvent f;
        f.code = sub.empty() ? "" : sub[0];
        return Push{f};
    }
    return std::nullopt;
}

}  // namespace orcp
