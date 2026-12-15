// Parser tests, against lines captured from real devices wherever possible.
//
// The MC1 lines here were taken off board MC1-2638-00005 running FW 1.20.2,
// and the simulator lines from orcp-sim 0.4.0. ⚠️ The two order their fields
// differently and MC1 leads with t= — which is exactly why the parser must not
// care about order, and why both are represented here.
#include <algorithm>
#include <string>

#include "check.hpp"
#include "orcp/exceptions.hpp"
#include "orcp/parser.hpp"

using namespace orcp;

// ── parse_kv ─────────────────────────────────────────────────────────────

TEST(kv_parses_dotted_keys_and_quoted_values) {
    const auto kv = parse_kv(R"(pid.kp=0.08 msg="value out of range: kin.max_v" n=3)");
    CHECK_EQ(kv.at("pid.kp"), std::string("0.08"));
    CHECK_EQ(kv.at("msg"), std::string("value out of range: kin.max_v"));
    CHECK_EQ(kv.at("n"), std::string("3"));
    CHECK_EQ(kv.size(), std::size_t(3));
}

TEST(kv_keeps_an_empty_value_as_empty_not_absent) {
    // ORCP §2.2 requires an implementation to REJECT an empty value, so a
    // client must be able to tell "sent, empty" from "not sent".
    const auto kv = parse_kv("kp= next=1");
    CHECK(kv.count("kp") == 1);
    CHECK_EQ(kv.at("kp"), std::string(""));
}

// ── check_ok ─────────────────────────────────────────────────────────────

TEST(check_ok_throws_command_error_with_code_and_message) {
    bool caught = false;
    try {
        check_ok(R"ORCP(ERR code=BAD_VAL msg="rate out of range (1-50)")ORCP");
    } catch (const CommandError& e) {
        caught = true;
        CHECK_EQ(e.code(), std::string("BAD_VAL"));
        CHECK_EQ(e.message(), std::string("rate out of range (1-50)"));
    }
    CHECK(caught);
}

TEST(check_ok_accepts_a_bare_ok) {
    check_ok("OK");                       // must not throw
    check_ok("OK PONG t=128586", "PONG");
}

TEST(check_ok_rejects_a_reply_for_a_different_command) {
    // The reader thread can hand back a stale response; catching it here beats
    // parsing an INFO line into a plausible-looking StatusResponse.
    CHECK_THROWS(Error, check_ok("OK INFO fw=1.20.2", "STATUS"));
}

TEST(check_ok_rejects_a_line_that_is_neither_ok_nor_err) {
    CHECK_THROWS(Error, check_ok("! STREAM vl=1.0"));
    CHECK_THROWS(Error, check_ok("garbage"));
}

// ── INFO ─────────────────────────────────────────────────────────────────

TEST(info_from_a_real_mc1) {
    const auto r = parse_info(
        "OK INFO fw=1.20.2 bl=1.4.0 hw=MC1 proto=ORCP/1.2 level=2 "
        "uuid=6706393157706550066CFF48 build=v1.20.0-56-gab5194a serial=MC1-2638-00005");
    CHECK_EQ(r.fw, std::string("1.20.2"));
    CHECK_EQ(r.hw, std::string("MC1"));
    CHECK_EQ(r.proto, std::string("ORCP/1.2"));
    CHECK(r.level.has_value() && *r.level == 2);
    CHECK(!r.vendor.has_value());          // MC1 sends no vendor/model
    // Unmodelled fields are preserved, not dropped.
    CHECK_EQ(r.extra.at("serial"), std::string("MC1-2638-00005"));
    CHECK_EQ(r.extra.at("bl"), std::string("1.4.0"));
}

TEST(info_level_absent_or_unreadable_stays_unset) {
    CHECK(!parse_info("OK INFO fw=1.1.0 hw=ORCP-SIM proto=ORCP/1.2").level.has_value());
    // A level we cannot read is NOT level 0.
    CHECK(!parse_info("OK INFO fw=1 hw=X proto=ORCP/1.2 level=two").level.has_value());
}

// ── STATUS ───────────────────────────────────────────────────────────────

TEST(status_absent_vendor_fields_stay_unset) {
    // ⚠️ The distinction this library exists to protect: a controller with no
    // hold feature must not look like one that simply is not holding.
    const auto s = parse_status(
        "OK STATUS preset=SLOW mode=IDLE en=0 fault=OK estop=0 tl=0.000 tr=0.000 "
        "vl=0.000 vr=0.000 dl=0.000 dr=0.000 lim=0.300 vbat=11.824 battery=HIGH");
    CHECK(!s.hold.has_value());
    CHECK(!s.coast.has_value());
    CHECK(!s.is_holding());
    CHECK(!s.hold_broken());
    CHECK(!s.fault.has_value());           // fault=OK means no fault
    CHECK_EQ(s.preset, std::string("SLOW"));
}

TEST(status_hold_zero_is_not_the_same_as_absent) {
    const auto s = parse_status("OK STATUS preset=SLOW mode=IDLE en=1 fault=OK hold=0 coast=0");
    CHECK(s.hold.has_value());
    CHECK_EQ(*s.hold, 0);
    CHECK(!s.is_holding());
    CHECK(s.coast.has_value() && *s.coast == false);
}

TEST(status_hold_two_is_the_one_to_alert_on) {
    const auto s = parse_status("OK STATUS preset=NORMAL mode=IDLE en=1 fault=OK hold=2");
    CHECK(s.hold_broken());
    CHECK(!s.is_holding());
}

TEST(status_fault_is_reported_as_a_code) {
    const auto s = parse_status("OK STATUS preset=SLOW mode=IDLE en=0 fault=ESTOP estop=1");
    CHECK(s.fault.has_value() && *s.fault == "ESTOP");
    CHECK(s.estop);
}

// ── CAPS ─────────────────────────────────────────────────────────────────

TEST(caps_from_a_real_mc1) {
    const auto c = parse_caps(
        "OK CAPS cmd=PING,INFO,CAPS,BOOTLOADER,CMD_VEL,WHEEL,STOP,ENC,STATUS,PRESET,"
        "ENABLE,HB,STREAM,GET,SET,SAVE,LOAD,DEFAULTS,SERIAL");
    CHECK_EQ(c.size(), std::size_t(19));
    CHECK(std::find(c.begin(), c.end(), "WHEEL") != c.end());
    CHECK(std::find(c.begin(), c.end(), "PID") == c.end());   // MC1 omits it
}

TEST(caps_empty_yields_no_entries_not_one_empty_string) {
    CHECK_EQ(parse_caps("OK CAPS cmd=").size(), std::size_t(0));
    CHECK_EQ(parse_caps("OK CAPS").size(), std::size_t(0));
}

// ── STREAM push, and el/er ───────────────────────────────────────────────

TEST(stream_from_a_real_mc1_carries_el_er) {
    const auto p = parse_push(
        "! STREAM t=28161 vl=0.000 vr=0.000 dl=0.000 dr=0.000 tl=0.000 tr=0.000 "
        "el=0 er=0 vbat=11.823 il=0.000 ir=0.000 aux5v_v=5.041 aux5v_i=0.016 mcu_temp=27");
    CHECK(p.has_value());
    const auto* d = std::get_if<StreamData>(&*p);
    CHECK(d != nullptr);
    if (!d) return;
    // ⚠️ 0 is a REAL count. has_value(), not truthiness.
    CHECK(d->el.has_value() && *d->el == 0);
    CHECK(d->er.has_value() && *d->er == 0);
    CHECK_EQ(d->vbat, 11.823);
    CHECK_EQ(d->extra.at("mcu_temp"), std::string("27"));   // MC1 vendor field
    CHECK_EQ(d->extra.count("el"), std::size_t(0));         // typed, not extra
}

TEST(stream_without_el_er_leaves_them_unset) {
    // A controller configured kin.counts_per_rev=0 MUST NOT emit them
    // (v1.2 §4) — verified on MC1-2638-00005, which omits them entirely.
    const auto p = parse_push(
        "! STREAM t=18621 vl=0.000 vr=0.000 dl=0.000 dr=0.000 tl=0.000 tr=0.000 "
        "vbat=11.825 il=0.000 ir=0.000");
    const auto* d = std::get_if<StreamData>(&*p);
    CHECK(d != nullptr);
    if (d) {
        CHECK(!d->el.has_value());
        CHECK(!d->er.has_value());
    }
}

TEST(stream_el_er_are_signed) {
    // An arbitrary origin means a wheel turning backwards reports below it.
    const auto p = parse_push("! STREAM vl=1.0 vr=1.0 el=-18421 er=2147483647 vbat=12.4");
    const auto* d = std::get_if<StreamData>(&*p);
    CHECK(d != nullptr);
    if (d) {
        CHECK(d->el.has_value() && *d->el == -18421);
        CHECK(d->er.has_value() && *d->er == 2147483647);
    }
}

TEST(stream_field_order_does_not_matter) {
    // MC1 leads with t= and puts tl/tr after dl/dr; the simulator trails with
    // t= and leads with tl/tr. Same data, different order.
    const auto sim = parse_push(
        "! STREAM tl=5.000 tr=5.000 vl=4.987 vr=5.012 dl=0.142 dr=0.143 "
        "el=18421 er=18447 vbat=12.44 battery=HIGH");
    const auto* d = std::get_if<StreamData>(&*sim);
    CHECK(d != nullptr);
    if (d) {
        CHECK_EQ(d->target_l, 5.0);
        CHECK_EQ(d->vr, 5.012);
        CHECK(d->el.has_value() && *d->el == 18421);
        CHECK_EQ(d->battery, std::string("HIGH"));
    }
}

TEST(stream_survives_a_32_bit_wrap) {
    // ⚠️ MC1 truncates its int64_t encoder totals through a 32-bit cast, so a
    // long run wraps from INT32_MAX to INT32_MIN on the wire. v1.2 §4 makes
    // that conformant, so the parser MUST carry both ends faithfully into
    // int64_t rather than saturating or overflowing. Detecting the wrap and
    // accumulating is the CLIENT's job — the parser must not lose the evidence
    // it needs to do it.
    const auto before = parse_push("! STREAM vl=1.0 vr=1.0 el=2147483647 er=2147483647 vbat=12.4");
    const auto after  = parse_push("! STREAM vl=1.0 vr=1.0 el=-2147483648 er=-2147483648 vbat=12.4");
    const auto* b = std::get_if<StreamData>(&*before);
    const auto* a = std::get_if<StreamData>(&*after);
    CHECK(b != nullptr && a != nullptr);
    if (!b || !a) return;
    CHECK(b->el.has_value() && *b->el == 2147483647LL);
    CHECK(a->el.has_value() && *a->el == -2147483648LL);

    // The naive difference is the whole problem: one count forward reads as
    // nearly -2^32. A client that trusted it would see the robot teleport.
    CHECK_EQ(*a->el - *b->el, -4294967295LL);

    // A simulator sends unbounded integers, so the parser must not assume the
    // 32-bit range it has to tolerate.
    const auto wide = parse_push("! STREAM vl=1.0 vr=1.0 el=9007199254740993 er=0 vbat=12.4");
    const auto* w = std::get_if<StreamData>(&*wide);
    CHECK(w != nullptr);
    if (w) CHECK(w->el.has_value() && *w->el == 9007199254740993LL);
}

TEST(parse_int_accepts_the_decimal_form_v12_permits) {
    // ⭐ ORCP v1.2 §2.3 lets a controller render an integer-typed field in
    // decimal form. MC1 does precisely this for every CONFIG value, so a
    // controller doing it for el= is conformant and must not read as "absent".
    CHECK(parse_int(std::string("18421.000000")).value_or(-1) == 18421);
    CHECK(parse_int(std::string("-5.000")).value_or(0) == -5);
    // A genuine fraction is not an integer, however it is written.
    CHECK(!parse_int(std::string("18421.5")).has_value());
    CHECK(!parse_int(std::string("banana")).has_value());
    CHECK(!parse_int(std::nullopt).has_value());
}

// ── WARN / FAULT pushes ──────────────────────────────────────────────────

TEST(warn_carries_type_and_fields) {
    const auto p = parse_push("! WARN BATT level=LOW vbat=10.1");
    const auto* w = std::get_if<WarnEvent>(&*p);
    CHECK(w != nullptr);
    if (w) {
        CHECK_EQ(w->type, std::string("BATT"));
        CHECK_EQ(w->fields.at("vbat"), std::string("10.1"));
    }
}

TEST(fault_carries_the_code) {
    const auto p = parse_push("! FAULT ENCODER_STALL");
    const auto* f = std::get_if<FaultEvent>(&*p);
    CHECK(f != nullptr);
    if (f) CHECK_EQ(f->code, std::string("ENCODER_STALL"));
}

TEST(an_unknown_push_type_is_ignored_not_an_error) {
    // §2.3: a client must tolerate what it does not recognise, so a future
    // push type cannot break a client that predates it.
    CHECK(!parse_push("! IMU ax=0.1 ay=0.2").has_value());
    CHECK(!parse_push("!").has_value());
}

// ── hold_refusal ─────────────────────────────────────────────────────────

TEST(hold_refusal_detected_inside_a_successful_stop) {
    const auto r = hold_refusal("OK STOP mode=BRAKE hold=refused reason=NOT_ENABLED");
    CHECK(r.has_value() && *r == "NOT_ENABLED");
}

TEST(hold_refusal_absent_on_an_ordinary_stop) {
    CHECK(!hold_refusal("OK STOP mode=BRAKE").has_value());
    CHECK(!hold_refusal("OK STOP mode=BRAKE hold=1").has_value());
}

TEST(hold_refusal_without_a_reason_is_still_a_refusal) {
    const auto r = hold_refusal("OK STOP mode=BRAKE hold=refused");
    CHECK(r.has_value() && *r == "UNKNOWN");
}

// ── GET ──────────────────────────────────────────────────────────────────

TEST(get_returns_values_unconverted) {
    // ⚠️ MC1 reports every config value to six decimal places, integers
    // included — conformant under §2.3. Converting in the parser would have
    // to guess the field's type; the caller knows it.
    const auto kv = parse_get("OK GET kin.counts_per_rev=2249.000000");
    CHECK_EQ(kv.at("kin.counts_per_rev"), std::string("2249.000000"));
    CHECK(parse_int(lookup(kv, "kin.counts_per_rev")).value_or(-1) == 2249);
    CHECK_EQ(parse_double(lookup(kv, "kin.counts_per_rev")), 2249.0);
}

TEST(get_all_returns_every_pair) {
    const auto kv = parse_get("OK GET pid.kp=0.050 batt.hyst_v=0.200 hb.timeout_ms=500.000");
    CHECK_EQ(kv.size(), std::size_t(3));
    CHECK_EQ(parse_double(lookup(kv, "pid.kp")), 0.05);
}

// ── PRESET ───────────────────────────────────────────────────────────────

TEST(preset_reports_what_the_controller_declared) {
    const auto r = parse_preset(
        "OK PRESET name=NORMAL timeout_ms=250 enable_required=1 hb_required=1 duty_limit=1.000");
    CHECK_EQ(r.name, std::string("NORMAL"));
    CHECK(r.timeout_ms.has_value() && *r.timeout_ms == 250);
    CHECK(r.enable_required.has_value() && *r.enable_required);
    CHECK(r.hb_required.has_value() && *r.hb_required);
    CHECK(r.duty_limit.has_value() && *r.duty_limit == 1.0);
    CHECK(r.needs_heartbeat());
}

TEST(a_preset_that_needs_no_heartbeat_says_so) {
    // ⚠️ A Level 1 FULL preset reports hb_required=0 (§9). Inferring "full
    // preset, therefore heartbeat" would send traffic the controller ignores —
    // and inferring it the other way round is what stops a robot.
    const auto r = parse_preset(
        "OK PRESET name=NORMAL timeout_ms=0 enable_required=1 hb_required=0 duty_limit=1.000");
    CHECK(r.hb_required.has_value() && !*r.hb_required);
    CHECK(!r.needs_heartbeat());
    CHECK(!r.needs_heartbeat_or_unknown());
}

TEST(an_undeclared_heartbeat_requirement_is_absent_not_false) {
    // ⚠️ The distinction that matters: a controller that said nothing is not a
    // controller that said no.
    const auto r = parse_preset("OK PRESET name=SLOW");
    CHECK_EQ(r.name, std::string("SLOW"));
    CHECK(!r.hb_required.has_value());
    CHECK(!r.needs_heartbeat());
    CHECK(r.needs_heartbeat_or_unknown());
}

TEST(preset_accepts_a_vendor_preset_name) {
    const auto r = parse_preset("OK PRESET name=ACME_CREEP hb_required=1");
    CHECK_EQ(r.name, std::string("ACME_CREEP"));
    // A vendor preset may require a heartbeat too.
    CHECK(r.needs_heartbeat());
}

TEST(preset_keeps_unmodelled_fields) {
    const auto r = parse_preset("OK PRESET name=NORMAL hb_required=1 accel_limit=2.500");
    CHECK_EQ(r.extra.at("accel_limit"), std::string("2.500"));
}

TEST(preset_reads_the_duty_limit_under_either_spelling) {
    // §4 writes it duty_limit on PRESET and lim on STATUS.
    CHECK_EQ(*parse_preset("OK PRESET name=SLOW duty_limit=0.300").duty_limit, 0.3);
    CHECK_EQ(*parse_preset("OK PRESET name=SLOW lim=0.300").duty_limit, 0.3);
}

TEST(preset_tolerates_the_decimal_form_for_integer_fields) {
    // ⚠️ §2.3 again: a controller may render timeout_ms as 250.000000.
    const auto r = parse_preset("OK PRESET name=NORMAL timeout_ms=250.000000 hb_required=1");
    CHECK(r.timeout_ms.has_value() && *r.timeout_ms == 250);
}

int main() { return check::run_all(); }
