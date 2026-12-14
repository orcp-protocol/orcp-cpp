// A test harness in sixty lines, so the library keeps its "no third-party
// dependency" promise all the way through the build. GoogleTest would be
// nicer to read; it would also mean anyone building orcp-cpp fetches a
// framework to run four hundred lines of assertions.
#pragma once

#include <cstdio>
#include <exception>
#include <functional>
#include <sstream>
#include <string>
#include <vector>

namespace check {

inline int failures = 0;
inline int checks = 0;
inline std::string current_case;

inline void fail(const std::string& what, int line) {
    ++failures;
    std::printf("  FAIL  %s:%d  %s\n", current_case.c_str(), line, what.c_str());
}

template <typename A, typename B>
void equal(const A& got, const B& want, const char* expr, int line) {
    ++checks;
    if (!(got == want)) {
        std::ostringstream o;
        o << expr << "\n          got:  " << got << "\n          want: " << want;
        fail(o.str(), line);
    }
}

inline void is_true(bool v, const char* expr, int line) {
    ++checks;
    if (!v) fail(std::string(expr) + " was false", line);
}

#define CHECK_EQ(got, want) ::check::equal((got), (want), #got " == " #want, __LINE__)
#define CHECK(expr)         ::check::is_true((expr), #expr, __LINE__)

/// Assert that `body` throws E, and hand the caught exception to `inspect`.
#define CHECK_THROWS(E, body)                                                 \
    do {                                                                      \
        ++::check::checks;                                                    \
        bool threw = false;                                                   \
        try { body; }                                                         \
        catch (const E&) { threw = true; }                                    \
        catch (const std::exception& e) {                                     \
            ::check::fail(std::string("threw the wrong type: ") + e.what(),   \
                          __LINE__);                                          \
            threw = true;                                                     \
        }                                                                     \
        if (!threw) ::check::fail(#body " did not throw " #E, __LINE__);      \
    } while (0)

struct Case {
    std::string name;
    std::function<void()> body;
};

inline std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

struct Register {
    Register(const std::string& name, std::function<void()> body) {
        registry().push_back({name, std::move(body)});
    }
};

#define TEST(name)                                                            \
    static void name();                                                       \
    static ::check::Register reg_##name(#name, name);                         \
    static void name()

inline int run_all() {
    for (auto& c : registry()) {
        current_case = c.name;
        try {
            c.body();
        } catch (const std::exception& e) {
            fail(std::string("uncaught exception: ") + e.what(), 0);
        }
    }
    std::printf("\n  %d checks in %zu cases, %d failed\n",
                checks, registry().size(), failures);
    return failures == 0 ? 0 : 1;
}

}  // namespace check
