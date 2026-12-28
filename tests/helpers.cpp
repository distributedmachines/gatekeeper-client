/** @file
 * @brief Boundary checks for the client's private integer and UTF-8 helpers.
 */
#include "utils/checked_narrow.h"
#include "utils/utf8.h"

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

using namespace gatekeeper::client_detail;

/// @test wide signed integers narrow to int64 only when representable.
TEST_CASE("wide signed integers narrow to int64 only when representable") {
    using Wide = __int128_t;
    constexpr auto min = std::numeric_limits<std::int64_t>::min();
    constexpr auto max = std::numeric_limits<std::int64_t>::max();
    CHECK(checked_narrow_int64(static_cast<Wide>(min), "wide value") == min);
    CHECK(checked_narrow_int64(static_cast<Wide>(max), "wide value") == max);
    CHECK(checked_narrow_int64(std::int32_t{-1}, "small signed value") == -1);
    try {
        (void)checked_narrow_int64(static_cast<Wide>(min) - 1, "wide value");
        FAIL("expected lower int64 narrowing overflow");
    } catch (const std::overflow_error &error) {
        CHECK(std::string(error.what()) == "wide value exceeds int64");
    }
    try {
        (void)checked_narrow_int64(static_cast<Wide>(max) + 1, "wide value");
        FAIL("expected upper int64 narrowing overflow");
    } catch (const std::overflow_error &error) {
        CHECK(std::string(error.what()) == "wide value exceeds int64");
    }
}

/// @test UTF-8 scan validates canonical encodings and counts scalar values.
TEST_CASE("UTF-8 scan validates canonical encodings and counts scalar values") {
    const std::string valid = "A\xc3\xa9\xcf\x80\xf0\x9f\xa4\x96";
    std::size_t count = 99;
    CHECK(scan_utf8("", &count));
    CHECK(count == 0);
    CHECK(scan_utf8(valid, &count));
    CHECK(count == 4);

    const std::string malformed[] = {
        "\xc0\x80",         // overlong encoding
        "\xe2\x82",         // truncated code point
        "\xed\xa0\x80",     // UTF-16 surrogate
        "\xf4\x90\x80\x80", // above U+10FFFF
        "\x80",             // continuation without a lead byte
        "\xf5\x80\x80\x80"  // illegal leading byte
    };
    for (const auto &text : malformed) {
        count = 99;
        CHECK_FALSE(scan_utf8(text, &count));
        CHECK(count == 99); // invalid input never publishes a partial count
    }
}
