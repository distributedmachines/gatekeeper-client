/** @file
 * @brief Range-checked narrowing of signed integers to int64.
 */
#pragma once

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

/// @brief Private client helpers. The server has its own copies in gatekeeper::utils::detail; the
/// namespaces differ so that linking both never merges two versions of one inline function.
namespace gatekeeper::client_detail {

/// Narrow a signed integer without losing range.
/// @tparam Wide Signed integer type, including wider implementation integer types.
/// @param value Value to preserve exactly.
/// @param name Non-null diagnostic label used in an overflow exception.
/// @throws std::overflow_error If value is outside signed int64.
template <typename Wide> std::int64_t checked_narrow_int64(Wide value, const char *name) {
    static_assert(std::numeric_limits<Wide>::is_integer && std::numeric_limits<Wide>::is_signed,
                  "checked_narrow_int64 requires a signed integer type");
    if constexpr (std::numeric_limits<Wide>::digits > std::numeric_limits<std::int64_t>::digits) {
        if (value < static_cast<Wide>(std::numeric_limits<std::int64_t>::min()) ||
            value > static_cast<Wide>(std::numeric_limits<std::int64_t>::max()))
            throw std::overflow_error(std::string(name) + " exceeds int64");
    }
    return static_cast<std::int64_t>(value);
}

} // namespace gatekeeper::client_detail
