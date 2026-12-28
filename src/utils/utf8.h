/** @file
 * @brief Canonical UTF-8 validation and Unicode scalar counting without allocation.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace gatekeeper::client_detail {

/// Validate canonical UTF-8 and optionally return its Unicode scalar-value count.
/// The output is written only after the entire input has been validated.
/// @param text Borrowed bytes; no normalization or allocation is performed.
/// @param codepoint_count Optional output, left unchanged when validation fails.
/// @return True only for canonical encodings of Unicode scalar values.
inline bool scan_utf8(std::string_view text, std::size_t *codepoint_count = nullptr) {
    std::size_t i = 0;
    std::size_t count = 0;
    while (i < text.size()) {
        const auto lead = static_cast<unsigned char>(text[i]);
        const std::size_t width = lead < 0x80             ? 1
                                  : (lead & 0xe0) == 0xc0 ? 2
                                  : (lead & 0xf0) == 0xe0 ? 3
                                  : (lead & 0xf8) == 0xf0 ? 4
                                                          : 0;
        if (width == 0 || i + width > text.size())
            return false;
        std::uint32_t codepoint = lead & (width == 1   ? 0x7fU
                                          : width == 2 ? 0x1fU
                                          : width == 3 ? 0x0fU
                                                       : 0x07U);
        for (std::size_t j = 1; j < width; ++j) {
            const auto continuation = static_cast<unsigned char>(text[i + j]);
            if ((continuation & 0xc0U) != 0x80U)
                return false;
            codepoint = (codepoint << 6U) | (continuation & 0x3fU);
        }
        if ((width == 2 && codepoint < 0x80U) || (width == 3 && codepoint < 0x800U) ||
            (width == 4 && codepoint < 0x10000U) || codepoint > 0x10ffffU ||
            (codepoint >= 0xd800U && codepoint <= 0xdfffU))
            return false;
        i += width;
        ++count;
    }
    if (codepoint_count)
        *codepoint_count = count;
    return true;
}

/// Validate without requesting a scalar count; preserves scan_utf8 rejection behavior.
inline bool valid_utf8(std::string_view text) {
    return scan_utf8(text);
}

} // namespace gatekeeper::client_detail
