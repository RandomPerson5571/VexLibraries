#pragma once

// Numeric validation helpers for configuration values and hardware reading collections.

#include <cmath>

namespace guantrain {
// Rejects zero, negative values, infinities and NaN without modifying the input.
inline bool positiveFinite(double value) { return std::isfinite(value) && value > 0; }

// Empty ranges pass: callers expecting hardware readings must also check size.
template <typename Range>
bool allFinite(const Range& values) {
    for (double value : values) if (!std::isfinite(value)) return false;
    return true;
}

// Same empty-range convention as allFinite; useful for dimensions and limits
// that must be strictly positive as well as finite.
template <typename Range>
bool allPositiveFinite(const Range& values) {
    for (double value : values) if (!positiveFinite(value)) return false;
    return true;
}
} // namespace guantrain
