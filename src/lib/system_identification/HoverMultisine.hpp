// Fixed profile generated from controls/multisine_profile.json.
// Regenerate with uv run multisine_profile.py --header <this path>; do not edit coefficients.
// Source SHA-256: 713a2398cf5fb7cae4b68e70918751036dcda97c347cd9e2b0cde0cacc8529a2
#pragma once
#include <cmath>
#include <mathlib/mathlib.h>

namespace hover_id
{
namespace multisine
{
static constexpr float frequencies[] {0.300000012f, 0.5f, 0.75f, 1.0f, 1.25f, 1.5f, 1.75f, 2.0f, 3.0f, 4.0f, 4.5f, 5.0f, 6.0f, 7.0f, 8.0f};
static constexpr float amplitudes[] {0.632455528f, 0.44721359f, 0.44721359f, 0.316227764f, 0.316227764f, 0.316227764f, 0.316227764f, 0.44721359f, 0.44721359f, 0.258198887f, 0.258198887f, 0.258198887f, 0.258198887f, 0.258198887f, 0.258198887f};
static constexpr float phases[] {-0.100719504f, -0.423961312f, -0.436474532f, -1.30218875f, 3.71559548f, 2.1363852f, 0.00317330449f, 3.5418489f, 0.880910099f, 3.78531146f, -0.104114823f, 2.49695635f, 3.53032947f, -0.864641666f, -0.546166599f};
static constexpr float normalization = 2.29090762f;
// Untapered unit-peak reference; the caller owns the common endpoint envelope.
inline float evaluate(float t)
{
    float value = 0.f;
    for (unsigned i = 0; i < sizeof(frequencies) / sizeof(frequencies[0]); ++i) {
        value += amplitudes[i] * sinf(2.f * M_PI_F * frequencies[i] * t + phases[i]);
    }
    return value / normalization;
}
} // namespace multisine
} // namespace hover_id
