// Per-box stereo distance in plain C++: the same patch grid, thresholds, matching score (zero-mean normalised
// cross-correlation, OpenCV's TM_CCOEFF_NORMED) and sub-pixel fit as stereo_geom.box_disparity, with no library.
// All sums are integers, so the score is exact. On Arm cores with dot-product instructions (the RDK X5's
// Cortex-A55) the inner loop uses them directly: GCC 11 did not generate them from the plain loop.
// Build: tools/build_native.sh
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#ifdef __ARM_FEATURE_DOTPROD
#include <arm_neon.h>
#endif

namespace {
constexpr int MAX_HALF = 7;                 // 15 x 15 patches (the 16th column of the buffers stays zero)
constexpr int WIDE = 16;

double percentile(const std::vector<double>& v, double q) {           // numpy's default (linear)
    const double i = q * (v.size() - 1);
    const size_t a = static_cast<size_t>(i), b = std::min(a + 1, v.size() - 1);
    return v[a] + (v[b] - v[a]) * (i - a);
}

// numpy: np.unique(np.linspace(clip(c0), clip(c1), n).astype(int))
int centres(double c0, double c1, double lo, double hi, int n, int* out) {
    c0 = std::min(std::max(c0, lo), hi);
    c1 = std::min(std::max(c1, lo), hi);
    const double step = n > 1 ? (c1 - c0) / (n - 1) : 0.0;
    int count = 0;
    for (int k = 0; k < n; ++k) {
        const int c = static_cast<int>(k == n - 1 && n > 1 ? c1 : c0 + k * step);
        bool seen = false;
        for (int i = 0; i < count; ++i) seen = seen || out[i] == c;
        if (!seen) out[count++] = c;
    }
    std::sort(out, out + count);
    return count;
}
}  // namespace

// L, R: rectified grey images h x w with `stride` bytes per row. box: x0 y0 x1 y1. out: median disparity, IQR.
// Returns the number of patches used; out is valid only if it is >= 5. Returns -1 for arguments it cannot handle.
extern "C" int parallax_box_disparity(const uint8_t* L, const uint8_t* R, int h, int w, int stride, const double* box,
                                      int max_disp, int half, double min_std, double min_ncc, int grid, double* out) {
    if (half < 1 || half > MAX_HALF || grid < 1 || grid > 32 || max_disp < 1 || h < 2 * half + 2 || w < 2 * half + 3)
        return -1;
    const int side = 2 * half + 1, n = side * side;
    const double x0 = box[0], y0 = box[1], x1 = box[2], y1 = box[3];
    int vs[32], us[32];
    const int nv = centres(y0 + 0.2 * (y1 - y0), y1 - 0.2 * (y1 - y0), half, h - half - 2, grid, vs);
    const int nu = centres(x0 + 0.2 * (x1 - x0), x1 - 0.2 * (x1 - x0), half + 1, w - half - 2, grid, us);

    std::vector<double> ds;
    ds.reserve(nv * nu);
    std::vector<uint8_t> rows;                       // the right image's strip of one patch row, zero-padded
    std::vector<int32_t> col, col2;                  // per column: sum and sum of squares over the strip's rows
    std::vector<float> score;
    for (int iv = 0; iv < nv; ++iv) {
        const int v = vs[iv], top = v - half;
        const int left = std::max(0, us[0] - half - max_disp), right = us[nu - 1] + half + 1;   // [left, right)
        const int len = right - left, pitch = len + WIDE;
        rows.assign(static_cast<size_t>(pitch) * side, 0);
        col.assign(len, 0);
        col2.assign(len, 0);
        for (int y = 0; y < side; ++y) {
            uint8_t* dst = rows.data() + static_cast<size_t>(pitch) * y;
            std::memcpy(dst, R + static_cast<size_t>(stride) * (top + y) + left, len);
            for (int x = 0; x < len; ++x) {
                col[x] += dst[x];
                col2[x] += dst[x] * dst[x];
            }
        }
        for (int iu = 0; iu < nu; ++iu) {
            const int u = us[iu];
            alignas(16) uint8_t t[2 * MAX_HALF + 1][WIDE] = {};
            int64_t st = 0, stt = 0;
            for (int y = 0; y < side; ++y) {
                const uint8_t* src = L + static_cast<size_t>(stride) * (top + y) + (u - half);
                for (int x = 0; x < side; ++x) {
                    t[y][x] = src[x];
                    st += src[x];
                    stt += src[x] * src[x];
                }
            }
            const int64_t var_t = n * stt - st * st;                    // n^2 times the patch's variance
            if (var_t < min_std * min_std * n * n) continue;            // too plain to match
            const int a = std::max(0, u - half - max_disp);
            const int shifts = u - half - a + 1, first = a - left;
            score.resize(shifts);
            int64_t si = 0, sii = 0;
            for (int x = 0; x < side; ++x) {
                si += col[first + x];
                sii += col2[first + x];
            }
            for (int k = 0; k < shifts; ++k) {
                if (k) {
                    si += col[first + k + side - 1] - col[first + k - 1];
                    sii += col2[first + k + side - 1] - col2[first + k - 1];
                }
                const uint8_t* r0 = rows.data() + first + k;
#ifdef __ARM_FEATURE_DOTPROD
                uint32x4_t acc = vdupq_n_u32(0);                          // 16 multiply-adds per instruction
                for (int y = 0; y < side; ++y)
                    acc = vdotq_u32(acc, vld1q_u8(r0 + static_cast<size_t>(pitch) * y), vld1q_u8(t[y]));
                const uint32_t cross = vaddvq_u32(acc);                   // column 15 of t is 0
#else
                uint32_t cross = 0;
                for (int y = 0; y < side; ++y) {
                    const uint8_t* r = r0 + static_cast<size_t>(pitch) * y;
                    for (int x = 0; x < WIDE; ++x) cross += static_cast<uint32_t>(r[x] * t[y][x]);   // column 15 of t is 0
                }
#endif
                const int64_t var_i = n * sii - si * si;
                const double num = static_cast<double>(n * static_cast<int64_t>(cross) - si * st);
                score[k] = var_i > 0 ? static_cast<float>(num / std::sqrt(static_cast<double>(var_i) * static_cast<double>(var_t))) : 0.0f;
            }
            const int k = static_cast<int>(std::max_element(score.begin(), score.end()) - score.begin());
            if (score[k] < min_ncc || k == 0 || k == shifts - 1) continue;
            const float den = score[k - 1] - 2 * score[k] + score[k + 1];
            const double off = den < 0 ? 0.5 * (score[k - 1] - score[k + 1]) / den : 0.0;
            ds.push_back((u - half) - (a + k + off));
        }
    }
    const int used = static_cast<int>(ds.size());
    if (used >= 5) {
        std::sort(ds.begin(), ds.end());
        out[0] = percentile(ds, 0.5);
        out[1] = percentile(ds, 0.75) - percentile(ds, 0.25);
    }
    return used;
}
