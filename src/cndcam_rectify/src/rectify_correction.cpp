// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/rectify_correction.hpp"
#include "cndcam/rectify.hpp"
#include "cndcam/rectify_params.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace cndcam {
namespace {

void matmul3(const double* A, const double* B, double* out) {
    double r[9];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
    std::copy(r, r + 9, out);
}

bool fail(std::string* why, const std::string& text) {
    if (why) *why = text;
    return false;
}

// A host image as an 8-bit single-channel Mat, converted only when it is not one.
bool toGray(const ImageBuffer& b, cv::Mat& out) {
    if (b.empty()) return false;
    switch (b.format) {
        case PixelFormat::GRAY8:
            out = cv::Mat(b.height, b.width, CV_8UC1, const_cast<uint8_t*>(b.data),
                          static_cast<size_t>(b.stride));
            return true;
        case PixelFormat::BGR8:
        case PixelFormat::RGB8: {
            const cv::Mat c(b.height, b.width, CV_8UC3, const_cast<uint8_t*>(b.data),
                            static_cast<size_t>(b.stride));
            cv::cvtColor(c, out, b.format == PixelFormat::BGR8 ? cv::COLOR_BGR2GRAY : cv::COLOR_RGB2GRAY);
            return true;
        }
        case PixelFormat::YUYV: {
            const cv::Mat c(b.height, b.width, CV_8UC2, const_cast<uint8_t*>(b.data),
                            static_cast<size_t>(b.stride));
            cv::cvtColor(c, out, cv::COLOR_YUV2GRAY_YUYV);
            return true;
        }
        default:
            return false;
    }
}

// Sub-pixel offset of a peak from its neighbours, by a parabola through three.
double parabola(double a, double b, double c) {
    const double d = a - 2.0 * b + c;
    return std::fabs(d) < 1e-12 ? 0.0 : 0.5 * (a - c) / d;
}

// Best match of `tmpl` inside `area` (TM_CCOEFF_NORMED), with sub-pixel refinement.
bool bestMatch(const cv::Mat& area, const cv::Mat& tmpl, double& x, double& y, double& score) {
    if (area.cols < tmpl.cols || area.rows < tmpl.rows) return false;
    cv::Mat r;
    cv::matchTemplate(area, tmpl, r, cv::TM_CCOEFF_NORMED);
    cv::Point p;
    cv::minMaxLoc(r, nullptr, &score, nullptr, &p);
    x = p.x;
    y = p.y;
    if (p.x > 0 && p.x + 1 < r.cols)
        x += parabola(r.at<float>(p.y, p.x - 1), r.at<float>(p.y, p.x), r.at<float>(p.y, p.x + 1));
    if (p.y > 0 && p.y + 1 < r.rows)
        y += parabola(r.at<float>(p.y - 1, p.x), r.at<float>(p.y, p.x), r.at<float>(p.y + 1, p.x));
    return true;
}

struct Sample {
    double u, v;   // right-eye rectified point, focal lengths from the principal point
    double dv;     // left row minus right row, in focal lengths
};

// What one unit of each term moves a point's row by, to first order: a tilt
// (1 + v^2), a roll (u), a vertical scale (v). rectifyCorrectionMatrix() is the
// exact counterpart.
void terms(const Sample& s, bool roll, bool vscale, double* x) {
    int k = 0;
    x[k++] = 1.0 + s.v * s.v;
    if (roll) x[k++] = s.u;
    if (vscale) x[k++] = s.v;
}

double percentile(std::vector<double> v, double q) {
    if (v.empty()) return 0.0;
    const std::size_t k = static_cast<std::size_t>(q * (v.size() - 1));
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(k), v.end());
    return v[k];
}

}  // namespace

void rectifyCorrectionMatrix(const RectifyCorrection& c, double M[9]) {
    // Rx(-pitch): a positive pitch moves the image down.
    const double cp = std::cos(c.pitch_rad), sp = std::sin(-c.pitch_rad);
    const double Rx[9] = {1, 0, 0, 0, cp, -sp, 0, sp, cp};
    const double cr = std::cos(c.roll_rad), sr = std::sin(c.roll_rad);
    const double Rz[9] = {cr, -sr, 0, sr, cr, 0, 0, 0, 1};
    const double S[9] = {1, 0, 0, 0, 1.0 + c.vscale, 0, 0, 0, 1};
    double t[9];
    matmul3(Rz, Rx, t);
    matmul3(S, t, M);
}

StereoRectifyParams applyRectifyCorrection(const StereoRectifyParams& params,
                                           const RectifyCorrection& correction) {
    StereoRectifyParams p = params;
    if (correction.isIdentity()) return p;
    double M[9];
    rectifyCorrectionMatrix(correction, M);
    matmul3(M, params.R2, p.R2);
    p.correction = composeRectifyCorrections(params.correction, correction);
    return p;
}

RectifyCorrection composeRectifyCorrections(const RectifyCorrection& a, const RectifyCorrection& b) {
    RectifyCorrection r;
    r.pitch_rad = a.pitch_rad + b.pitch_rad;
    r.roll_rad = a.roll_rad + b.roll_rad;
    r.vscale = a.vscale + b.vscale;
    return r;
}

bool storeRectifyCorrection(StereoCalibration& cal, const RectifyCorrection& absolute,
                            CorrectionStorage how, const CalibrationCorrection& meta, std::string* why) {
    // What this store changes, against what `cal` applies now. A fold leaves no
    // block for validation to check, so this is the only check it gets.
    const RectifyCorrection applied = cal.correction.present ? cal.correction.value : RectifyCorrection{};
    RectifyCorrection change;
    change.pitch_rad = absolute.pitch_rad - applied.pitch_rad;
    change.roll_rad = absolute.roll_rad - applied.roll_rad;
    change.vscale = absolute.vscale - applied.vscale;
    if (!std::isfinite(change.pitch_rad) || !std::isfinite(change.roll_rad) || !std::isfinite(change.vscale) ||
        !rectifyCorrectionWithinLimits(change))
        return fail(why, "the change is too large to be drift (limit 3 deg, 5 %); recalibrate the rig");
    StereoCalibration next = cal;
    if (how == CorrectionStorage::Block) {
        next.correction = meta;
        next.correction.value = absolute;
        next.correction.present = !absolute.isIdentity();
        next.identity.format_version = next.correction.present ? 2 : 1;
    } else {
        // `absolute` is relative to the solve as measured, which a block was
        // applied on top of; fold it into that solve and drop the block.
        double M[9];
        rectifyCorrectionMatrix(absolute, M);
        matmul3(M, cal.R2, next.R2);
        next.correction = CalibrationCorrection{};
        next.identity.format_version = 1;
    }
    if (!validateStereoCalibration(next, why)) return false;
    cal = std::move(next);
    return true;
}

void clearRectifyCorrection(StereoCalibration& cal) {
    cal.correction = CalibrationCorrection{};
    cal.identity.format_version = 1;
}

// --- Recalibrator ---------------------------------------------------------------

struct Recalibrator::Impl {
    StereoRectifyParams base;
    RecalibrationOptions opt;
    RectifyCorrection correction;
    std::unique_ptr<Rectifier> rectifier;   // base + correction, built on first raw pair
    std::vector<Sample> samples;
    double f = 0, cx = 0, cy = 0;           // the rectified frame
    int width = 0, height = 0;

    bool measure(const cv::Mat& left, const cv::Mat& right);
};

Recalibrator::Recalibrator(const StereoRectifyParams& base, const RecalibrationOptions& options)
    : impl_(std::make_unique<Impl>()) {
    impl_->base = base;
    impl_->opt = options;
    impl_->f = base.P1[0];
    impl_->cx = base.P1[2];
    impl_->cy = base.P1[6];
    impl_->width = base.outputWidth();
    impl_->height = base.outputHeight();
}

Recalibrator::~Recalibrator() = default;

bool Recalibrator::ready() const { return impl_->f > 0 && impl_->width > 0 && impl_->height > 0; }

void Recalibrator::setCorrection(const RectifyCorrection& c) {
    impl_->correction = c;
    impl_->rectifier.reset();
    impl_->samples.clear();
}

RectifyCorrection Recalibrator::correction() const { return impl_->correction; }

int Recalibrator::sampleCount() const { return static_cast<int>(impl_->samples.size()); }

void Recalibrator::clearSamples() { impl_->samples.clear(); }

bool Recalibrator::addRawPair(const ImageBuffer& left, const ImageBuffer& right) {
    if (!ready()) return false;
    if (!impl_->rectifier) {
        impl_->rectifier = std::make_unique<Rectifier>(
            applyRectifyCorrection(impl_->base, impl_->correction), RectifyDevice::Cpu);
        if (!impl_->rectifier->ready()) {
            impl_->rectifier.reset();
            return false;
        }
    }
    if (!impl_->rectifier->rectify(left, right)) return false;
    return addRectifiedPair(impl_->rectifier->leftRect(), impl_->rectifier->rightRect());
}

bool Recalibrator::addRectifiedPair(const ImageBuffer& left_rect, const ImageBuffer& right_rect) {
    if (!ready()) return false;
    cv::Mat l, r;
    if (!toGray(left_rect, l) || !toGray(right_rect, r)) return false;
    if (l.size() != r.size() || l.cols != impl_->width || l.rows != impl_->height) return false;
    return impl_->measure(l, r);
}

// Matches features of the left image in the right one, along the rows and a
// few rows either way, coarse to fine.
bool Recalibrator::Impl::measure(const cv::Mat& left, const cv::Mat& right) {
    const int w = left.cols, h = left.rows;
    const int max_disp = opt.max_disparity > 0 ? opt.max_disparity : w / 4;
    const int rows = std::max(2, opt.search_rows);
    // Coarse level: half the size until the image is under ~700 px across.
    int level = 0;
    while ((w >> level) > 700 && level < 3) ++level;
    const int sc = 1 << level;
    cv::Mat lc = left, rc = right;
    for (int i = 0; i < level; ++i) {
        cv::pyrDown(lc, lc);
        cv::pyrDown(rc, rc);
    }
    constexpr int kHalfCoarse = 5;   // 11x11 at the coarse level
    constexpr int kHalfFine = 7;     // 15x15 at full size
    const int margin = std::max(kHalfFine, (kHalfCoarse + 1) * sc) + rows + 2;

    cv::Mat mask = cv::Mat::zeros(left.size(), CV_8UC1);
    if (w <= 2 * margin || h <= 2 * margin) return false;
    mask(cv::Rect(margin, margin, w - 2 * margin, h - 2 * margin)).setTo(255);
    std::vector<cv::Point2f> pts;
    cv::goodFeaturesToTrack(left, pts, opt.max_points, 0.01, std::max(8.0, w / 60.0), mask, 7);
    if (pts.empty()) return false;
    cv::cornerSubPix(left, pts, cv::Size(5, 5), cv::Size(-1, -1),
                     cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 20, 0.01));

    const int disp_c = max_disp / sc + 2, rows_c = rows / sc + 2;
    int added = 0;
    for (const cv::Point2f& p : pts) {
        // Coarse: the whole disparity range, a few rows either way.
        const int xc = static_cast<int>(std::lround(p.x / sc)), yc = static_cast<int>(std::lround(p.y / sc));
        if (xc - kHalfCoarse < 0 || yc - kHalfCoarse < 0 || xc + kHalfCoarse >= lc.cols ||
            yc + kHalfCoarse >= lc.rows)
            continue;
        const cv::Mat tc = lc(cv::Rect(xc - kHalfCoarse, yc - kHalfCoarse, 2 * kHalfCoarse + 1, 2 * kHalfCoarse + 1));
        const int ax0 = std::max(0, xc - disp_c - kHalfCoarse), ax1 = std::min(rc.cols, xc + kHalfCoarse + 3);
        const int ay0 = std::max(0, yc - rows_c - kHalfCoarse), ay1 = std::min(rc.rows, yc + rows_c + kHalfCoarse + 1);
        double mx, my, score;
        if (!bestMatch(rc(cv::Rect(ax0, ay0, ax1 - ax0, ay1 - ay0)), tc, mx, my, score) || score < opt.min_score - 0.1)
            continue;
        const double xr0 = (ax0 + mx + kHalfCoarse) * sc, yr0 = (ay0 + my + kHalfCoarse) * sc;

        // Fine: full size, a little around the coarse answer.
        const int xl = static_cast<int>(std::lround(p.x)), yl = static_cast<int>(std::lround(p.y));
        const cv::Mat tf = left(cv::Rect(xl - kHalfFine, yl - kHalfFine, 2 * kHalfFine + 1, 2 * kHalfFine + 1));
        const int win = sc + 3;
        const int bx0 = static_cast<int>(std::floor(xr0)) - win - kHalfFine;
        const int by0 = static_cast<int>(std::floor(yr0)) - win - kHalfFine;
        const int bw = 2 * (win + kHalfFine) + 2, bh = bw;
        if (bx0 < 0 || by0 < 0 || bx0 + bw > w || by0 + bh > h) continue;
        if (!bestMatch(right(cv::Rect(bx0, by0, bw, bh)), tf, mx, my, score) || score < opt.min_score) continue;
        const double xr = bx0 + mx + kHalfFine + (p.x - xl);
        const double yr = by0 + my + kHalfFine + (p.y - yl);
        if (xr > p.x + 2.0 || p.x - xr > max_disp + 2.0) continue;   // not a disparity
        if (std::fabs(p.y - yr) > rows) continue;

        samples.push_back({(xr - cx) / f, (yr - cy) / f, (p.y - yr) / f});
        ++added;
    }
    return added > 0;
}

RecalibrationEstimate Recalibrator::estimate() const {
    RecalibrationEstimate e;
    const Impl& m = *impl_;
    e.samples = static_cast<int>(m.samples.size());
    e.total = m.correction;
    e.absolute = composeRectifyCorrections(m.base.correction, m.correction);
    if (e.samples < m.opt.min_samples) {
        e.reason = std::to_string(e.samples) + " matches, " + std::to_string(m.opt.min_samples) +
                   " needed: point it at a textured scene and add more frames";
        return e;
    }

    std::vector<double> us, vs;
    for (const Sample& s : m.samples) {
        us.push_back(s.u);
        vs.push_back(s.v);
    }
    // Which terms the spread of the matches can support.
    const double span_u = (percentile(us, 0.9) - percentile(us, 0.1)) * m.f / m.width;
    const double span_v = (percentile(vs, 0.9) - percentile(vs, 0.1)) * m.f / m.height;
    e.fitted_roll = m.opt.fit_roll && span_u >= m.opt.min_spread;
    e.fitted_vscale = m.opt.fit_vscale && span_v >= m.opt.min_spread;
    int n_terms = 1 + (e.fitted_roll ? 1 : 0) + (e.fitted_vscale ? 1 : 0);

    // dv = pitch * (1 + v^2) + roll * u + vscale * v, robustly: Huber-weighted least squares,
    // then drop what is far outside the spread and fit once more.
    std::vector<char> keep(m.samples.size(), 1);
    double coef[3] = {0, 0, 0};
    auto predict = [&](const Sample& s) {
        double x[3];
        terms(s, e.fitted_roll, e.fitted_vscale, x);
        double p = 0;
        for (int r = 0; r < n_terms; ++r) p += coef[r] * x[r];
        return p;
    };
    auto fit = [&](int iterations) {
        std::vector<double> wts(m.samples.size(), 1.0);
        for (int it = 0; it < iterations; ++it) {
            cv::Mat A = cv::Mat::zeros(n_terms, n_terms, CV_64F), b = cv::Mat::zeros(n_terms, 1, CV_64F);
            for (std::size_t i = 0; i < m.samples.size(); ++i) {
                if (!keep[i]) continue;
                const Sample& s = m.samples[i];
                double x[3];
                terms(s, e.fitted_roll, e.fitted_vscale, x);
                for (int r = 0; r < n_terms; ++r) {
                    b.at<double>(r) += wts[i] * x[r] * s.dv;
                    for (int c = 0; c < n_terms; ++c) A.at<double>(r, c) += wts[i] * x[r] * x[c];
                }
            }
            cv::Mat sol;
            if (!cv::solve(A, b, sol, cv::DECOMP_CHOLESKY)) return false;
            for (int r = 0; r < n_terms; ++r) coef[r] = sol.at<double>(r);
            const double delta = 0.3 / m.f;   // Huber knee: 0.3 px
            for (std::size_t i = 0; i < m.samples.size(); ++i) {
                const double res = std::fabs(m.samples[i].dv - predict(m.samples[i]));
                wts[i] = res <= delta ? 1.0 : delta / res;
            }
        }
        return true;
    };
    auto residuals = [&](std::vector<double>& out, bool kept_only) {
        out.clear();
        for (std::size_t i = 0; i < m.samples.size(); ++i) {
            if (kept_only && !keep[i]) continue;
            out.push_back((m.samples[i].dv - predict(m.samples[i])) * m.f);
        }
    };
    if (!fit(8)) { e.reason = "the fit is singular"; return e; }
    std::vector<double> res;
    residuals(res, false);
    {
        std::vector<double> a;
        for (double r : res) a.push_back(std::fabs(r));
        const double mad = percentile(a, 0.5) * 1.4826;
        const double cut = std::max(3.0 * mad, 1.0);
        for (std::size_t i = 0; i < res.size(); ++i) keep[i] = std::fabs(res[i]) <= cut;
    }
    if (!fit(8)) { e.reason = "the fit is singular"; return e; }
    // Drop a roll or vertical scale too small to matter at the edge, and fit
    // what is left again over the same matches.
    {
        int k = 1;
        const double roll = e.fitted_roll ? coef[k++] : 0.0;
        const double vscale = e.fitted_vscale ? coef[k++] : 0.0;
        e.small_roll = e.fitted_roll && std::fabs(roll) * m.width / 2 < m.opt.min_term_px;
        e.small_vscale = e.fitted_vscale && std::fabs(vscale) * m.height / 2 < m.opt.min_term_px;
        if (e.small_roll || e.small_vscale) {
            e.fitted_roll = e.fitted_roll && !e.small_roll;
            e.fitted_vscale = e.fitted_vscale && !e.small_vscale;
            n_terms = 1 + (e.fitted_roll ? 1 : 0) + (e.fitted_vscale ? 1 : 0);
            coef[0] = coef[1] = coef[2] = 0;
            if (!fit(8)) { e.reason = "the fit is singular"; return e; }
        }
    }
    residuals(res, true);
    e.inliers = static_cast<int>(res.size());
    if (e.inliers < m.opt.min_samples) {
        e.reason = std::to_string(e.inliers) + " matches agree, " + std::to_string(m.opt.min_samples) +
                   " needed: the scene is too repetitive or too flat";
        return e;
    }
    // Before and after over the same matches: the ones the fit kept.
    std::vector<double> before, abs_before, abs_after, edge_before, edge_after;
    double acc_b = 0, acc_a = 0;
    for (std::size_t i = 0, j = 0; i < m.samples.size(); ++i) {
        if (!keep[i]) continue;
        const double b = m.samples[i].dv * m.f;
        before.push_back(b);
        abs_before.push_back(std::fabs(b));
        acc_b += b * b;
        abs_after.push_back(std::fabs(res[j]));
        acc_a += res[j] * res[j];
        const double x = m.samples[i].u * m.f + m.cx;
        if (x < 0.1 * m.width || x > 0.9 * m.width) {
            edge_before.push_back(std::fabs(b));
            edge_after.push_back(std::fabs(res[j]));
        }
        ++j;
    }
    e.dy_median_before = percentile(before, 0.5);
    e.dy_abs_median_before = percentile(abs_before, 0.5);
    e.dy_abs_p95_before = percentile(abs_before, 0.95);
    e.dy_rms_before = std::sqrt(acc_b / before.size());
    e.dy_abs_median_after = percentile(abs_after, 0.5);
    e.dy_abs_p95_after = percentile(abs_after, 0.95);
    e.edge_inliers = static_cast<int>(edge_before.size());
    if (!edge_before.empty()) {
        e.dy_abs_edge_p95_before = percentile(edge_before, 0.95);
        e.dy_abs_edge_p95_after = percentile(edge_after, 0.95);
    }
    e.dy_rms_after = std::sqrt(acc_a / abs_after.size());

    int k = 0;
    e.delta.pitch_rad = coef[k++];
    if (e.fitted_roll) e.delta.roll_rad = coef[k++];
    if (e.fitted_vscale) e.delta.vscale = coef[k++];
    e.total = composeRectifyCorrections(m.correction, e.delta);
    e.absolute = composeRectifyCorrections(m.base.correction, e.total);
    e.ok = true;
    return e;
}

}  // namespace cndcam
