// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/recalibration_session.hpp"
#include "cndcam/detail/portable_crt.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <mutex>
#include <thread>

namespace cndcam {
namespace {

using Clock = std::chrono::steady_clock;

bool same(const RectifyCorrection& a, const RectifyCorrection& b) {
    return a.pitch_rad == b.pitch_rad && a.roll_rad == b.roll_rad && a.vscale == b.vscale;
}

std::string format(const char* fmt, ...) {
    char b[512];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    return b;
}

std::string utcNow() {
    char b[32];
    const std::time_t t = std::time(nullptr);
    std::tm utc{};
    if (!detail::utcTime(t, utc)) return {};
    std::strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%SZ", &utc);
    return b;
}

// One measurement: a Recalibrator on a thread of its own, fed a pair at a time.
// A pair offered while the last is still being measured is dropped.
class Worker {
public:
    Worker(const StereoRectifyParams& base, const RecalibrationOptions& options,
           const RectifyCorrection& on_frames)
        : recal_(base, options) {
        recal_.setCorrection(on_frames);
        thread_ = std::thread([this] { loop(); });
    }
    ~Worker() {
        {
            std::lock_guard<std::mutex> guard(job_mutex_);
            stop_ = true;
        }
        job_cv_.notify_all();
        if (thread_.joinable()) thread_.join();
    }
    void submit(const ImageBuffer& left, const ImageBuffer& right) {
        {
            std::lock_guard<std::mutex> guard(job_mutex_);
            if (stop_ || have_job_ || running_) return;
            copy(left, job_left_, left_format_);
            copy(right, job_right_, right_format_);
            have_job_ = true;
        }
        job_cv_.notify_one();
    }
    int frames() {
        std::lock_guard<std::mutex> guard(recal_mutex_);
        return frames_;
    }
    RecalibrationEstimate estimate() {
        std::lock_guard<std::mutex> guard(recal_mutex_);
        return recal_.estimate();
    }

private:
    static void copy(const ImageBuffer& b, cv::Mat& out, PixelFormat& format) {
        const int type = b.format == PixelFormat::GRAY8 ? CV_8UC1 : b.format == PixelFormat::YUYV ? CV_8UC2 : CV_8UC3;
        cv::Mat(b.height, b.width, type, const_cast<uint8_t*>(b.data), static_cast<size_t>(b.stride)).copyTo(out);
        format = b.format;
    }
    static ImageBuffer view(const cv::Mat& m, PixelFormat format) {
        ImageBuffer b;
        b.data = m.data;
        b.width = m.cols;
        b.height = m.rows;
        b.stride = static_cast<int>(m.step);
        b.format = format;
        return b;
    }
    void loop() {
        for (;;) {
            cv::Mat left, right;
            PixelFormat lf, rf;
            {
                std::unique_lock<std::mutex> guard(job_mutex_);
                job_cv_.wait(guard, [this] { return have_job_ || stop_; });
                if (stop_) return;
                left = job_left_;
                right = job_right_;
                lf = left_format_;
                rf = right_format_;
                have_job_ = false;
                running_ = true;
            }
            {
                std::lock_guard<std::mutex> guard(recal_mutex_);
                if (recal_.addRectifiedPair(view(left, lf), view(right, rf))) ++frames_;
            }
            {
                std::lock_guard<std::mutex> guard(job_mutex_);
                running_ = false;
            }
        }
    }

    Recalibrator recal_;
    std::mutex recal_mutex_;
    int frames_ = 0;
    std::mutex job_mutex_;
    std::condition_variable job_cv_;
    cv::Mat job_left_, job_right_;
    PixelFormat left_format_ = PixelFormat::BGR8, right_format_ = PixelFormat::BGR8;
    bool have_job_ = false, running_ = false, stop_ = false;
    std::thread thread_;
};

}  // namespace

std::string describeRectifyCorrection(const RectifyCorrection& c, double f) {
    return format("pitch %+.3f px (%+.4f deg)  roll %+.4f deg  vscale %+.5f", c.pitch_rad * f,
                  c.pitch_rad * 57.29578, c.roll_rad * 57.29578, c.vscale);
}

RowErrorVerdict judgeRowError(const RecalibrationEstimate& e, const RowErrorGate& gate) {
    RowErrorVerdict v;
    if (!e.ok) return v;
    v.measured = true;
    const auto item = [&](const char* name, double value, double limit) {
        if (limit > 0 && value >= 0 && value > limit) v.failed.push_back(name);
    };
    item("epipolar_dy_median", e.dy_abs_median_before, gate.median_max);
    item("epipolar_dy_p95", e.dy_abs_p95_before, gate.p95_max);
    item("epipolar_edge_p95", e.dy_abs_edge_p95_before, gate.edge_p95_max);
    v.pass = v.failed.empty();
    return v;
}

std::string describeRowErrorVerdict(const RowErrorVerdict& v, const RecalibrationEstimate& e,
                                    const RowErrorGate& gate) {
    if (!v.measured) return "not measured";
    if (v.pass) return "PASS (scene, indicative)";
    std::string out = "FAIL (scene, indicative):";
    for (const std::string& name : v.failed) {
        if (name == "epipolar_dy_median")
            out += format(" median %.3f > %.2f px", e.dy_abs_median_before, gate.median_max);
        else if (name == "epipolar_dy_p95")
            out += format(" p95 %.3f > %.2f px", e.dy_abs_p95_before, gate.p95_max);
        else if (name == "epipolar_edge_p95")
            out += format(" edge p95 %.3f > %.2f px", e.dy_abs_edge_p95_before, gate.edge_p95_max);
    }
    return out;
}

struct RecalibrationSession::Impl {
    StereoRectifyParams base;
    Apply apply;
    RecalibrationSessionOptions opt;
    double f = 0.0;

    RecalibrationStatus st;
    RectifyCorrection live;        // applied now, relative to base
    RectifyCorrection before;      // applied before the session -- a failure goes back to it
    RectifyCorrection candidate;   // being checked
    RectifyCorrection measuring;   // what the frames being measured must be made with
    std::unique_ptr<Worker> worker;
    Clock::time_point deadline;
    long offered = 0;

    bool setLive(const RectifyCorrection& c) {
        if (same(c, live)) return true;
        if (!apply || !apply(c)) return false;
        live = c;
        return true;
    }
    void begin(const RectifyCorrection& on_frames) {
        worker = std::make_unique<Worker>(base, opt.estimator, on_frames);
        measuring = on_frames;
        offered = 0;
        deadline = Clock::now() + std::chrono::milliseconds(static_cast<long>(opt.timeout_s * 1000.0));
    }
    void giveUp(const std::string& why) {
        worker.reset();
        setLive(before);
        st.state = st.found.isIdentity() ? RecalibrationState::Idle : RecalibrationState::Found;
        st.text = why;
        st.kind = -1;
    }
};

namespace {
// ", roll not fitted" / ", roll too small to apply", as the measurement left it.
std::string termNote(const char* name, bool fitted, bool small) {
    if (small) return std::string(", ") + name + " too small to apply";
    if (!fitted) return std::string(", ") + name + " not fitted";
    return std::string();
}
}  // namespace

RecalibrationSession::RecalibrationSession(const StereoRectifyParams& base, Apply apply,
                                           const RectifyCorrection& live,
                                           const RecalibrationSessionOptions& options)
    : impl_(std::make_unique<Impl>()) {
    impl_->base = base;
    impl_->apply = std::move(apply);
    impl_->opt = options;
    impl_->opt.frames = std::max(1, impl_->opt.frames);
    impl_->opt.interval = std::max(1, impl_->opt.interval);
    impl_->f = base.P1[0];
    impl_->live = live;
}

RecalibrationSession::~RecalibrationSession() = default;

bool RecalibrationSession::start() {
    Impl& s = *impl_;
    if (s.st.state == RecalibrationState::Measuring || s.st.state == RecalibrationState::Checking) {
        s.st.text = "a measurement is already under way";
        return false;
    }
    s.before = s.live;
    s.st.first = s.st.check = RecalibrationEstimate{};
    s.st.gate = RowErrorVerdict{};
    s.begin(s.live);
    s.st.state = RecalibrationState::Measuring;
    s.st.text = "measuring: hold the camera still on a textured scene";
    s.st.kind = 0;
    return true;
}

void RecalibrationSession::cancel() {
    Impl& s = *impl_;
    if (s.st.state != RecalibrationState::Measuring && s.st.state != RecalibrationState::Checking) return;
    s.giveUp("cancelled");
}

void RecalibrationSession::addRectifiedPair(const ImageBuffer& left, const ImageBuffer& right,
                                            const RectifyCorrection& made_with) {
    Impl& s = *impl_;
    if (!s.worker || left.empty() || right.empty() || !same(made_with, s.measuring)) return;
    if (s.offered++ % s.opt.interval != 0) return;
    s.worker->submit(left, right);
}

void RecalibrationSession::step() {
    Impl& s = *impl_;
    if (!s.worker) return;
    const int n = s.worker->frames();
    s.st.progress = std::min(1.0f, n / static_cast<float>(s.opt.frames));
    const bool timed_out = Clock::now() > s.deadline;
    if (n < s.opt.frames && !timed_out) return;

    const RecalibrationEstimate e = s.worker->estimate();
    if (!e.ok) {
        s.giveUp(timed_out ? format("%d of %d frames in %.0f s: ", n, s.opt.frames, s.opt.timeout_s) + e.reason
                           : e.reason);
        return;
    }
    if (s.st.state == RecalibrationState::Measuring) {
        s.st.first = e;
        s.candidate = e.total;
        if (!s.setLive(s.candidate)) {
            s.giveUp("could not rebuild the rectification maps");
            return;
        }
        s.begin(s.candidate);
        s.st.state = RecalibrationState::Checking;
        s.st.progress = 0.0f;
        s.st.text = "checking with the correction applied\n" + describeRectifyCorrection(e.delta, s.f);
        return;
    }
    s.st.check = e;
    s.worker.reset();
    const double before = s.st.first.dy_abs_median_before, after = e.dy_abs_median_before;
    if (!(after < before)) {
        s.giveUp(format("the correction did not help: row |dy| median %.3f -> %.3f px", before, after));
        return;
    }
    s.st.found = s.candidate;
    s.st.absolute = composeRectifyCorrections(s.base.correction, s.st.found);
    s.st.state = RecalibrationState::Found;
    s.st.kind = 1;
    s.st.gate = judgeRowError(e, s.opt.gate);
    s.st.text = "row error gate: " + describeRowErrorVerdict(s.st.gate, e, s.opt.gate) + "\n" + format("row |dy| median %.3f -> %.3f px, p95 %.3f -> %.3f px, rms %.3f -> %.3f px\n", before,
                       after, s.st.first.dy_abs_p95_before, e.dy_abs_p95_before, s.st.first.dy_rms_before,
                       e.dy_rms_before) +
                "this session: " + describeRectifyCorrection(s.st.found, s.f) +
                (s.base.correction.isIdentity()
                     ? std::string()
                     : "\nwith the stored one: " + describeRectifyCorrection(s.st.absolute, s.f)) +
                format("\n%d matches", e.inliers) + termNote("roll", s.st.first.fitted_roll, s.st.first.small_roll) +
                termNote("vscale", s.st.first.fitted_vscale, s.st.first.small_vscale);
}

bool RecalibrationSession::setApplied(bool on) {
    Impl& s = *impl_;
    if (s.st.state != RecalibrationState::Found) return false;
    return s.setLive(on ? s.st.found : RectifyCorrection{});
}

RectifyCorrection RecalibrationSession::live() const { return impl_->live; }

RecalibrationStatus RecalibrationSession::status() const {
    RecalibrationStatus st = impl_->st;
    st.applied = st.state == RecalibrationState::Found && same(impl_->live, st.found);
    return st;
}

CalibrationCorrection RecalibrationSession::provenance(const std::string& method) const {
    const Impl& s = *impl_;
    CalibrationCorrection meta;
    meta.measured_at = utcNow();
    meta.method = format("%s, %d+%d frames", method.c_str(), s.opt.frames, s.opt.frames);
    meta.samples = s.st.check.samples;
    meta.dy_rms_before = s.st.first.dy_rms_before;
    meta.dy_rms_after = s.st.check.dy_rms_before;
    meta.dy_median_before = s.st.first.dy_abs_median_before;
    meta.dy_median_after = s.st.check.dy_abs_median_before;
    meta.dy_p95_before = s.st.first.dy_abs_p95_before;
    meta.dy_p95_after = s.st.check.dy_abs_p95_before;
    return meta;
}

}  // namespace cndcam
