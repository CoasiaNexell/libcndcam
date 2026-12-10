// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "calibration_view.hpp"
#include "cndcam/detail/portable_crt.hpp"

#include "cndcam/live_rectification.hpp"
#include "cndcam/recalibration_session.hpp"
#include "cndcam/rectify_correction.hpp"
#include "cndcam/rectify_params.hpp"
#if defined(CNDCAM_IMAGEVIEWER_EEPROM)
#include "cndcam/calib_store.hpp"
#include "cndcam/logging.hpp"
#endif

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <GLFW/glfw3.h>
#include "imgui.h"

#if defined(NXVIEW_GLES)
#  include <GLES3/gl3.h>
#else
#  include <GL/gl.h>
#endif

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <future>
#include <string>

namespace cndcam {
namespace viewer {
namespace detail {
namespace {

// Copies wanted from the pipeline: each costs the rectify stage a copy (a
// download on the device path), so only as many as are used -- enough to watch
// while the view is up, more while a measurement takes every second one.
constexpr double kFramesShown = 5.0;
constexpr double kFramesMeasuring = 10.0;
// How often the live row error is measured; one pair takes a few hundred ms.
constexpr double kCheckEveryS = 1.0;
constexpr int kPanelW = 400;

std::string stampNow() {
    char b[32];
    const std::time_t t = std::time(nullptr);
    std::tm local{};
    if (!cndcam::detail::localTime(t, local)) return {};
    std::strftime(b, sizeof(b), "%Y%m%d_%H%M%S", &local);
    return b;
}

bool toRgba(const ImageBuffer& b, cv::Mat& out) {
    if (b.empty()) return false;
    void* p = const_cast<uint8_t*>(b.data);
    switch (b.format) {
        case PixelFormat::BGR8:
            cv::cvtColor(cv::Mat(b.height, b.width, CV_8UC3, p, b.stride), out, cv::COLOR_BGR2RGBA);
            return true;
        case PixelFormat::RGB8:
            cv::cvtColor(cv::Mat(b.height, b.width, CV_8UC3, p, b.stride), out, cv::COLOR_RGB2RGBA);
            return true;
        case PixelFormat::GRAY8:
            cv::cvtColor(cv::Mat(b.height, b.width, CV_8UC1, p, b.stride), out, cv::COLOR_GRAY2RGBA);
            return true;
        case PixelFormat::YUYV: {
            cv::Mat bgr;
            cv::cvtColor(cv::Mat(b.height, b.width, CV_8UC2, p, b.stride), bgr, cv::COLOR_YUV2BGR_YUYV);
            cv::cvtColor(bgr, out, cv::COLOR_BGR2RGBA);
            return true;
        }
        default:
            return false;
    }
}

void upload(GLuint& tex, int& tw, int& th, const cv::Mat& rgba) {
    if (tex == 0) {
        glGenTextures(1, &tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
    glBindTexture(GL_TEXTURE_2D, tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    if (rgba.cols != tw || rgba.rows != th) {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, rgba.cols, rgba.rows, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
        tw = rgba.cols;
        th = rgba.rows;
    } else {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, rgba.cols, rgba.rows, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
    }
}

// The live row error of one pair: what the estimator sees before any fit.
struct RowCheck {
    bool ok = false;
    std::string reason;
    double median = 0, abs_median = 0, abs_p95 = 0, rms = 0;
    int matches = 0;
    // Against the QC gate's rectification items, as calib_studio has them.
    RowErrorVerdict verdict;
    std::string verdict_text;
};

RowCheck measureRows(const StereoRectifyParams& base, LiveRectification::Pair pair) {
    RowCheck r;
    Recalibrator rc(base);
    rc.setCorrection(pair.made_with);
    if (!rc.addRectifiedPair(pair.leftView(), pair.rightView())) {
        r.reason = "no matches: point it at a textured scene";
        return r;
    }
    const RecalibrationEstimate e = rc.estimate();
    if (!e.ok) {
        r.reason = e.reason;
        return r;
    }
    r.ok = true;
    r.median = e.dy_median_before;
    r.abs_median = e.dy_abs_median_before;
    r.abs_p95 = e.dy_abs_p95_before;
    r.rms = e.dy_rms_before;
    r.matches = e.inliers;
    const RowErrorGate gate;
    r.verdict = judgeRowError(e, gate);
    r.verdict_text = describeRowErrorVerdict(r.verdict, e, gate);
    return r;
}

const ImVec4 kGood(0.45f, 0.85f, 0.45f, 1.0f);
const ImVec4 kBad(0.95f, 0.45f, 0.40f, 1.0f);
const ImVec4 kDim(0.70f, 0.70f, 0.70f, 1.0f);
const ImVec4 kWarn(0.95f, 0.75f, 0.30f, 1.0f);   // kept, but short of the QC gate

// Coloured and wrapped to the panel: the messages here run long.
void note(const ImVec4& colour, const std::string& text) {
    ImGui::PushStyleColor(ImGuiCol_Text, colour);
    ImGui::TextWrapped("%s", text.c_str());
    ImGui::PopStyleColor();
}

}  // namespace

struct CalibrationView::Impl {
    std::shared_ptr<LiveRectification> link;
    double next_probe = 0.0;

    // The newest pair, and its textures.
    LiveRectification::Pair pair;
    bool have_pair = false;
    bool pair_new = false;
    cv::Mat rgba_l, rgba_r;
    GLuint tex_l = 0, tex_r = 0;
    int tw_l = 0, th_l = 0, tw_r = 0, th_r = 0;

    // Live row error.
    std::future<RowCheck> check_job;
    double next_check = 0.0;
    RowCheck check;
    bool have_check = false;

    std::unique_ptr<RecalibrationSession> session;

    // Storing.
    int storage = 0;   // 0 block, 1 fold
    int target = 0;    // 0 module EEPROM, 1 file
    char file_path[1024] = {0};
    bool eeprom_probed = false;
    bool eeprom_ok = false;
    std::string eeprom_note;
    std::string save_text;
    int save_kind = 0;
    bool saved = false;

    bool guide_lines = true;
    int guide_mode = 1;   // 0: 8 rows, 1: 16, 2: 32

    void reset() {
        if (link) link->requestFrames(0.0);
        link.reset();
        session.reset();
        have_pair = pair_new = false;
        have_check = false;
        eeprom_probed = eeprom_ok = false;
        eeprom_note.clear();
        save_text.clear();
        save_kind = 0;
        saved = false;
    }

    bool measuring() const {
        if (!session) return false;
        const RecalibrationState s = session->status().state;
        return s == RecalibrationState::Measuring || s == RecalibrationState::Checking;
    }

    double focal() const { return link ? link->baseParams().P1[0] : 0.0; }

    void probeEeprom() {
        eeprom_probed = true;
        eeprom_ok = false;
#if defined(CNDCAM_IMAGEVIEWER_EEPROM)
        GmslEepromStore s;
        std::string text;
        StereoCalibration cal;
        if (const Status st = s.openStore(CameraSide::Left); !st.ok()) {
            // The node search explains itself at length; that goes to the log.
            eeprom_note = "no GMSL module EEPROM here";
            CNDCAM_LOG_WARN("ImageViewer", "Calibration: " << st.toString());
            return;
        }
        if (const Status st = s.loadDocument(text, cal); !st.ok()) {
            eeprom_note = "the module EEPROM holds no calibration (" + st.message() + ")";
            return;
        }
        if (findCalibrationModeOf(cal, link->baseParams()) == kNoCalibrationMode) {
            eeprom_note = "the module EEPROM holds another calibration (" + cal.identity.serial_num +
                          ") than the stream is rectified with";
            return;
        }
        eeprom_ok = true;
        eeprom_note = "module EEPROM (left): " + cal.identity.serial_num + ", format " +
                      std::to_string(cal.identity.format_version) +
                      (cal.correction.present ? ", carries a correction" : "");
#else
        eeprom_note = "this build cannot reach a module EEPROM";
#endif
    }

    void startSession() {
        if (!link || measuring()) return;
        std::weak_ptr<LiveRectification> weak = link;
        RecalibrationSessionOptions opt;
        opt.interval = 2;   // of the copies, which come at kFramesMeasuring
        session = std::make_unique<RecalibrationSession>(
            link->baseParams(),
            [weak](const RectifyCorrection& c) {
                auto l = weak.lock();
                return l && l->setCorrection(c);
            },
            link->correction(), opt);
        session->start();
        save_text.clear();
    }

    void toggle() {
        if (!session) return;
        const RecalibrationStatus st = session->status();
        if (st.state == RecalibrationState::Found) session->setApplied(!st.applied);
    }

    void save() {
        if (!session || saved) return;
        const RecalibrationStatus st = session->status();
        if (st.state != RecalibrationState::Found || !st.applied) {
            save_text = "switch the correction on to store it";
            save_kind = -1;
            return;
        }
        const CorrectionStorage how = storage == 1 ? CorrectionStorage::FoldIntoSolve : CorrectionStorage::Block;
        CalibrationCorrection meta = session->provenance("viewer calibration");
        const char* as = how == CorrectionStorage::Block ? "as a correction block (format 2)"
                                                         : "folded into R2 (format 1)";
        std::string error;
        if (link->baseParams().identity.source == CalibrationSource::DeviceFlash) {
            // A CND rectifies on the chip, which reads no correction block: the
            // only store is a fold into the module's own slot.
            meta.present = true;
            meta.value = st.absolute;
            if (!rectifyCorrectionWithinLimits(st.absolute)) {
                save_text = "not stored: larger than drift (3 deg, 5 %); recalibrate with the vendor's tool";
                save_kind = -1;
                return;
            }
            const std::string serial = link->baseParams().identity.serial_num.empty()
                                           ? std::string("module")
                                           : link->baseParams().identity.serial_num;
            const std::string backup =
                (std::filesystem::current_path() / ("flash_backup_" + serial + "_" + stampNow())).string();
            std::string note_text;
            if (!link->writeToSource(meta, backup, note_text)) {
                save_text = "not stored: " + note_text;
                save_kind = -1;
                return;
            }
            save_text = "stored in the module flash folded into R2\nthe previous content is in " + note_text;
        } else if (target == 0) {
#if defined(CNDCAM_IMAGEVIEWER_EEPROM)
            GmslEepromStore s;
            if (const Status st = s.openStore(CameraSide::Left); !st.ok()) {
                save_text = "module EEPROM: " + st.message();
                save_kind = -1;
                return;
            }
            const std::string serial = s.serial().empty() ? std::string("module") : s.serial();
            const std::string backup = "eeprom_backup_" + serial + "_" + stampNow() + ".yaml";
            if (const Status stored = s.saveCorrection(st.absolute, how, meta, backup, &link->baseParams());
                !stored.ok()) {
                save_text = "not stored: " + stored.message();
                save_kind = -1;
                return;
            }
            save_text = std::string("stored in the module EEPROM ") + as + "\nthe previous content is in " +
                        (std::filesystem::current_path() / backup).string();
#else
            save_text = "this build cannot reach a module EEPROM";
            save_kind = -1;
            return;
#endif
        } else {
            const std::filesystem::path src(file_path);
            StereoCalibration cal;
            if (src.empty() || !loadStereoCalibrationYaml(src.string(), cal, &error)) {
                save_text = "not stored: " + (src.empty() ? std::string("name the calibration file") : error);
                save_kind = -1;
                return;
            }
            if (findCalibrationModeOf(cal, link->baseParams()) == kNoCalibrationMode) {
                save_text = "not stored: " + src.filename().string() +
                            " is not the calibration the stream is rectified with";
                save_kind = -1;
                return;
            }
            const std::filesystem::path out =
                src.parent_path() / (src.stem().string() + "_recal_" + stampNow() + ".yaml");
            if (!storeRectifyCorrection(cal, st.absolute, how, meta, &error) ||
                !saveStereoCalibrationYaml(out.string(), cal, &error)) {
                save_text = "not stored: " + error;
                save_kind = -1;
                return;
            }
            save_text = std::string("written ") + as + " to\n" + out.string();
        }
        // The stream still runs on what it was opened with, plus the live
        // correction -- which is now what is stored. Storing again would
        // stack a second correction on the first, measured against the old one.
        saved = true;
        save_kind = 1;
        save_text += "\nthe stream keeps its live correction; reopen it to measure against what is stored";
        std::printf("[ImageViewer] recalibration %s\n", save_text.c_str());
        std::fflush(stdout);
    }
};

CalibrationView::CalibrationView() : impl_(std::make_unique<Impl>()) {}
CalibrationView::~CalibrationView() {
    if (impl_->link) impl_->link->requestFrames(0.0);
}

bool CalibrationView::available() const { return impl_->link && impl_->link->attached(); }

bool CalibrationView::busy() const { return impl_->measuring(); }

void CalibrationView::tick(bool shown) {
    Impl& s = *impl_;
    const double now = glfwGetTime();
    if (now >= s.next_probe || (s.link && !s.link->attached())) {
        s.next_probe = now + 0.5;
        const std::shared_ptr<LiveRectification> cur = currentLiveRectification();
        if (cur != s.link) {
            s.reset();
            s.link = cur;
        }
    }
    if (!s.link) return;
    s.link->requestFrames(s.measuring() ? kFramesMeasuring : shown ? kFramesShown : 0.0);

    if (s.link->takeFrame(s.pair)) {
        s.have_pair = s.pair_new = true;
        if (s.session) s.session->addRectifiedPair(s.pair.leftView(), s.pair.rightView(), s.pair.made_with);
        if (shown && now >= s.next_check && !s.check_job.valid()) {
            s.next_check = now + kCheckEveryS;
            s.check_job = std::async(std::launch::async, measureRows, s.link->baseParams(), s.pair);
        }
    }
    if (s.check_job.valid() &&
        s.check_job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        s.check = s.check_job.get();
        s.have_check = true;
    }
    if (s.session) s.session->step();

    if (shown && s.pair_new) {
        s.pair_new = false;
        if (toRgba(s.pair.leftView(), s.rgba_l) && toRgba(s.pair.rightView(), s.rgba_r)) {
            upload(s.tex_l, s.tw_l, s.th_l, s.rgba_l);
            upload(s.tex_r, s.tw_r, s.th_r, s.rgba_r);
        }
    }
    // A module whose calibration lives in its own flash (a CND, rectified on the
    // chip) has no GMSL EEPROM to look for.
    if (shown && !s.eeprom_probed &&
        s.link->baseParams().identity.source != CalibrationSource::DeviceFlash)
        s.probeEeprom();

    // R and T, as in calib_studio's rectify mode, unless a field is being typed in.
    if (shown && !ImGui::GetIO().WantTextInput) {
        if (ImGui::IsKeyPressed(ImGuiKey_R, false)) s.startSession();
        if (ImGui::IsKeyPressed(ImGuiKey_T, false)) s.toggle();
    }
}

void CalibrationView::drawToolbar() {
    Impl& s = *impl_;
    ImGui::Checkbox("Lines", &s.guide_lines);
    ImGui::SameLine();
    static const char* kModes[] = {"8 rows", "16 rows", "32 rows"};
    ImGui::SetNextItemWidth(90.0f);
    ImGui::Combo("##guide_mode", &s.guide_mode, kModes, IM_ARRAYSIZE(kModes));
}

void CalibrationView::draw(float x, float y, float w, float h) {
    Impl& s = *impl_;
    const float panel_w = std::min(static_cast<float>(kPanelW), w * 0.45f);
    const float pair_w = w - panel_w;
    const ImGuiWindowFlags fixed = ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse;

    // The pair, side by side at one scale, so a row is a straight line across both.
    ImGui::SetNextWindowPos(ImVec2(x, y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(pair_w, h), ImGuiCond_Always);
    ImGui::Begin("Rectified Pair", nullptr, fixed);
    if (s.have_pair && s.tex_l && s.tex_r) {
        const float gap = 4.0f;
        const ImVec2 avail = ImGui::GetContentRegionAvail();
        const float iw = static_cast<float>(s.tw_l), ih = static_cast<float>(s.th_l);
        const float scale = std::max(0.01f, std::min((avail.x - gap) / (2.0f * iw), avail.y / ih));
        const ImVec2 size(iw * scale, ih * scale);
        ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::max(0.0f, (avail.y - size.y) * 0.5f));
        ImGui::Image((ImTextureID)(intptr_t)s.tex_l, size);
        const ImVec2 lo = ImGui::GetItemRectMin();
        bool hovered = ImGui::IsItemHovered();
        ImGui::SameLine(0.0f, gap);
        ImGui::Image((ImTextureID)(intptr_t)s.tex_r, size);
        const ImVec2 hi = ImGui::GetItemRectMax();
        hovered = hovered || ImGui::IsItemHovered();
        ImDrawList* draw = ImGui::GetWindowDrawList();
        if (s.guide_lines) {
            const int rows = 8 << std::clamp(s.guide_mode, 0, 2);
            for (int i = 1; i < rows; ++i) {
                const float yy = lo.y + (hi.y - lo.y) * i / rows;
                draw->AddLine(ImVec2(lo.x, yy), ImVec2(hi.x, yy), IM_COL32(0, 255, 0, 110), 1.0f);
            }
        }
        if (hovered) {
            const float my = ImGui::GetMousePos().y;
            draw->AddLine(ImVec2(lo.x, my), ImVec2(hi.x, my), IM_COL32(255, 220, 0, 220), 1.0f);
            ImGui::SetTooltip("row %d", static_cast<int>((my - lo.y) / scale));
        }
    } else {
        ImGui::TextUnformatted(s.link ? "(waiting for a rectified pair)" : "(no stream)");
    }
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(x + pair_w, y), ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(panel_w, h), ImGuiCond_Always);
    ImGui::Begin("Calibration", nullptr, fixed);
    if (!s.link) {
        ImGui::TextWrapped("No stream is being rectified in software. Depth computed on the camera "
                           "(eSP876) cannot be recalibrated here.");
        ImGui::End();
        return;
    }
    const StereoRectifyParams& base = s.link->baseParams();
    const double f = base.P1[0];

    ImGui::SeparatorText("Calibration");
    ImGui::Text("%s  %s", base.identity.serial_num.empty() ? "(no serial)" : base.identity.serial_num.c_str(),
                base.identity.calibrated_at.c_str());
    ImGui::Text("read %dx%d at %d,%d -> %dx%d", base.left.width, base.left.height, base.read[0], base.read[1],
                base.outputWidth(), base.outputHeight());
    ImGui::Text("f %.1f px, baseline %.2f mm", f, base.baseline_m * 1000.0);
    if (!base.correction.isIdentity())
        ImGui::TextWrapped("stored correction: %s", describeRectifyCorrection(base.correction, f).c_str());
    const RectifyCorrection live = s.link->correction();
    if (!live.isIdentity())
        ImGui::TextWrapped("live correction: %s", describeRectifyCorrection(live, f).c_str());

    ImGui::SeparatorText("Row error");
    if (s.have_check && s.check.ok) {
        ImGui::Text("|dy| median %.3f px, p95 %.3f px", s.check.abs_median, s.check.abs_p95);
        ImGui::Text("rms %.3f px", s.check.rms);
        ImGui::TextColored(kDim, "signed median %+.3f px, %d matches", s.check.median, s.check.matches);
        note(s.check.verdict.pass ? kGood : kBad, "QC rows: " + s.check.verdict_text);
    } else if (s.have_check) {
        note(kDim, s.check.reason);
    } else {
        ImGui::TextColored(kDim, "measuring");
    }

    ImGui::SeparatorText("Recalibration");
    const RecalibrationStatus st = s.session ? s.session->status() : RecalibrationStatus{};
    const bool busy = s.measuring();
    if (busy) {
        if (ImGui::Button("Cancel", ImVec2(-1, 0))) s.session->cancel();
        ImGui::ProgressBar(st.progress, ImVec2(-1, 0),
                           st.state == RecalibrationState::Measuring ? "measuring" : "checking");
    } else if (ImGui::Button("Recalibrate [R]", ImVec2(-1, 0))) {
        s.startSession();
    }
    if (!st.text.empty())
        note(st.kind > 0 ? (st.gate.measured && !st.gate.pass ? kWarn : kGood) : st.kind < 0 ? kBad : kDim, st.text);
    if (st.state == RecalibrationState::Found) {
        if (ImGui::Button(st.applied ? "Correction ON [T]" : "Correction OFF [T]", ImVec2(-1, 0))) s.toggle();
    }
    // A module that rectifies on the chip (a CND): the correction is in the
    // chip's registers until the stream restarts. The chip reads no correction
    // block, so storing it is a fold into the module's own slot.
    if (base.identity.source == CalibrationSource::DeviceFlash) {
        if (st.state == RecalibrationState::Found) {
            note(kDim, "live until stored; gone when the stream closes or the mode changes");

            ImGui::SeparatorText("Store");
            ImGui::BeginDisabled();
            int fold_only = 1;
            ImGui::RadioButton("fold into R2 (module flash)", &fold_only, 1);
            ImGui::EndDisabled();
            note(kWarn, "overwrites R2 and the chip's Rectify table; every reader applies it");
            const bool reachable = s.link->canWriteToSource();
            if (!reachable) note(kBad, "this camera cannot store a correction");
            const bool can = !s.saved && st.applied && reachable;
            ImGui::BeginDisabled(!can);
            if (ImGui::Button("Save to calibration", ImVec2(-1, 0))) s.save();
            ImGui::EndDisabled();
        }
        if (!s.save_text.empty())
            note(s.save_kind > 0 ? kGood : kBad, s.save_text);
        ImGui::End();
        return;
    }
    if (st.state == RecalibrationState::Found) {
        note(kDim, "live until stored; gone when the stream closes");

        ImGui::SeparatorText("Store");
        ImGui::RadioButton("correction block (format 2)", &s.storage, 0);
        ImGui::RadioButton("fold into R2 (format 1)", &s.storage, 1);
        note(kDim, s.storage == 0 ? "keeps the solve; older readers refuse format 2"
                                  : "overwrites R2; every reader applies it");
        ImGui::Spacing();
        ImGui::RadioButton("module EEPROM", &s.target, 0);
        ImGui::SameLine();
        ImGui::RadioButton("calibration file", &s.target, 1);
        if (s.target == 0) {
            note(s.eeprom_ok ? kDim : kBad, s.eeprom_note);
            if (ImGui::SmallButton("Read the EEPROM again")) s.probeEeprom();
        } else {
            ImGui::SetNextItemWidth(-1);
            ImGui::InputTextWithHint("##calib_file", "the YAML the stream was opened with", s.file_path,
                                     sizeof(s.file_path));
            note(kDim, "written beside it as <name>_recal_<time>.yaml");
        }
        const bool can = !s.saved && st.applied && (s.target == 1 || s.eeprom_ok);
        ImGui::BeginDisabled(!can);
        if (ImGui::Button("Save to calibration", ImVec2(-1, 0))) s.save();
        ImGui::EndDisabled();
    }
    if (!s.save_text.empty())
        note(s.save_kind > 0 ? kGood : kBad, s.save_text);
    ImGui::End();
}

void CalibrationView::releaseGl() {
    if (impl_->tex_l) glDeleteTextures(1, &impl_->tex_l);
    if (impl_->tex_r) glDeleteTextures(1, &impl_->tex_r);
    impl_->tex_l = impl_->tex_r = 0;
    impl_->tw_l = impl_->th_l = impl_->tw_r = impl_->th_r = 0;
}

}  // namespace detail
}  // namespace viewer
}  // namespace cndcam
