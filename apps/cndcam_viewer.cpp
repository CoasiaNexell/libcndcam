// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam-viewer: one window for CNS (GMSL stereo, depth computed on the host)
// and CND (USB, depth computed on the chip).
//
// The two are different sessions rather than one merged logic: the toolbar's
// CNS | CND buttons pick the session, the tab bar under it picks the view, and
// switching closes the running session completely before the other one starts
// from nothing. See session.hpp for what a session is.
#include "session.hpp"

#include "cndcam/logging.hpp"
#include "cndcam/image_viewer.hpp"
#include "cndcam/version.hpp"
#ifdef CNDCAM_VIEWER_WITH_SWISP
#include "nexell/swisp/version.hpp"
#endif
#if defined(CNDCAM_VIEWER_WITH_RECTIFY)
#include "cndcam/live_rectification.hpp"
#endif

#include <opencv2/core/utility.hpp>

#if defined(__linux__)
#include <sys/utsname.h>
#endif

#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace cndcam_viewer {
// When this build of the viewer was made; written by cmake/viewer_build_stamp.cmake.
const char* buildTime();
}  // namespace cndcam_viewer

namespace {

std::string compilerName() {
#if defined(__clang__)
    return "Clang " __clang_version__;
#elif defined(__GNUC__)
    return "GCC " __VERSION__;
#elif defined(_MSC_VER)
    return "MSVC " + std::to_string(_MSC_VER);
#else
    return "";
#endif
}

std::string platformName() {
    std::string os;
#if defined(_WIN32)
    os = "Windows";
#elif defined(__linux__)
    os = "Linux";
    utsname u{};
    if (::uname(&u) == 0) os += std::string(" ") + u.release;
#else
    os = "unknown";
#endif
#if defined(__aarch64__) || defined(_M_ARM64)
    os += ", aarch64";
#elif defined(__x86_64__) || defined(_M_X64)
    os += ", x86_64";
#endif
    return os;
}

// The first line of a small text file, or empty.
std::string firstLine(const char* path) {
    std::ifstream in(path);
    std::string line;
    if (!in || !std::getline(in, line)) return {};
    while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
    return line;
}

// "R36.4.4" from /etc/nv_tegra_release ("# R36 (release), REVISION: 4.4, ...");
// empty off a Jetson.
std::string l4tRelease() {
    const std::string s = firstLine("/etc/nv_tegra_release");
    const auto r = s.find("# R");
    const auto rev = s.find("REVISION: ");
    if (r == std::string::npos || rev == std::string::npos) return {};
    const auto major_end = s.find(' ', r + 2);
    const auto rev_end = s.find(',', rev);
    if (major_end == std::string::npos) return {};
    return s.substr(r + 2, major_end - (r + 2)) + "." +
           s.substr(rev + 10, rev_end == std::string::npos ? std::string::npos : rev_end - (rev + 10));
}

// The NSDNet engines and the SW ISP of a Jetson build are for the JetPack it
// was built on. On another the engines will not load: say so, and go on.
void warnOnOtherJetPack() {
#ifdef CNDCAM_VIEWER_BUILD_JETPACK
    const std::string release = l4tRelease();  // "R36.4.4"
    int jetpack = 0;
    if (release.rfind("R36", 0) == 0) jetpack = 6;
    else if (release.rfind("R38", 0) == 0 || release.rfind("R39", 0) == 0) jetpack = 7;
    if (jetpack == CNDCAM_VIEWER_BUILD_JETPACK) return;
    CNDCAM_LOG_WARN("Viewer", "built for JetPack " << CNDCAM_VIEWER_BUILD_JETPACK
                    << ", running on Jetson Linux "
                    << (release.empty() ? std::string("(unknown)") : release)
                    << ": the NSDNet engines and the SW ISP may not load; rebuild on this JetPack");
#endif
}

// The CNS camera driver loaded now, from its MODULE_VERSION.
std::string cnsDriverVersion() {
    const std::string v = firstLine("/sys/module/nv_s5k3lu/version");
    return v.empty() ? std::string("not loaded") : "nv_s5k3lu " + v;
}

// The About window: what this build is, for a support request. The library
// answers for itself, so a viewer started against another libcndcam shows that.
cndcam::viewer::AboutInfo aboutInfo() {
    using cndcam::viewer::InfoRow;
    using cndcam::viewer::InfoSection;
    cndcam::viewer::AboutInfo a;
    a.title = "cndcam-viewer";
    const std::string release = cndcam::libraryReleaseVersion();
    a.subtitle = release.empty() ? std::string("Version ") + cndcam::libraryVersion()
                                 : "Release " + release;

    InfoSection version{"Version", {}};
    version.rows.push_back({"Release", release, {}});
    version.rows.push_back({"Build time", cndcam_viewer::buildTime(), {}});
    version.rows.push_back({"Commit", cndcam::libraryCommit(), {}});
    version.rows.push_back({"Commit date", cndcam::libraryCommitDate(), {}});
    version.rows.push_back({"Build type", cndcam::libraryBuildType(), {}});
    version.rows.push_back({"Compiler", compilerName(), {}});
    a.sections.push_back(std::move(version));

    InfoSection system{"System", {}};
    system.rows.push_back({"Platform", platformName(), {}});
    const std::string l4t = l4tRelease();
    if (!l4t.empty()) system.rows.push_back({"L4T", l4t, {}});
#ifdef CNDCAM_VIEWER_WITH_CNS
    system.rows.push_back({"CNS driver", cnsDriverVersion(), {}});
#endif
#ifdef CNDCAM_VIEWER_WITH_SWISP
    // The SW ISP the CNS camera runs on, as the loaded .so reports itself.
    system.rows.push_back({"Nexell SW ISP",
                           std::string(nexell::swisp::libraryVersion()) + " (" +
                               nexell::swisp::libraryCommit() + ")",
                           {}});
#endif
#ifdef CNDCAM_VIEWER_CUDA_VERSION
    system.rows.push_back({"CUDA", std::string("Enabled (CUDA ") + CNDCAM_VIEWER_CUDA_VERSION + ")", {}});
#else
    system.rows.push_back({"CUDA", "Disabled (CPU only)", {}});
#endif
    system.rows.push_back({"OpenCV", cv::getVersionString(), {}});
    a.sections.push_back(std::move(system));

    a.footer = "Copyright (c) 2026 CoAsia Nexell Co., Ltd. Licensed under the Apache License 2.0.";
    return a;
}

void printHelp(const char* argv0) {
    std::cout
        << "Usage: " << argv0 << " [options]\n\n"
        << "Viewer for CNS (GMSL) and CND (USB) cameras.\n"
        << "Startup defaults are read from cndcam_config.yaml. Use the Controls panel\n"
        << "and Apply to change cameras or settings.\n\n"
        << "  --config <file>                    cndcam_config.yaml to use. Otherwise:\n"
        << "                                     $CNDCAM_CONFIG, then beside the executable,\n"
        << "                                     then <prefix>/etc/cndcam/ when installed\n"
        << "                                     (the source tree's in a build tree)\n"
        << "  --help, -h                         Show this help\n";
#ifdef CNDCAM_VIEWER_WITH_CNS
    std::cout << "\nCNS session:\n";
    cndcam_viewer::printCnsHelp(argv0);
#endif
}

} // namespace

int main(int argc, char** argv) {
    using cndcam_viewer::SessionEnd;
    using cndcam_viewer::SessionId;

    // SDK and viewer diagnostics share one sink (the SDK's default console sink,
    // Info and above). Embedders replace it with cndcam::setLogCallback().
    cndcam::setLogLevel(cndcam::LogLevel::Info);

    std::string cli_config;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h" || arg == "-help" || arg == "-?") {
            printHelp(argv[0]);
            return 0;
        }
    }
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--config" && i + 1 < argc) {
            cli_config = argv[++i];
        } else if (arg.rfind("--config=", 0) == 0) {
            cli_config = arg.substr(9);
        } else {
            CNDCAM_LOG_WARN("Viewer", "Unknown option: " << arg);
            printHelp(argv[0]);
            return 1;
        }
    }
    warnOnOtherJetPack();

    const std::string config_path = cndcam_viewer::findViewerConfig(cli_config);
    cndcam_viewer::ViewerStartupConfig startup;
    if (!config_path.empty()) {
        const cndcam::Status cfg = cndcam_viewer::loadViewerStartup(config_path, startup);
        if (!cfg.ok()) {
            CNDCAM_LOG_ERROR("Viewer", cfg.toString());
            return 2;
        }
    }
    std::cout << "[Viewer] startup session=" << startup.session
              << " config=" << (config_path.empty() ? "(built-in defaults)" : config_path) << '\n';

    cndcam::viewer::ViewerOptions opts;
    opts.title = "cndcam-viewer";
    opts.width = 1280;
    opts.height = 720;
    cndcam::viewer::ImageViewer viewer(opts);
    if (!viewer.init()) {
        CNDCAM_LOG_ERROR("Viewer", "the window could not be created");
        return 2;
    }

    cndcam_viewer::SessionContext ctx{viewer};
    ctx.startup = startup;
    ctx.viewer_config_path = config_path;

    // The About window: the build, then the camera the running session
    // streams. Rebuilt only when that camera's rows change; the build part is
    // read again then too, so a driver loaded since shows.
    std::string about_device_key = "\x01";   // matches no real rows, so the first call shows
    ctx.setDeviceInfo = [&](std::vector<cndcam::viewer::InfoRow> rows) {
        std::string key;
        for (const auto& r : rows) key += r.label + '\x1f' + r.value + '\x1e';
        if (key == about_device_key) return;
        about_device_key = key;
        cndcam::viewer::AboutInfo a = aboutInfo();
        cndcam::viewer::InfoSection device{"Device", std::move(rows)};
        if (device.rows.empty()) device.rows.push_back({"Camera", "No camera streaming", {}});
        a.sections.push_back(std::move(device));
        viewer.setAboutInfo(std::move(a));
    };
    ctx.setDeviceInfo({});
#ifdef CNDCAM_VIEWER_WITH_CNS
    SessionId current = startup.session == "cns" ? SessionId::Cns : SessionId::Cnd;
#else
    SessionId current = SessionId::Cnd;
    if (startup.session == "cns")
        CNDCAM_LOG_WARN("Viewer", "CNS is unavailable in this build; starting CND");
#endif

    // The session buttons around whatever tabs the running session asks for.
    ctx.setTabs = [&](cndcam::viewer::SessionBar tabs) {
        tabs.sessions = {"CNS", "CND"};
        tabs.current = static_cast<int>(current);
        tabs.on_select = [&](int index) { ctx.requested = index; };
        tabs.session_enabled = [&](int index) {
#ifndef CNDCAM_VIEWER_WITH_CNS
            if (index == static_cast<int>(SessionId::Cns)) return false;
#endif
            (void)index;
            return true;
        };
        tabs.confirm_switch = [&]() -> std::string {
            return ctx.streaming ? "This closes the camera that is streaming now." : "";
        };
        viewer.setSessionBar(std::move(tabs));
    };

    for (;;) {
        // Back to a blank window: nothing of the previous session's camera,
        // panel or post-processing carries over.
        viewer.resetViewState();
        viewer.setHardwareControls({});
        viewer.setSparseModeControls({});
        viewer.setDeviceSelectors({});
        viewer.setOptions({});
        viewer.setActions({});
        viewer.setTextFields({});
        viewer.setSourceSelector({});
        viewer.setOverlayText("");
        viewer.setPreviewInfo({});
        viewer.setView2DInfo({});
        viewer.setWindowTitle("cndcam-viewer");
#if defined(CNDCAM_VIEWER_WITH_RECTIFY)
        cndcam::publishLiveRectification(nullptr);
#endif
        ctx.requested = -1;
        ctx.streaming = false;
        ctx.setDeviceInfo({});
        ctx.setTabs({});

        SessionEnd end = SessionEnd::Failed;
        if (current == SessionId::Cnd) {
            viewer.setCurrentView(cndcam::viewer::ImageViewer::View::View2D);
            std::cout << "[Viewer] CND session\n";
            end = cndcam_viewer::runCndSession(ctx);
        } else {
#ifdef CNDCAM_VIEWER_WITH_CNS
            viewer.setCurrentView(cndcam::viewer::ImageViewer::View::Preview);
            std::cout << "[Viewer] CNS session\n";
            end = cndcam_viewer::runCnsSession(ctx);
#endif
        }

        if (end == SessionEnd::Failed) {
            // The session could not start and left nothing open. The window
            // stays, with Fail in the status line, until another session is
            // picked.
            ctx.streaming = false;
            ctx.setStatus("Fail");
            while (!ctx.switchRequested()) {
                if (!viewer.spinOnce()) { end = SessionEnd::WindowClosed; break; }
            }
        }
        if (end == SessionEnd::WindowClosed) break;
        current = static_cast<SessionId>(ctx.requested);
    }

    viewer.shutdown();
    return 0;
}
