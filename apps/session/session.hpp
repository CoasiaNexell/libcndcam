// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam-viewer: what the shell (cndcam_viewer.cpp) and a session (cns_session.cpp,
// cnd_session.cpp) share.
//
// One session runs at a time, and a session is a function that runs until it is
// told to stop: it opens startup defaults when configured or waits for Apply,
// drives the shared ImageViewer's GUI loop, and on return has closed every device,
// joined every thread and freed what it allocated -- its locals going out of
// scope is the teardown. The shell then resets the viewer and starts the next.
#pragma once

#include "cndcam/image_viewer.hpp"
#include "viewer_startup_config.hpp"

#include <functional>
#include <string>
#include <vector>

namespace cndcam_viewer {

enum class SessionId { Cns = 0, Cnd = 1 };

enum class SessionEnd {
    Switch,         // another session was picked; SessionContext::requested says which
    WindowClosed,   // spinOnce() returned false
    Failed,         // could not start (bad options, no backend); nothing is left open
};

struct SessionContext {
    cndcam::viewer::ImageViewer& viewer;
    ViewerStartupConfig startup;
    std::string viewer_config_path;

    // Set by the shell's session buttons, on the GUI thread. A session checks
    // it after every spinOnce() and returns SessionEnd::Switch once it is set.
    int requested = -1;
    bool switchRequested() const { return requested >= 0; }

    // Set by the session, read by the shell: a device is running, so a switch
    // asks first. A switch cancels a multi-frame save in progress: no further
    // frames are taken, and those already handed to the session's SaveWriter
    // are written out as it closes.
    bool streaming = false;

    // The session's view tabs. The shell fills in the session buttons and
    // hands the bar to the viewer. GUI thread; call again when the tabs'
    // callbacks change.
    std::function<void(cndcam::viewer::SessionBar tabs)> setTabs;

    // The status line left of the session buttons: "Fail", "Not connected",
    // or empty.
    void setStatus(const std::string& text) { viewer.setStatusText(text); }

    // The About window's Device section: the camera streaming now -- with
    // several connected, the one this session has open -- or empty when none
    // is. GUI thread; cheap to call with what is already shown.
    std::function<void(std::vector<cndcam::viewer::InfoRow> rows)> setDeviceInfo;
};

SessionEnd runCndSession(SessionContext& ctx);

#ifdef CNDCAM_VIEWER_WITH_CNS
SessionEnd runCnsSession(SessionContext& ctx);
void printCnsHelp(const char* argv0);
#endif

} // namespace cndcam_viewer
