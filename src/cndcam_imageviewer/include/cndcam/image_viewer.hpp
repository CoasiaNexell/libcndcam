// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/types.hpp"   // cndcam::Frame
#include "cndcam/export.hpp"  // CNDCAM_API
#include <functional>
#include <utility>
#include <memory>
#include <string>
#include <vector>

// cndcam_imageviewer displays cndcam::Frame color and depth through ImGui and GLFW.
// It is cross-platform and hides GL/ImGui/OpenCV types from the public header via Pimpl.
// GUI calls (init/update/spinOnce/shutdown) must run on the same main thread.
namespace cndcam {
namespace viewer {

struct ViewerOptions {
    std::string title  = "CNDCAM Viewer";
    int  width  = 1280;
    int  height = 720;
    bool show_color = true;
    bool show_depth = true;
    bool show_3d    = true;      // 3D point-cloud panel; drag rotates and wheel zooms.
    bool show_sparse = false;    // A Sparse view button; see setSparseModeControls().
    double depth_max_m = 6.0;   // Upper depth-colormap display limit in meters.
    double depth_min_m = 0.2;   // Initial threshold-filter minimum in meters.
};

struct HardwareControlRange {
    float min = 0.0f;
    float max = 0.0f;
    float step = 0.0f;
    float def = 0.0f;
};

struct HardwareControls {
    std::function<bool(bool&)>  get_auto_exposure;
    std::function<void(bool)>  set_auto_exposure;
    // False when the camera's loop does not publish what it is doing: the
    // exposure getters then return the last value that was set, so a caller
    // must not present it as the current exposure while the loop runs. Set from
    // IExposureControl::exposureTracksAuto().
    bool exposure_tracks_auto = true;
    std::function<bool(int&)>   get_exposure_us;
    std::function<bool(HardwareControlRange&)> get_exposure_us_range;
    std::function<void(int)>   set_exposure_us;
    std::function<bool(int&)>   get_gain;
    std::function<bool(HardwareControlRange&)> get_gain_range;
    std::function<void(int)>   set_gain;
    // Second sensor of a stereo pair. Left unset by a single-sensor camera,
    // in which case the panel shows one exposure and one gain slider; set,
    // the sliders above become the left eye and these appear beside them.
    // The ranges are shared -- both eyes are the same part.
    std::function<bool(int&)>   get_right_exposure_us;
    std::function<void(int)>   set_right_exposure_us;
    std::function<bool(int&)>   get_right_gain;
    std::function<void(int)>   set_right_gain;
    // The white-balance counterpart of exposure_tracks_auto, from
    // IWhiteBalanceControl::whiteBalanceTracksAuto().
    bool white_balance_tracks_auto = true;
    std::function<bool(bool&)>  get_auto_white_balance;
    std::function<void(bool)>  set_auto_white_balance;
    std::function<bool(int&)>   get_white_balance_kelvin;
    std::function<bool(HardwareControlRange&)> get_white_balance_kelvin_range;
    std::function<void(int)>   set_white_balance_kelvin;
    std::function<bool(int&)>   get_power_line_frequency;
    std::function<void(int)>   set_power_line_frequency;

    // Selectable capture modes, for a device where the choice is not a set of
    // independent controls -- the eSP876's depth format is a register write
    // that has to precede the UVC format commit, so switching restarts the
    // stream. Each entry is (id, label); `set` takes an id, not an index.
    // Absent when the camera exposes no IDepthModeControl, and the panel then
    // shows nothing.
    std::function<bool(std::vector<std::pair<int, std::string>>&)> get_capture_modes;
    std::function<bool(int&)>  get_capture_mode;
    std::function<bool(int)>   set_capture_mode;   // false if the switch failed
};

struct DeviceEntry {
    std::string label;
    bool selected = false;
};

// Backs one selectable device list in the Controls panel. list_devices() is
// polled periodically (about once a second) to refresh the displayed rows;
// on_select fires with the clicked row's index into the most recently
// returned list. title labels the section (e.g. "Devices" for a single
// camera to pick, or "Left Camera"/"Right Camera" for a stereo pair) --
// the viewer itself has no notion of what kind of device this represents.
struct DeviceSelector {
    std::function<std::vector<DeviceEntry>()> list_devices;
    std::function<void(int index)> on_select;
    std::string title = "Devices";
    // Empty: always drawn. Otherwise asked once per frame; false hides the
    // list (e.g. while the source picked is a file pair, not a camera).
    std::function<bool()> visible;
    // Keep re-listing once a row is selected, keeping the selection by row.
    // Only for a list_devices that opens nothing (a bus scan) and whose rows
    // keep their order; the default stops, so a probe that opens a device
    // does not reach into one that is streaming.
    bool refresh_while_selected = false;
};

// A labelled drop-down in the Controls panel (e.g. the sensor mode a camera
// should be reopened in). options are the visible rows and selected indexes
// into them; on_select fires with the newly picked index.
//
// on_select may call setOptions() to rebuild the list -- that is how a
// dependent control works, such as the frame rates that only one sensor mode
// allows. The viewer stops drawing options for the rest of the frame when that
// happens, so the replacement shows up on the next one.
//
// before_action names a button to sit directly above instead, for a drop-down
// that qualifies that button rather than the devices (e.g. which eye "Save
// Frame" writes). Empty, or a label no button has, keeps it with the others.
struct OptionControl {
    std::string label;
    std::vector<std::string> options;
    int selected = 0;
    std::function<void(int index)> on_select;
    std::string before_action;
    // Empty: always drawn. Otherwise asked once per frame; false hides it.
    std::function<bool()> visible;
};

// A push button shown in the Controls panel (e.g. "Apply" to commit a pending
// device selection). on_click fires once per press.
struct ActionControl {
    std::string label;
    std::function<void()> on_click;
    // Empty: the button sits with the others, between the device lists and the
    // settings sections. Otherwise it is drawn at the BOTTOM of the panel under
    // a collapsing header of this name, together with every drop-down and text
    // field anchored to it. Buttons sharing a group share one header, in the
    // order they were given.
    //
    // For a group of controls that is not part of setting the camera up --
    // saving a frame rather than deciding how it is captured -- so that it
    // stops reading as one more step in the sequence above it.
    std::string group;
    // Empty: always drawn. Otherwise asked once per frame, and a false answer
    // draws neither the button nor the drop-downs and text fields anchored to
    // it. A group whose every button is hidden loses its header too, rather
    // than leaving an empty section behind.
    //
    // For a control that only means something in one view: a save that writes
    // what Preview is showing has nothing to offer while another view is up.
    std::function<bool()> visible;
    // Within a group: a sub-heading the button sits under. Drawn where the
    // section changes from the button before it, so buttons sharing one are
    // given next to each other. Empty: no heading. Ignored outside a group.
    std::string section;
    // Set: a count field is drawn beside the button, starting at 1 and kept
    // between 1 and max_count, and a press calls this with it instead of
    // on_click -- for an action that can be done that many times in a row.
    std::function<void(int count)> on_click_count;
    int max_count = 1000;
    int count = 1;   // What the field says; the viewer keeps it.
};

// A one-line text field in the Controls panel, among the buttons. text is what
// the field starts with; hint is shown greyed out while it is empty. on_change
// fires on the main thread with the whole text after every edit -- a caller
// that acts on it from another thread has to hand it over itself.
//
// before_action names the button the field sits directly above, so a field
// can be put beside the one button it qualifies (e.g. the file name "Save
// Frame" writes to) rather than above all of them. Empty, or a label no button
// has, puts it above the first button.
struct TextControl {
    std::string label;
    std::string text;
    std::string hint;
    std::function<void(const std::string& text)> on_change;
    std::string before_action;
    // Empty: always drawn. Otherwise asked once per frame; false hides it.
    std::function<bool()> visible;
    // Set: a Browse button beside the field opens a file picker, starting in
    // the folder the field names; the file picked replaces the text and
    // on_change fires with it. browse_extensions narrows the list to those
    // (lower case, with the dot: ".png"); empty lists every file.
    bool browse = false;
    std::vector<std::string> browse_extensions;
};

// One entry of the Log strip: a name and its value, already formatted. Details
// follow the value in brackets -- a total over the stages it is made of.
struct InfoRow {
    std::string label;
    std::string value;
    std::vector<InfoRow> details;
};

// A group of rows in the Log strip, one line of it, drawn after its title in
// brackets ([Performance], [Memory Usage], ...).
struct InfoSection {
    std::string title;
    std::vector<InfoRow> rows;
};

// A choice of session (for example CNS and CND) shown as buttons at the left of
// the toolbar, for an application that runs one of several kinds of camera at a
// time. Given one, the viewer moves its view buttons (Preview / 2D / 3D /
// Sparse / Calibration) down to a tab bar under the toolbar, with the status
// line and Pause / Grid at its right. Without one, the toolbar is as before.
//
// The tabs listed here are always drawn; one with nothing to show is drawn
// disabled rather than left out. Its *_enabled callback, asked once per
// frame, decides; unset, Preview is enabled once a stereo pair has arrived and
// Calibration once a rectification is published.
struct SessionBar {
    std::vector<std::string> sessions;
    int current = 0;
    std::function<void(int index)> on_select;      // GUI thread, on a press of another session
    std::function<bool(int index)> session_enabled; // unset: every session can be picked
    bool tab_preview = true;
    bool tab_3d = true;
    bool tab_sparse = false;
    bool tab_calibration = false;
    // Validation: fill rate, Z accuracy, spatial and temporal noise over a
    // centred ROI against a typed ground-truth distance. Enabled while frames
    // carry depth.
    bool tab_validation = false;
    std::function<bool()> preview_enabled;
    std::function<bool()> view2d_enabled;          // unset: always
    std::function<bool()> view3d_enabled;          // unset: while frames carry depth
    std::function<bool()> calibration_enabled;
    // Asked when another session is pressed. Empty: switch at once. Otherwise
    // the text is shown in a confirmation box, and on_select fires only on OK.
    std::function<std::string()> confirm_switch;
};

// What the About window shows. It opens from the (i) button at the right end of
// the session bar, which is there while `title` is not empty. Each section is
// a heading over label / value rows (InfoRow details are not drawn). Copy puts
// the whole window on the clipboard as text, for a support request.
struct AboutInfo {
    std::string title;      // "cndcam-viewer"
    std::string subtitle;   // under the title, for example the version
    std::vector<InfoSection> sections;
    std::string footer;     // for example the copyright line
};

// The Sparse view's panel, for a camera with a sparse depth mode. Laid out as
// the chip vendor's own tool lays it out: a row per parameter -- its name, the
// minimum, a slider with the value above it, the maximum -- and Enable, Reset,
// Save and Factory Reset to the right. Depth is shown under it. The sliders and
// the buttons take input only while enabled.
//
// The panel keeps the values and hands each change to a callback, on the GUI
// thread; a callback that returns false leaves the panel as it was. With no
// sliders the view says the feature is not supported instead.
struct SparseModeControls {
    struct Slider {
        std::string label;
        int min = 0;
        int max = 0;
        int value = 0;
    };
    std::vector<Slider> sliders;
    bool enabled = false;
    // The Enable box. `values` may come back with the values now applied, a
    // value per slider, or empty to keep the sliders as they are.
    std::function<bool(bool on, std::vector<int>& values)> on_enable;
    std::function<bool(int index, int value)> on_change;
    // Back to the saved values; `values` comes back with them.
    std::function<bool(std::vector<int>& values)> on_reset;
    std::function<bool(const std::vector<int>& values)> on_save;
    // Back to the camera's default values; `values` comes back with them.
    // Whether this also clears what Save kept is the callback's call, not
    // this panel's. Empty: no button.
    std::function<bool(std::vector<int>& values)> on_factory_reset;
};

class ImageViewer {
public:
    CNDCAM_API explicit ImageViewer(const ViewerOptions& opts = {});
    CNDCAM_API ~ImageViewer();

    ImageViewer(const ImageViewer&) = delete;
    ImageViewer& operator=(const ImageViewer&) = delete;

    CNDCAM_API bool init();                      // Create the window, GL/GLES context, and ImGui.
    CNDCAM_API void update(const Frame& frame);  // Upload color/depth textures on the main thread.
    // Supply the raw left/right pair for the Preview view. Any thread, one at
    // a time. Everything is copied before this returns (device views into the
    // viewer's own device memory, host views into RGBA), so a source that
    // recycles its buffers a frame later can be passed straight from grab().
    // Callers that never show Preview can skip this.
    CNDCAM_API void updateStereo(const StereoFrame& stereo);
    // Text drawn over the Preview view, top left: live numbers a caller wants
    // read next to the raw pair (exposure, pairing). Main thread only, like
    // updateStereo(). An empty list draws nothing.
    // Replace the window's title bar text after init(). ViewerOptions::title is
    // what the window is created with; this is for what is only known once a
    // device has been opened -- which camera, and on what kind of link.
    //
    // Call it from the GUI thread, which is where a device-selector callback
    // already runs. Does nothing before init().
    CNDCAM_API void setWindowTitle(const std::string& title);
    // The depth range the colormap and the 3D view span, and where the 2D
    // Threshold filter starts: ViewerOptions::depth_min_m/depth_max_m, for an
    // application that learns its camera only after the window is up. Ignored
    // unless 0 <= min_m < max_m. GUI thread.
    CNDCAM_API void setDepthRange(double min_m, double max_m);
    // Turns the Post-Processing Hole Fill off, in 2D and 3D, on the host and
    // device paths, for a depth source that leaves no holes to fill; `reason`
    // is the tooltip of the greyed-out box. An empty reason makes it
    // available again (with the user's last choice). GUI thread.
    CNDCAM_API void setHoleFillUnavailable(std::string reason);

    CNDCAM_API void setPreviewInfo(std::vector<std::string> lines);
    // The same, drawn over the 2D view.
    CNDCAM_API void setView2DInfo(std::vector<std::string> lines);
    // The Log strip under the views, a line per section whatever the width of
    // the window, so it keeps one shape. One set for Preview and one for 2D,
    // which the 3D view shares -- it is fed by the same depth engine. The
    // strip is there only while the view on screen has something in it, and
    // takes its height from the views rather than covering them. Main thread
    // only.
    CNDCAM_API void setPreviewPanel(std::vector<InfoSection> sections);
    CNDCAM_API void setView2DPanel(std::vector<InfoSection> sections);
    // The module's temperature in degrees Celsius, shown on the Validation
    // tab's Module temperature row. NaN (the default) shows "-": the source
    // has no sensor or the last read failed. Main thread only.
    CNDCAM_API void setModuleTemperature(double celsius);
    // Whether this build uploads device frames straight to GL. False means
    // every frame reaches the screen through host memory, so a source must
    // keep producing host images. Answerable before init().
    CNDCAM_API bool cudaUploadAvailable() const;
    // Which view the user is on. A producer can use it to skip work nothing is
    // showing: on Preview, only the raw pair is on screen, so the depth engine
    // behind update() has no reader. Any thread.
    enum class View { Preview, View2D, View3D };
    CNDCAM_API View currentView() const;
    // Put the user on a view, as a press of its button would. GUI thread.
    CNDCAM_API void setCurrentView(View view);
    // The session buttons and the tab bar; see SessionBar. GUI thread. An
    // empty `sessions` list goes back to the plain toolbar.
    CNDCAM_API void setSessionBar(SessionBar bar);
    // One short line left of the session buttons (for example "Fail" or
    // "Not connected"), or nothing when empty. Drawn only with a session bar. GUI
    // thread.
    CNDCAM_API void setStatusText(std::string text);
    // The About window's content; see AboutInfo. An empty title takes the
    // (i) button away. Drawn only with a session bar. GUI thread.
    CNDCAM_API void setAboutInfo(AboutInfo info);
    // The Sparse view's panel; see SparseModeControls. Empty sliders: the view
    // shows its not-supported notice. GUI thread.
    CNDCAM_API void setSparseModeControls(SparseModeControls controls);
    // A line shown over the views, centred (for example "Opening..." while a
    // device opens), or nothing when empty. hideOverlayOnFrame() makes the
    // next update() or updateStereo() that brings a picture take it down, so
    // it stays until the new stream is actually on screen. Any thread.
    CNDCAM_API void setOverlayText(std::string text);
    CNDCAM_API void hideOverlayOnFrame();
    // Back to how a fresh window starts, for a caller that is about to show a
    // different camera: no frame, pair, cloud or measurement on screen,
    // post-processing at its defaults (Threshold over the current depth range),
    // no temporal history, nothing paused, the 3D view reset, no Log strip or
    // overlay text. The grid setting is kept. GUI thread.
    CNDCAM_API void resetViewState();
    // Process events and draw if there is something new to show: a frame,
    // input, or 100 ms gone by. With nothing to do it waits, up to that 100 ms,
    // for input or notifyFrame(). False when the window closes.
    CNDCAM_API bool spinOnce();
    // Wakes a spinOnce() that is waiting. update() and updateStereo() already
    // do; a caller that keeps frames of its own and hands them over only after
    // spinOnce() returns calls this when one arrives. Any thread.
    CNDCAM_API void notifyFrame();
    // What the viewer holds to show frames: GL textures, the CUDA-GL pixel
    // buffers and their staging copies on the device, and its host-side
    // conversion buffers. Sized by the frames shown so far. GUI thread.
    CNDCAM_API std::vector<MemoryItem> memoryUsage() const;
    CNDCAM_API void shutdown();
    CNDCAM_API void setHardwareControls(HardwareControls controls);
    CNDCAM_API void setDeviceSelector(DeviceSelector selector);          // shorthand for setDeviceSelectors({selector})
    CNDCAM_API void setDeviceSelectors(std::vector<DeviceSelector> selectors);
    CNDCAM_API void setOptions(std::vector<OptionControl> options);
    CNDCAM_API void setActions(std::vector<ActionControl> actions);
    CNDCAM_API void setTextFields(std::vector<TextControl> fields);
    // A choice drawn at the top of the Controls panel, above the device lists,
    // as one row of radio buttons (e.g. Source: Device | Image Pair). Empty
    // options: none. GUI thread.
    CNDCAM_API void setSourceSelector(OptionControl selector);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace viewer
} // namespace cndcam
