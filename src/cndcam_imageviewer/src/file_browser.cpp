// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "file_browser.hpp"
#include "cndcam/detail/portable_crt.hpp"

#include "imgui.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <system_error>

namespace cndcam {
namespace viewer {
namespace detail {

namespace fs = std::filesystem;

namespace {

constexpr const char* kTitle = "Open File";

std::string lower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

fs::path homeDir() {
#if defined(_WIN32)
    const std::string home = cndcam::detail::environmentVariable("USERPROFILE");
#else
    const std::string home = cndcam::detail::environmentVariable("HOME");
#endif
    return home.empty() ? fs::current_path() : fs::path(home);
}

}  // namespace

void FileBrowser::open(const std::string& start, std::vector<std::string> extensions) {
    extensions_ = std::move(extensions);
    std::error_code ec;
    fs::path p = start.empty() ? fs::path() : fs::path(start);
    if (!p.empty() && fs::is_regular_file(p, ec)) p = p.parent_path();
    if (p.empty() || !fs::is_directory(p, ec)) p = fs::current_path(ec);
    go(p);
    open_request_ = true;
}

void FileBrowser::go(const fs::path& dir) {
    std::error_code ec;
    fs::path abs = fs::absolute(dir, ec);
    if (ec) abs = dir;
    dir_ = abs.lexically_normal();
    // A trailing separator from lexically_normal() ("/home/x/") reads as an
    // empty last component; drop it except at the root.
    if (dir_.has_relative_path() && dir_.filename().empty()) dir_ = dir_.parent_path();
    std::snprintf(path_buf_, sizeof path_buf_, "%s", dir_.string().c_str());
    selected_ = -1;
    refresh();
}

bool FileBrowser::wanted(const fs::path& file) const {
    if (extensions_.empty()) return true;
    const std::string ext = lower(file.extension().string());
    return std::find(extensions_.begin(), extensions_.end(), ext) != extensions_.end();
}

void FileBrowser::refresh() {
    entries_.clear();
    error_.clear();
    std::error_code ec;
    fs::directory_iterator it(dir_, fs::directory_options::skip_permission_denied, ec);
    if (ec) {
        error_ = "cannot read " + dir_.string() + ": " + ec.message();
        return;
    }
    int skipped = 0;
    for (const fs::directory_entry& e : it) {
        const std::string name = e.path().filename().string();
        if (!show_hidden_ && !name.empty() && name[0] == '.') continue;
        std::error_code type_ec;
        const bool dir = e.is_directory(type_ec);
        if (type_ec) { ++skipped; continue; }   // a dangling link, say
        if (!dir && !wanted(e.path())) continue;
        entries_.push_back({name, dir});
    }
    std::sort(entries_.begin(), entries_.end(), [](const Entry& a, const Entry& b) {
        if (a.dir != b.dir) return a.dir;
        return lower(a.name) < lower(b.name);
    });
    if (skipped > 0) error_ = std::to_string(skipped) + " entries could not be read";
}

bool FileBrowser::draw(std::string& picked) {
    if (open_request_) {
        ImGui::OpenPopup(kTitle);
        open_request_ = false;
        open_ = true;
    }
    if (!open_) return false;

    bool done = false;
    const ImVec2 vp = ImGui::GetMainViewport()->Size;
    ImGui::SetNextWindowSize(ImVec2(std::min(760.0f, vp.x * 0.9f), std::min(520.0f, vp.y * 0.85f)),
                             ImGuiCond_Appearing);
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing,
                            ImVec2(0.5f, 0.5f));
    if (!ImGui::BeginPopupModal(kTitle, &open_)) {
        open_ = false;
        return false;
    }

    // Where: up, home, the working directory, and the path itself (Enter goes).
    if (ImGui::Button("Up") && dir_.has_parent_path() && dir_.parent_path() != dir_)
        go(dir_.parent_path());
    ImGui::SameLine();
    if (ImGui::Button("Home")) go(homeDir());
    ImGui::SameLine();
    if (ImGui::Button("Working dir")) {
        std::error_code ec;
        go(fs::current_path(ec));
    }
    ImGui::SameLine();
    ImGui::SetNextItemWidth(-1.0f);
    if (ImGui::InputText("##path", path_buf_, sizeof path_buf_, ImGuiInputTextFlags_EnterReturnsTrue)) {
        std::error_code ec;
        const fs::path typed(path_buf_);
        if (fs::is_directory(typed, ec)) {
            go(typed);
        } else if (fs::is_regular_file(typed, ec)) {
            picked = typed.string();
            done = true;
        } else {
            error_ = "no such folder: " + std::string(path_buf_);
        }
    }

    // The list, folders first. A folder opens on a double click; a file is
    // picked on a double click, or selected and then Open.
    const float footer = ImGui::GetFrameHeightWithSpacing() * 2.0f + ImGui::GetStyle().ItemSpacing.y;
    if (ImGui::BeginChild("##entries", ImVec2(0, -footer), ImGuiChildFlags_Borders)) {
        ImGuiListClipper clipper;
        clipper.Begin(static_cast<int>(entries_.size()));
        int enter = -1;
        while (clipper.Step()) {
            for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i) {
                const Entry& e = entries_[i];
                const std::string label = e.dir ? "[dir]  " + e.name + "/" : "       " + e.name;
                ImGui::PushID(i);
                if (ImGui::Selectable(label.c_str(), selected_ == i,
                                      ImGuiSelectableFlags_AllowDoubleClick)) {
                    selected_ = i;
                    if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) enter = i;
                }
                ImGui::PopID();
            }
        }
        if (enter >= 0) {
            const Entry e = entries_[enter];
            if (e.dir) {
                go(dir_ / e.name);
            } else {
                picked = (dir_ / e.name).string();
                done = true;
            }
        }
        if (entries_.empty() && error_.empty()) ImGui::TextDisabled("(nothing here)");
    }
    ImGui::EndChild();

    if (!error_.empty()) ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.4f, 1.0f), "%s", error_.c_str());
    else if (!extensions_.empty()) {
        std::string filter;
        for (const auto& x : extensions_) filter += (filter.empty() ? "*" : "  *") + x;
        ImGui::TextDisabled("%s", filter.c_str());
    } else {
        ImGui::TextDisabled("all files");
    }

    if (ImGui::Checkbox("Hidden files", &show_hidden_)) refresh();
    ImGui::SameLine();
    const bool file_selected = selected_ >= 0 && selected_ < static_cast<int>(entries_.size()) &&
                               !entries_[selected_].dir;
    const float bw = 96.0f;
    ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(),
                                  ImGui::GetWindowContentRegionMax().x - 2.0f * bw -
                                      ImGui::GetStyle().ItemSpacing.x));
    ImGui::BeginDisabled(!file_selected);
    if (ImGui::Button("Open", ImVec2(bw, 0))) {
        picked = (dir_ / entries_[selected_].name).string();
        done = true;
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("Cancel", ImVec2(bw, 0)) || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
        open_ = false;
        ImGui::CloseCurrentPopup();
    }

    if (done) {
        open_ = false;
        ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
    return done;
}

}  // namespace detail
}  // namespace viewer
}  // namespace cndcam
