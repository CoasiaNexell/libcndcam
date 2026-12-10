// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// A file picker drawn with ImGui: a modal box listing one folder at a time,
// folders first, then the files the extension filter lets through. ImGui has
// none of its own, and a native dialog would need GTK or zenity on the target.
//
// GUI thread only, inside a window's Begin()/End(): open() asks for the box,
// and draw() -- called every frame from the same window -- draws it while it
// is up and returns true once, on the frame a file is picked.
#include <filesystem>
#include <string>
#include <vector>

namespace cndcam {
namespace viewer {
namespace detail {

class FileBrowser {
public:
    // start: a file or folder to begin in; the working directory when it does
    // not exist. extensions: lower case with the dot (".png"); empty: all files.
    void open(const std::string& start, std::vector<std::string> extensions);
    bool draw(std::string& picked);
    bool isOpen() const { return open_ || open_request_; }

private:
    struct Entry {
        std::string name;
        bool dir = false;
    };
    void go(const std::filesystem::path& dir);
    void refresh();
    bool wanted(const std::filesystem::path& file) const;

    bool open_request_ = false;
    bool open_ = false;
    std::filesystem::path dir_;
    std::vector<Entry> entries_;
    std::vector<std::string> extensions_;
    int selected_ = -1;
    bool show_hidden_ = false;
    std::string error_;
    char path_buf_[1024] = {0};
};

}  // namespace detail
}  // namespace viewer
}  // namespace cndcam
