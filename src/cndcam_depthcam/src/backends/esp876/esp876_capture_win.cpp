// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "esp876_capture_win.hpp"
#include "cndcam/detail/portable_crt.hpp"

#if defined(_WIN32)

#include "esp876_uvc_win.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <mutex>

namespace cndcam {
namespace esp876 {
namespace win {

namespace {

template <class T> void release(T*& p) {
    if (p) {
        p->Release();
        p = nullptr;
    }
}

constexpr int kStreams = 2;
// Frames kept per pin for a caller that has not asked yet. The oldest goes
// first, as a V4L2 queue with every buffer filled would hold the newest.
constexpr std::size_t kQueueDepth = 3;
// Exact fps wins, then the highest rate not above the request, then any rate.
constexpr int kExactFpsRank = 1 << 30;
constexpr int kNotAboveRequestedFpsRank = 1 << 20;

bool debugEnabled() {
    static const bool on = [] {
        const std::string e = cndcam::detail::environmentVariable("CNDCAM_ESP876_WIN_DEBUG");
        return !e.empty() && e.front() != '0';
    }();
    return on;
}

int roundedFps(UINT32 num, UINT32 den) {
    return den ? static_cast<int>((num + den / 2) / den) : 0;
}

bool describe(IMFMediaType* mt, PinFormat& out) {
    GUID sub{};
    if (FAILED(mt->GetGUID(MF_MT_SUBTYPE, &sub))) return false;
    if (sub == MFVideoFormat_YUY2) out.mjpeg = false;
    else if (sub == MFVideoFormat_MJPG) out.mjpeg = true;
    else return false;
    UINT32 w = 0, h = 0, num = 0, den = 0;
    MFGetAttributeSize(mt, MF_MT_FRAME_SIZE, &w, &h);
    MFGetAttributeRatio(mt, MF_MT_FRAME_RATE, &num, &den);
    out.width = static_cast<int>(w);
    out.height = static_cast<int>(h);
    out.fps = roundedFps(num, den);
    return out.width > 0 && out.height > 0;
}

struct Frame {
    std::vector<std::uint8_t> data;
    std::uint64_t timestamp_ns = 0;
};

// The source reader's callback, and the per-pin queues it fills. A COM object
// of its own, so a delivery that races a shutdown still lands on live memory.
class ReaderCallback final : public IMFSourceReaderCallback {
public:
    // --- IUnknown ---
    STDMETHODIMP QueryInterface(REFIID iid, void** out) override {
        if (!out) return E_POINTER;
        if (iid == __uuidof(IUnknown) || iid == __uuidof(IMFSourceReaderCallback)) {
            *out = static_cast<IMFSourceReaderCallback*>(this);
            AddRef();
            return S_OK;
        }
        *out = nullptr;
        return E_NOINTERFACE;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return InterlockedIncrement(&refs_); }
    STDMETHODIMP_(ULONG) Release() override {
        const ULONG n = InterlockedDecrement(&refs_);
        if (n == 0) delete this;
        return n;
    }

    // --- IMFSourceReaderCallback ---
    STDMETHODIMP OnReadSample(HRESULT status, DWORD stream, DWORD flags, LONGLONG timestamp,
                              IMFSample* sample) override {
        IMFSourceReader* again = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stream >= kStreams) return S_OK;
            Pin& pin = pins_[stream];
            pin.read_pending = false;
            if (FAILED(status) || (flags & (MF_SOURCE_READERF_ERROR | MF_SOURCE_READERF_ENDOFSTREAM))) {
                if (debugEnabled())
                    CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "stream %lu: status 0x%08lx flags 0x%lx\n",
                                 stream, static_cast<unsigned long>(status), flags);
                pin.failed = true;
                // What ended the stream: an unplug shows up here (as a failed
                // status), and so does any other error MF will not recover from.
                pin.error = FAILED(status) ? status
                          : (flags & MF_SOURCE_READERF_ENDOFSTREAM) ? MF_E_END_OF_STREAM : E_FAIL;
                cv_.notify_all();
                return S_OK;
            }
            if (sample && pin.active) {
                Frame f = takeSpare(pin);
                if (copyOut(sample, f.data)) {
                    // Sample times are in 100 ns units.
                    f.timestamp_ns = static_cast<std::uint64_t>(timestamp) * 100ull;
                    pin.ready.push_back(std::move(f));
                    while (pin.ready.size() > kQueueDepth) {
                        pin.spare.push_back(std::move(pin.ready.front()));
                        pin.ready.pop_front();
                    }
                    cv_.notify_all();
                } else {
                    pin.spare.push_back(std::move(f));
                }
            }
            // Ask for the next one. A null sample is a stream tick or a
            // format note, never the last word, so it is asked again too.
            if (pin.active && reader_) {
                pin.read_pending = true;
                again = reader_;
                again->AddRef();
            }
        }
        if (again) {
            const HRESULT hr = again->ReadSample(stream, 0, nullptr, nullptr, nullptr, nullptr);
            if (FAILED(hr)) {
                std::lock_guard<std::mutex> lock(mutex_);
                pins_[stream].read_pending = false;
                pins_[stream].failed = true;
                pins_[stream].error = hr;
                cv_.notify_all();
            }
            again->Release();
        }
        return S_OK;
    }
    STDMETHODIMP OnFlush(DWORD) override {
        std::lock_guard<std::mutex> lock(mutex_);
        // A flush cancels the pending reads, so a stopped pin has none left
        // and its next start must ask afresh.
        for (Pin& pin : pins_)
            if (!pin.active) pin.read_pending = false;
        ++flushes_;
        cv_.notify_all();
        return S_OK;
    }
    STDMETHODIMP OnEvent(DWORD, IMFMediaEvent*) override { return S_OK; }

    // --- used by SharedReader / CapturePin ---
    void setReader(IMFSourceReader* r) {
        std::lock_guard<std::mutex> lock(mutex_);
        reader_ = r;
    }

    // Starts delivery on `stream`: the first ReadSample, which each delivery
    // then renews.
    bool start(DWORD stream) {
        IMFSourceReader* r = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            Pin& pin = pins_[stream];
            pin.active = true;
            pin.failed = false;
            pin.error = S_OK;
            if (pin.read_pending || !reader_) return reader_ != nullptr;
            pin.read_pending = true;
            r = reader_;
            r->AddRef();
        }
        const HRESULT hr = r->ReadSample(stream, 0, nullptr, nullptr, nullptr, nullptr);
        r->Release();
        if (FAILED(hr)) {
            std::lock_guard<std::mutex> lock(mutex_);
            pins_[stream].read_pending = false;
            pins_[stream].active = false;
            if (debugEnabled())
                CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "ReadSample(%lu): 0x%08lx\n", stream,
                             static_cast<unsigned long>(hr));
            return false;
        }
        return true;
    }

    // Stops delivery on `stream` and drops what it had queued.
    void stop(DWORD stream) {
        std::lock_guard<std::mutex> lock(mutex_);
        Pin& pin = pins_[stream];
        pin.active = false;
        pin.failed = false;
        pin.error = S_OK;
        for (auto& f : pin.ready) pin.spare.push_back(std::move(f));
        pin.ready.clear();
    }

    std::uint64_t flushCount() {
        std::lock_guard<std::mutex> lock(mutex_);
        return flushes_;
    }
    bool waitFlush(std::uint64_t after, int timeout_ms) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                            [&] { return flushes_ > after; });
    }

    enum class WaitResult { FrameReady, TimedOut, Failed };

    // A ready frame is moved into `out`.
    WaitResult wait(DWORD stream, int timeout_ms, Frame& out) {
        std::unique_lock<std::mutex> lock(mutex_);
        Pin& pin = pins_[stream];
        const bool woke = cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                       [&] { return !pin.ready.empty() || pin.failed; });
        if (!pin.ready.empty()) {
            out = std::move(pin.ready.front());
            pin.ready.pop_front();
            return WaitResult::FrameReady;
        }
        return woke ? WaitResult::Failed : WaitResult::TimedOut;
    }

    // The error that ended an active stream's delivery, or S_OK while it runs.
    HRESULT failure(DWORD stream) {
        std::lock_guard<std::mutex> lock(mutex_);
        const Pin& pin = pins_[stream];
        return pin.active && pin.failed ? pin.error : S_OK;
    }

    // A frame a caller is done with, so its storage is reused.
    void recycle(DWORD stream, Frame&& f) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pins_[stream].spare.size() < kQueueDepth + 2) pins_[stream].spare.push_back(std::move(f));
    }

private:
    struct Pin {
        bool active = false;
        bool read_pending = false;
        bool failed = false;
        HRESULT error = S_OK;
        std::deque<Frame> ready;
        std::vector<Frame> spare;
    };

    ~ReaderCallback() = default;

    static Frame takeSpare(Pin& pin) {
        if (pin.spare.empty()) return Frame{};
        Frame f = std::move(pin.spare.back());
        pin.spare.pop_back();
        return f;
    }

    static bool copyOut(IMFSample* sample, std::vector<std::uint8_t>& out) {
        IMFMediaBuffer* buf = nullptr;
        if (FAILED(sample->ConvertToContiguousBuffer(&buf))) return false;
        BYTE* p = nullptr;
        DWORD n = 0;
        bool ok = false;
        if (SUCCEEDED(buf->Lock(&p, nullptr, &n))) {
            out.assign(p, p + n);
            buf->Unlock();
            ok = true;
        }
        release(buf);
        return ok;
    }

    volatile LONG refs_ = 1;
    std::mutex mutex_;
    std::condition_variable cv_;
    IMFSourceReader* reader_ = nullptr;   // borrowed; SharedReader owns it
    Pin pins_[kStreams];
    std::uint64_t flushes_ = 0;
};

}  // namespace

// The one source reader on a device, held by both pins.
class SharedReader {
public:
    ~SharedReader() {
        if (reader_) {
            // Stop both streams and let the reader cancel its pending reads
            // before it goes, so no delivery is in flight when it does.
            callback_->stop(0);
            callback_->stop(1);
            const std::uint64_t before = callback_->flushCount();
            if (SUCCEEDED(reader_->Flush(MF_SOURCE_READER_ALL_STREAMS)))
                callback_->waitFlush(before, 2000);
            callback_->setReader(nullptr);
        }
        release(reader_);
        release(callback_);
    }

    bool open(std::shared_ptr<UvcDevice> dev, const std::string& node_path) {
        dev_ = std::move(dev);
        callback_ = new ReaderCallback();
        IMFAttributes* attr = nullptr;
        HRESULT hr = MFCreateAttributes(&attr, 2);
        // The payload as the device sends it: raw depth under a YUY2 label must
        // not be colour-converted, and MJPEG is decoded where Linux decodes it.
        if (SUCCEEDED(hr)) hr = attr->SetUINT32(MF_READWRITE_DISABLE_CONVERTERS, TRUE);
        if (SUCCEEDED(hr)) hr = attr->SetUnknown(MF_SOURCE_READER_ASYNC_CALLBACK, callback_);
        // Own the capture source separately from the long-lived XU/controls
        // source. The reader's default shutdown closes both capture streams
        // before the next mode configures the device.
        IMFMediaSource* source = nullptr;
        if (SUCCEEDED(hr)) {
            int err = 0;
            source = createMediaSource(node_path, err);
            if (!source) {
                release(attr);
                CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "capture source: %s\n",
                             cndcam::detail::errorMessage(err).c_str());
                return false;
            }
            hr = MFCreateSourceReaderFromMediaSource(source, attr, &reader_);
            if (FAILED(hr)) source->Shutdown();
        }
        release(source);
        release(attr);
        if (FAILED(hr)) {
            CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "source reader: 0x%08lx\n",
                         static_cast<unsigned long>(hr));
            return false;
        }
        reader_->SetStreamSelection(MF_SOURCE_READER_ALL_STREAMS, FALSE);
        callback_->setReader(reader_);
        return true;
    }

    IMFSourceReader* reader() const { return reader_; }
    ReaderCallback* callback() const { return callback_; }
    std::mutex& mutex() { return mutex_; }

private:
    std::shared_ptr<UvcDevice> dev_;
    IMFSourceReader* reader_ = nullptr;
    ReaderCallback* callback_ = nullptr;
    std::mutex mutex_;   // format and selection changes, one at a time
};

namespace {

std::shared_ptr<SharedReader> acquireReader(const std::string& node_path) {
    int err = 0;
    auto dev = acquireDevice(node_path, err);
    if (!dev) {
        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "cannot open %s: %s\n", node_path.c_str(),
                     cndcam::detail::errorMessage(err).c_str());
        return nullptr;
    }
    static std::mutex registry_mutex;
    static std::map<UvcDevice*, std::weak_ptr<SharedReader>> registry;
    std::lock_guard<std::mutex> lock(registry_mutex);
    if (auto held = registry[dev.get()].lock()) return held;
    UvcDevice* key = dev.get();
    auto r = std::make_shared<SharedReader>();
    if (!r->open(std::move(dev), node_path)) return nullptr;
    registry[key] = r;
    return r;
}

}  // namespace

std::vector<PinFormat> listFormats(const std::string& node_path) {
    std::vector<PinFormat> out;
    int err = 0;
    auto dev = acquireDevice(node_path, err);
    if (!dev) return out;
    IMFPresentationDescriptor* pd = nullptr;
    if (FAILED(mediaSource(*dev)->CreatePresentationDescriptor(&pd))) return out;
    BOOL selected = FALSE;
    IMFStreamDescriptor* sd = nullptr;
    IMFMediaTypeHandler* th = nullptr;
    const DWORD stream = static_cast<DWORD>(streamOf(node_path));
    if (SUCCEEDED(pd->GetStreamDescriptorByIndex(stream, &selected, &sd)) &&
        SUCCEEDED(sd->GetMediaTypeHandler(&th))) {
        DWORD types = 0;
        th->GetMediaTypeCount(&types);
        for (DWORD i = 0; i < types; ++i) {
            IMFMediaType* mt = nullptr;
            if (FAILED(th->GetMediaTypeByIndex(i, &mt))) continue;
            PinFormat f;
            if (describe(mt, f)) out.push_back(f);
            release(mt);
        }
    }
    release(th);
    release(sd);
    release(pd);
    return out;
}

struct CapturePin::Impl {
    std::shared_ptr<SharedReader> shared;
    DWORD stream = 0;
    std::string path;
    int width = 0, height = 0, fps = 0;
    bool mjpeg = false;
    bool streaming = false;
    // Frames handed out and not yet requeued, by slot.
    std::vector<Frame> held;
    std::vector<char> in_use;
};

CapturePin::CapturePin() : impl_(new Impl) {}
CapturePin::~CapturePin() { close(); }

bool CapturePin::open(const std::string& node_path, int width, int height, int fps, bool mjpeg) {
    close();
    auto shared = acquireReader(node_path);
    if (!shared) return false;
    const DWORD stream = static_cast<DWORD>(streamOf(node_path));
    IMFSourceReader* r = shared->reader();
    std::lock_guard<std::mutex> lock(shared->mutex());

    // The exact rate when offered; otherwise the size's highest rate not above
    // it, then any rate the size has -- the rate is advisory on Linux too.
    auto rank = [fps](int f) {
        if (fps > 0 && f == fps) return kExactFpsRank;
        if (fps > 0 && f <= fps) return kNotAboveRequestedFpsRank + f;
        return f;
    };
    IMFMediaType* best = nullptr;
    int best_fps = -1;
    for (DWORD i = 0;; ++i) {
        IMFMediaType* mt = nullptr;
        if (FAILED(r->GetNativeMediaType(stream, i, &mt))) break;
        PinFormat f;
        if (describe(mt, f) && f.mjpeg == mjpeg && f.width == width && f.height == height &&
            (!best || rank(f.fps) > rank(best_fps))) {
            release(best);
            best = mt;
            mt = nullptr;
            best_fps = f.fps;
        }
        release(mt);
    }
    if (!best) {
        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "CndUsbAdapter", "%s offers no %s %dx%d\n", node_path.c_str(),
                     mjpeg ? "MJPG" : "YUY2", width, height);
        return false;
    }
    const HRESULT hr = r->SetCurrentMediaType(stream, nullptr, best);
    release(best);
    if (FAILED(hr)) {
        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "CndUsbAdapter", "set %dx%d@%d on %s: 0x%08lx\n", width, height,
                     best_fps, node_path.c_str(), static_cast<unsigned long>(hr));
        return false;
    }
    if (fps > 0 && best_fps != fps)
        CNDCAM_LOGF(::cndcam::LogLevel::Info, "CndUsbAdapter", "%s asked for %d fps, negotiated %d\n",
                     node_path.c_str(), fps, best_fps);

    impl_->shared = std::move(shared);
    impl_->stream = stream;
    impl_->path = node_path;
    impl_->width = width;
    impl_->height = height;
    impl_->fps = best_fps;
    impl_->mjpeg = mjpeg;
    return true;
}

bool CapturePin::streamOn() {
    Impl& d = *impl_;
    if (!d.shared) return false;
    {
        std::lock_guard<std::mutex> lock(d.shared->mutex());
        const HRESULT hr = d.shared->reader()->SetStreamSelection(d.stream, TRUE);
        if (FAILED(hr)) {
            CNDCAM_LOGF(::cndcam::LogLevel::Warn, "CndUsbAdapter", "select stream %lu: 0x%08lx\n", d.stream,
                         static_cast<unsigned long>(hr));
            return false;
        }
    }
    // Selection already succeeded, so close() must undo it even if the first
    // ReadSample fails. Use the normal stop/flush path for this pin only.
    d.streaming = true;
    if (!d.shared->callback()->start(d.stream)) {
        close();
        return false;
    }
    return true;
}

int CapturePin::dequeue(int timeout_ms, const std::uint8_t*& data, std::size_t& bytes,
                        std::uint64_t* timestamp_ns, bool* timed_out) {
    Impl& d = *impl_;
    if (timed_out) *timed_out = false;
    if (!d.shared || !d.streaming) return -1;
    Frame f;
    const auto result = d.shared->callback()->wait(d.stream, timeout_ms, f);
    if (result != ReaderCallback::WaitResult::FrameReady) {
        if (timed_out) *timed_out = result == ReaderCallback::WaitResult::TimedOut;
        return -1;
    }
    std::size_t slot = 0;
    while (slot < d.in_use.size() && d.in_use[slot]) ++slot;
    if (slot == d.in_use.size()) {
        d.in_use.push_back(0);
        d.held.emplace_back();
    }
    d.held[slot] = std::move(f);
    d.in_use[slot] = 1;
    data = d.held[slot].data.data();
    bytes = d.held[slot].data.size();
    if (timestamp_ns) *timestamp_ns = d.held[slot].timestamp_ns;
    return static_cast<int>(slot);
}

void CapturePin::requeue(int slot) {
    Impl& d = *impl_;
    if (slot < 0 || static_cast<std::size_t>(slot) >= d.in_use.size() || !d.in_use[slot]) return;
    d.in_use[slot] = 0;
    if (d.shared) d.shared->callback()->recycle(d.stream, std::move(d.held[slot]));
    d.held[slot] = Frame{};
}

void CapturePin::close() {
    Impl& d = *impl_;
    if (d.shared) {
        if (d.streaming) {
            d.shared->callback()->stop(d.stream);
            std::lock_guard<std::mutex> lock(d.shared->mutex());
            IMFSourceReader* r = d.shared->reader();
            r->SetStreamSelection(d.stream, FALSE);
            const std::uint64_t before = d.shared->callback()->flushCount();
            if (SUCCEEDED(r->Flush(d.stream))) d.shared->callback()->waitFlush(before, 2000);
        }
        d.shared.reset();
    }
    d.held.clear();
    d.in_use.clear();
    d.streaming = false;
    d.width = d.height = d.fps = 0;
    d.mjpeg = false;
    d.path.clear();
}

bool CapturePin::isOpen() const { return impl_->shared != nullptr; }
long CapturePin::streamError() const {
    const Impl& d = *impl_;
    if (!d.shared || !d.streaming) return 0;
    return static_cast<long>(d.shared->callback()->failure(d.stream));
}
int CapturePin::width() const { return impl_->width; }
int CapturePin::height() const { return impl_->height; }
int CapturePin::fps() const { return impl_->fps; }
bool CapturePin::isMjpeg() const { return impl_->mjpeg; }

}  // namespace win
}  // namespace esp876
}  // namespace cndcam

#endif  // _WIN32
