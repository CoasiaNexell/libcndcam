// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Device filter entry points for a library built without CUDA: every call
// reports NotSupported, so code written against disparity_filter_cuda.hpp
// links and degrades at run time instead of failing to build.
#include "cndcam/disparity_filter_cuda.hpp"

namespace cndcam::depthfilter::cuda {

namespace {
Status notBuilt(const char* fn) {
    return Status::Error(StatusCode::NotSupported,
                         std::string(fn) + ": cndcam_depthfilter was built without CUDA");
}
} // namespace

bool available() { return false; }

Status toDisparity(const cv::cuda::GpuMat&, double, const DispScale&, cv::cuda::GpuMat&, cv::cuda::Stream&) {
    return notBuilt("toDisparity");
}
Status toDepth(const cv::cuda::GpuMat&, const DispScale&, double, cv::cuda::GpuMat&, cv::cuda::Stream&) {
    return notBuilt("toDepth");
}
Status holeFill(cv::cuda::GpuMat&, const HoleFillParams&, cv::cuda::Stream&) { return notBuilt("holeFill"); }
Status decimate(const cv::cuda::GpuMat&, int, cv::cuda::GpuMat&, cv::cuda::Stream&) {
    return notBuilt("decimate");
}
Status threshold(cv::cuda::GpuMat&, const DispScale&, double, double, cv::cuda::Stream&) {
    return notBuilt("threshold");
}
Status edgePreserving(cv::cuda::GpuMat&, const EdgePreservingParams&, cv::cuda::Stream&) {
    return notBuilt("edgePreserving");
}
Status subsample(const cv::cuda::GpuMat&, int, cv::cuda::GpuMat&, cv::cuda::Stream&) {
    return notBuilt("subsample");
}
Status applySubsampled(cv::cuda::GpuMat&, const cv::cuda::GpuMat&, int, const ApplySubsampledParams&,
                       cv::cuda::Stream&) {
    return notBuilt("applySubsampled");
}

struct TemporalFilter::Impl {
    TemporalParams params;
};
TemporalFilter::TemporalFilter(const TemporalParams& params) : impl_(std::make_unique<Impl>()) {
    impl_->params = params;
}
TemporalFilter::~TemporalFilter() = default;
TemporalFilter::TemporalFilter(TemporalFilter&&) noexcept = default;
TemporalFilter& TemporalFilter::operator=(TemporalFilter&&) noexcept = default;
Status TemporalFilter::process(cv::cuda::GpuMat&, cv::cuda::Stream&) {
    return notBuilt("TemporalFilter::process");
}
void TemporalFilter::reset() {}
Status TemporalFilter::setParams(const TemporalParams& params) {
    impl_->params = params;
    return notBuilt("TemporalFilter::setParams");
}
TemporalParams TemporalFilter::params() const { return impl_->params; }

} // namespace cndcam::depthfilter::cuda
