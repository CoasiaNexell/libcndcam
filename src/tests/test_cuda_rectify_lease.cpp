// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/rectify.hpp"
#include "check.hpp"
#include <opencv2/core/cuda.hpp>
#include <memory>
#include <vector>

NXTEST_CASE(cuda_rectify_lease) {
    if (cv::cuda::getCudaEnabledDeviceCount() <= 0) return 77;
    cndcam::StereoRectifyParams p;
    p.left.width = p.right.width = 64;
    p.left.height = p.right.height = 48;
    p.left.fx = p.left.fy = p.right.fx = p.right.fy = 100;
    p.left.cx = p.right.cx = 31.5;
    p.left.cy = p.right.cy = 23.5;
    p.baseline_m = .06;
    p.R1[0] = p.R1[4] = p.R1[8] = p.R2[0] = p.R2[4] = p.R2[8] = 1;
    p.P1[0] = p.P1[5] = p.P2[0] = p.P2[5] = 100;
    p.P1[2] = p.P2[2] = 31.5;
    p.P1[6] = p.P2[6] = 23.5;
    p.P1[10] = p.P2[10] = 1;
    std::vector<std::shared_ptr<void>> leases;
    std::vector<cndcam::CudaImageBuffer> views;
    cv::cuda::GpuMat input(48, 64, CV_8UC3);
    const cndcam::CudaImageBuffer image{input.data, 64, 48,
        static_cast<int>(input.step), cndcam::PixelFormat::BGR8, 0};
    {
        cndcam::Rectifier rect(p);
        CHECK(rect.ready());
        for (int i = 0; i < 8; ++i) {
            input.setTo(cv::Scalar::all(i + 1));
            if (!rect.rectifyCuda(image, image)) return 1;
            leases.push_back(rect.cudaOutputLease());
            views.push_back(rect.leftRectCuda());
            CHECK(leases.back() != nullptr);
            for (int j = 0; j < i; ++j) CHECK(views[j].data != views[i].data);
        }
        // Exhaustion drops a new pair, without overwriting leased output.
        CHECK(!rect.rectifyCuda(image, image));
        const void* freed = views[0].data;
        leases[0].reset();
        input.setTo(cv::Scalar::all(99));
        CHECK(rect.rectifyCuda(image, image));
        CHECK(rect.leftRectCuda().data == freed);
    }
    // Retained slots outlive the rectifier, and only the released slot changed.
    for (int i = 1; i < 8; ++i) {
        const auto& v = views[i];
        cv::Mat got;
        cv::cuda::GpuMat(v.height, v.width, CV_8UC3,
            const_cast<void*>(v.data), v.stride).download(got);
        CHECK(cv::norm(got, cv::Mat(got.size(), got.type(), cv::Scalar::all(i + 1)),
                       cv::NORM_INF) == 0);
    }
    return nxtest::report("cuda_rectify_lease");
}
