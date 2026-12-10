# Prebuilt eSP876 layout library

An archive here turns the eSP876 backend on for anyone building this
repository. Without one the backend compiles and links but declines to open the
device -- the device-specific values it needs are not in this repository, they
are in the layout module these archives are built from.

    libcndcam_esp876_layout_<arch>.a

CMake picks up the archive matching `CMAKE_SYSTEM_PROCESSOR` automatically.
`-DCNDCAM_ESP876_LAYOUT_LIB=<path>` overrides it, and
`-DCNDCAM_ESP876_LAYOUT_SRC=<path>` compiles from source instead, which is the
layout owner's build.

## What is in here, and why as a binary

The layout holds device-specific values supplied by the chip vendor that are not
published in source form, including the flash access layout. They ship here as
a compiled archive only; the source stays with its owner. If the archives ever
have to ship through a channel with access control instead, nothing else in the
build has to change.

## Which architectures are here

Only the ones that have been built. An architecture with no archive gets the
stub, so a Jetson build needs an aarch64 archive even when x86_64 is present.

## Building one

On the target architecture, or with a cross toolchain:

    cmake -S private/esp876_layout -B /tmp/layout \
          -DCNDCAM_PUBLIC_INCLUDE=$PWD/src/cndcam_depthcam/src/backends/esp876 \
          -DCMAKE_BUILD_TYPE=Release
    cmake --build /tmp/layout
    cp /tmp/layout/libcndcam_esp876_layout.a \
       prebuilt/esp876_layout/libcndcam_esp876_layout_$(uname -m).a

`private/` is not in this repository; it lives with whoever holds the layout.

The interface in `src/cndcam_depthcam/src/backends/esp876/esp876_layout.hpp` is the ABI
boundary. Keep it stable and an archive outlives a libcndcam release; change it
and every architecture needs rebuilding, so add to it rather than reshaping it.

## Keeping the two in step

Both archives implement the interface in
`src/cndcam_depthcam/src/backends/esp876/esp876_layout.hpp`, and each has to be rebuilt
on its own machine when that interface gains anything. They drift apart whenever
only one of the two is to hand, which is most of the time.

Drift is quiet. An older archive still links -- every function added since
simply reports itself unavailable -- so a stale one costs a capability without
costing a build. On a Jetson that meant reading no calibration at all and
replaying an interleave sequence that had been corrected, with nothing saying
so.

So the build says so: configuring warns when an archive here lacks a function the
header declares, and names the missing ones (it looks for each name among the
archive's symbols; file dates play no part, so a checkout or a comment-only change
to the header does not warn). Rebuild with the command above when it does. The
check does not see a function whose signature changed under the same name.

Last rebuilt: x86_64 and aarch64 2026-11-17 (sparse mode; aarch64 on a Jetson
Orin, L4T R36.4.4, GCC 11.4), Windows AMD64 2026-11-17 (sparse mode; MSVC 2022
Release and Debug).
