# CNDCAM SDK Quick Guide

[English](QUICK_GUIDE.md) | 한국어

CNDCAM SDK를 다운로드하고 빌드하여 첫 뎁스 출력을 확인하는 절차를 설명한다. 1장과 2장을 진행한 뒤, 사용할
환경의 장(3~5장)만 따라 한다.

| 카메라 | 환경 |
|---|---|
| CND100, CND110 | [Linux PC, Raspberry Pi](#3-linux-pc-raspberry-pi), [Jetson](#4-jetson), [Windows](#5-windows) |
| CNS100, CNS101 | [Jetson](#4-jetson) |

그 밖의 문서는 [README](../readme.md)를 참조한다.

---

## 1. 다운로드

Git, 인터넷 연결, GitHub SSH 키, 저장소 접근 권한이 필요하다. SSH 키가 없으면
[GitHub 문서](https://docs.github.com/ko/authentication/connecting-to-github-with-ssh)에 따라 키를 만들고 GitHub 계정에
등록한다. CNS 카메라를 사용하려면 드라이버 저장소(cndcam_jetson_bsp)의 접근 권한도 필요하다. 이 저장소는
[드라이버 설치](#43-드라이버-설치-cns용)에서 submodule로 받는다.

```bash
git clone git@github.com:CoasiaNexell/libcndcam.git
cd libcndcam
```

이후의 명령은 모두 libcndcam 디렉토리에서 실행한다. 뷰어는 저장한 프레임을 작업 디렉토리의 `capture/`에 둔다.

---

## 2. 카메라 연결

CND 카메라는 USB로 Linux PC, Raspberry Pi, Windows PC, Jetson 보드에 연결한다. CNS 카메라는 GMSL로 연결하며,
GMSL 확장 보드를 장착한 Jetson 보드가 필요하다.

### 2.1 CND 카메라

카메라의 USB Type-C 포트를 호스트의 USB 3.x 포트에 연결한다. USB 2.0에서는 사용할 수 있는 모드가
제한된다.

<p align="center">
  <img src="images/quick_guide/connect_usb_camera.jpg" alt="CND 카메라의 USB 연결" width="315"><br>Camera
</p>

### 2.2 CNS 카메라

Jetson 보드에 장착한 GMSL 확장 보드(Deserializer Board)와 카메라를 FAKRA 케이블 2개로 연결한다. 다음
그림의 확장 보드는 Waveshare MAX9296A-Board이다. 장치는 카메라 포트로 정해진다.

<div align="center">

<table>
  <tr>
    <td align="center" valign="bottom"><img src="images/quick_guide/connect_gmsl_camera.jpg" alt="카메라의 video101, video100 포트" width="340"></td>
    <td align="center" valign="bottom"><img src="images/quick_guide/connect_gmsl_board.jpg" alt="GMSL 확장 보드" width="440"></td>
  </tr>
  <tr>
    <td align="center">Camera</td>
    <td align="center">Deserializer Board</td>
  </tr>
</table>

</div>

| | Left | Right |
|---|---|---|
| Device | `/dev/video101` | `/dev/video100` |

---

## 3. Linux PC, Raspberry Pi

x86_64 PC와 Raspberry Pi의 절차는 같다.

### 3.1 테스트 환경

| | Linux PC | Raspberry Pi |
|---|---|---|
| 하드웨어 | x86_64 | Raspberry Pi 5 (aarch64) |
| OS | Ubuntu 22.04 | Ubuntu 24.04 |
| GCC | 11.4 | 13.3 |
| CMake | 3.22.1 | 3.28.3 |
| OpenCV | 4.5.4 (ximgproc 포함) | 4.6.0 (ximgproc 포함) |

OpenGL, X11 개발 패키지도 필요하다.

### 3.2 의존성 설치

```bash
sudo apt install build-essential cmake git libopencv-dev libgl-dev \
  libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

### 3.3 빌드

```bash
cmake -S src/standalone -B build
cmake --build build -j
```

### 3.4 실행

```bash
./build/apps/cndcam-viewer
```

창 오른쪽 위의 **CND**를 누르고, Controls 패널의 Devices 섹션에서 카메라를 선택한 뒤 **Apply**를 누른다. 모드를
바꾸려면 Image Mode, Resolution, Frame Rate를 고르고 다시 Apply를 누른다. 다음 그림은 CND110을 실행한 화면이다.

<p align="center">
  <img src="images/user_guide/common_2d.png" alt="CND110 실행 화면" width="1150">
</p>

뷰어의 2D Depth 패널에서 다음을 확인한다.

- **색상:** 가까운 물체는 파란색, 먼 배경은 빨강·노랑 계열로 표시된다.
- **거리:** 패널에 마우스를 올리면 해당 픽셀의 거리가 표시된다 (Distance: 0.916 m). 실제 거리와
  비교한다.
- **무효 영역:** 무늬가 없는 벽, 반사면, 최소 측정 거리보다 가까운 물체에서는 무효 픽셀이 발생할 수 있으며
  검게 표시된다. 화면 전체에 불규칙하게 나타나면 노출과 캘리브레이션을 점검한다.

---

## 4. Jetson

### 4.1 테스트 환경

| | JetPack 6 | JetPack 7 |
|---|---|---|
| 하드웨어 | NVIDIA Jetson Orin | NVIDIA Jetson Orin |
| JetPack | 6.2.1 (L4T R36.4.7) | 7.2.2 (L4T R39.2.2) |
| GCC | 11.4 | 13.3 |
| CMake | 3.22.1 | 3.28.3 |
| CUDA Toolkit | 12.6 | 13.2 |
| TensorRT | 10.3 | 11.4 |
| OpenCV | 4.10.0 | 4.14.0 |

OpenCV는 ximgproc, cudaimgproc, cudawarping을 포함해 빌드한다.

### 4.2 의존성 설치

다음 패키지를 설치한다.

```bash
sudo apt install build-essential cmake git libgl-dev \
  libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

이 가이드는 다음 항목이 보드에 설치되어 있다고 가정한다. 설치 방법은 NVIDIA와 OpenCV 문서를 참조한다.

- CUDA Toolkit
- TensorRT
- OpenCV: `/usr/local`에 설치 (ximgproc, cudaimgproc, cudawarping 포함)

다음 명령으로 설치를 확인한다.

```bash
/usr/local/cuda/bin/nvcc --version
dpkg -l | grep libnvinfer-dev
/usr/local/bin/opencv_version -v | grep -E 'ximgproc|cudaimgproc|cudawarping'
```

### 4.3 드라이버 설치 (CNS용)

CNS 카메라를 사용하려면 nv_s5k3lu 드라이버를 설치한다. CND 카메라만 사용하면 이 절차는 필요하지 않다.

```bash
git submodule update --init
cd resource/driver
tools/build.sh jetson --install --reboot
```

카메라 overlay 설정도 설치 과정에서 함께 된다. 재부팅 후 libcndcam 디렉토리로 돌아와 다음 절을 진행한다. 세부
옵션과 확인 방법은 [드라이버 빌드 가이드](../resource/driver/tools/BUILD_GUIDE.md)를 참조한다.

### 4.4 Nexell SW ISP 설치 (CNS용)

CNS 카메라의 ISP, 자동 노출, 자동 화이트밸런스는 별도 라이브러리인 Nexell SW ISP가 맡는다. `prebuilt/nexell_swisp/`에
JetPack별 패키지로 제공된다(버전 0.10.0: JetPack 6용 `libnexell-swisp_0.10.0+jp6_arm64.deb`, JetPack 7용 `libnexell-swisp_0.10.0+jp7_arm64.deb`).
4.5의 빌드 설정 단계가 이를 설치한다. JetPack 버전을 확인해 해당 패키지를 고르고, 설치된
`libnexell-swisp`와 버전을 비교한다. 설치되어 있지 않거나 다른 버전(더 새 버전 포함)이 설치되어 있으면 설치된 버전을
보여 준 뒤 다음 명령을 실행한다. sudo 비밀번호는 터미널에서 입력한다.

```bash
sudo apt-get install -y --no-remove --allow-downgrades <checkout>/prebuilt/nexell_swisp/libnexell-swisp_0.10.0+jp6_arm64.deb   # JetPack 7은 +jp7
```

JetPack의 CUDA 런타임은 패키지 의존성으로 함께 확인되고, 4.1의 OpenCV 버전(4.2의 `/usr/local` 설치)은 미리 있어야 한다.
없으면 설치 중에 경고가 나온다.

직접 설치하려면 `-DCNDCAM_SWISP_AUTO_INSTALL=OFF`로 설정한다. 이때 패키지가 없거나 다른 버전이면 빌드 설정 단계가
실행할 명령을 보여 주고 멈춘다. 어느 경우든 Jetson 빌드는 맞는 패키지 없이 진행되지 않는다. SW ISP 없이 CND 카메라만
사용하려면 `-DCNDCAM_WITH_JETSON_CAPTURE=OFF`를 추가한다.

`/usr` 아래에 라이브러리, 헤더, CMake 패키지, `share/nexell_swisp/`(카메라 모듈 프로파일과 라이선스)가 설치된다.
`/var/lib/nexell_swisp` 폴더도 만들어진다. 이 보드에서만 쓸 ISP 설정은 여기에 `overrides.yaml`로 둔다
(`/usr/share/nexell_swisp/profiles/overrides_example.yaml` 참조).

### 4.5 빌드

```bash
cmake -S src/standalone -B build -C cmake/jetson.cmake
cmake --build build -j"$(nproc)"
```

`cmake/jetson.cmake`는 CUDA, Jetson 캡처(CNS 카메라), NSDNet을 켜고 테스트 빌드를 끈다. 첫 번째 명령이 Nexell SW ISP를
확인하고 필요하면 설치한다(4.4). 설정 단계 로그의
"Nexell SW ISP: installed libnexell-swisp 0.10.0 matches libnexell-swisp_0.10.0+jp6_arm64.deb"와
"Nexell SW ISP: 0.10.0, /usr/lib/cmake/nexell_swisp"로 맞는 SW ISP를 찾았는지 확인할 수 있다. OpenCV가 `/usr/local`이 아닌
경로에 있으면 첫 번째 명령의 `-C` 앞에 `-DOpenCV_DIR=<OpenCV 경로>/lib/cmake/opencv4`를 추가한다.

### 4.6 실행

CNS 카메라는 먼저 다음 명령으로 장치를 확인한다.

```bash
ls /dev/video101 /dev/video100
```

뷰어를 실행한다.

```bash
./build/apps/cndcam-viewer
```

창 오른쪽 위의 **CND** 또는 **CNS**로 세션을 고른다. CND 세션은 [3.4 실행](#34-실행)과 같다.
CNS 세션은 `apps/config/cndcam_config.yaml`의 `startup` 설정으로 카메라를 연다. 설정을 바꾸려면 Controls 패널에서
고르고 **Apply**를 누른다.

**2D** 탭의 2D Depth 패널에서 뎁스를 확인한다. 출력 확인은 [3.4 실행](#34-실행)과 같다. 다음 그림은 Jetson에서 CNS100을
실행한 화면이다.

<p align="center">
  <img src="images/user_guide/cns_2d.png" alt="CNS100 실행 화면" width="1150">
</p>

### 4.7 설치

소스 트리 없이 뷰어와 SDK를 쓰려면 설치한다.

```bash
sudo cmake --install build                  # /usr/local에 설치
cmake --install build --prefix ~/cndcam     # 다른 경로에 sudo 없이 설치
```

| 설치 위치 | 내용 |
|---|---|
| `<prefix>/bin/cndcam-viewer` | 뷰어 |
| `<prefix>/etc/cndcam/cndcam_config.yaml` | 뷰어 설정. engine 경로가 설치된 engine을 가리킨다 |
| `<prefix>/lib/cndcam/models/*.engine` | 빌드한 JetPack용 NSDNet engine |
| `<prefix>/lib/libcndcam_*.so`, `include/cndcam/`, `lib/cmake/cndcam_*/` | SDK |
| `<prefix>/bin/cndcam_*` | 진단 툴 |

engine과 config의 경로는 서로에 대한 상대경로라 설치 폴더를 통째로 옮겨도 된다. 설치된 뷰어는
`<prefix>/etc/cndcam/cndcam_config.yaml`을 읽는다. 다른 파일은 `--config <파일>`이나 환경변수 `CNDCAM_CONFIG`로 지정한다.
engine은 빌드한 JetPack에서만 맞는다. JetPack을 올렸으면 다시 빌드하고 설치한다(다르면 뷰어가 경고한다). Linux PC에서는
같은 명령이 engine을 뺀 나머지를 설치한다.

---

## 5. Windows

### 5.1 테스트 환경

- Windows, x64
- Visual Studio 2022 (C++를 사용한 데스크톱 개발)
- CMake 3.21 이상
- vcpkg
- OpenCV 4.x (ximgproc 포함)

### 5.2 의존성 설치

Visual Studio 2022와 CMake를 설치한 뒤 다음을 실행한다. 마지막 명령은 OpenCV를 소스에서 빌드하므로
오래 걸린다.

```powershell
git clone https://github.com/microsoft/vcpkg.git C:\vcpkg
C:\vcpkg\bootstrap-vcpkg.bat
C:\vcpkg\vcpkg.exe install opencv4[contrib]:x64-windows glfw3:x64-windows
```

### 5.3 빌드

Developer PowerShell for VS 2022에서 실행한다.

```powershell
cmake -S src\standalone -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

vcpkg가 `C:\vcpkg`가 아닌 경로에 있으면 첫 번째 명령의 `-DCMAKE_TOOLCHAIN_FILE` 경로를 바꾼다.

### 5.4 실행

```powershell
build\apps\Release\cndcam-viewer.exe
```

카메라 선택과 출력 확인은 [3.4 실행](#34-실행)과 같다.

### 5.5 SDK 설치

SDK로 애플리케이션을 빌드하거나 실행하려면 SDK를 설치한다. 기본 설치 경로는 `libcndcam\install`이며 관리자 권한이
필요하지 않다. 다른 경로에 설치하려면 `--prefix <경로>`를 추가한다.

```powershell
cmake --install build --config Release
```

설치 폴더는 다음과 같이 구성된다.

- `include\`: 헤더
- `lib\`: `.lib` 파일과 `lib\cmake\`의 CMake 설정 파일
- `bin\`: 도구, SDK DLL, 필요한 OpenCV 등의 DLL

### 5.6 환경 변수 설정

`<설치 경로>\bin`을 `Path`에 한 번 등록한다. 기본 경로는 `libcndcam\install\bin`이다.

1. 시작 메뉴에서 "환경 변수"를 검색하여 계정의 환경 변수 편집을 연다.
2. 사용자 변수 `Path`를 선택하고 편집 → 새로 만들기에서 `<설치 경로>\bin`을 추가한다.
3. 열려 있는 터미널을 닫고 새로 연다.

등록의 효과는 다음과 같다.

- **애플리케이션 실행:** SDK DLL을 찾는다.
- **애플리케이션 빌드:** CMake가 `Path`의 `...\bin` 위 폴더를 SDK 위치로 본다.

`setx` 명령은 사용하지 않는다. `Path`가 1024자에서 잘릴 수 있다.

### 5.7 SDK로 애플리케이션 만들기

애플리케이션의 `CMakeLists.txt`에 다음을 추가한다. `cndcam_calcdepth`, `cndcam_rectify`, `cndcam_imageviewer` 등 필요한
모듈마다 `find_package`를 추가한다.

```cmake
find_package(cndcam_depthcam REQUIRED)
target_link_libraries(my_app PRIVATE cndcam::depthcam)
```

`Path`를 등록한 뒤 다음 명령으로 빌드한다.

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

기본 경로가 아닌 곳에 설치했다면 `-DCMAKE_PREFIX_PATH=<설치 경로>`를 추가한다. `Path` 등록으로 대신할 수 있다.

OpenCV가 vcpkg가 아닌 곳에 있거나 여러 개 설치되어 있으면, SDK를 빌드할 때와 같은
`-DOpenCV_DIR=<OpenCV 설치 경로>/lib/cmake/opencv4`를 지정한다. 애플리케이션은 SDK를 빌드할 때 사용한 OpenCV와 같은 것을
사용해야 한다.

---

## 참고: 빌드 옵션

기본값이 ON인 주요 빌드 옵션은 다음과 같다.

| 옵션 | 설명 |
|---|---|
| `CNDCAM_BUILD_VIEWER` | 2D·3D 뷰어 (`cndcam_imageviewer`) |
| `CNDCAM_BUILD_APPS` | 뷰어 (`cndcam-viewer`) |
| `CNDCAM_BUILD_RECTIFY` | 렌즈 왜곡 보정과 스테레오 정렬 (`cndcam_rectify`) |
| `CNDCAM_BUILD_CALCDEPTH` | 스테레오 뎁스 계산 (`cndcam_calcdepth`) |
| `CNDCAM_BUILD_PYTHON` | Python 모듈 (`cndcam`), `build/python/`에 생성(Windows: `cndcam_depthcam.dll`과 같은 폴더). Python 개발 파일이 없으면 생략 |
| `CNDCAM_SWISP_AUTO_INSTALL` | Jetson: 빌드 설정 단계에서 Nexell SW ISP 패키지가 없거나 다른 버전이면 설치 (4.4) |
