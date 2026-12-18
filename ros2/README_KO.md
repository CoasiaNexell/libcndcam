# cndcam_ros

[English](README.md) | 한국어

cndcam SDK 카메라를 ROS 2 표준 토픽으로 발행하는 ROS 2 패키지다. USB(CND) 하드웨어 depth 카메라는 노드 하나로 돌고, GMSL(CNS) 스테레오 카메라는 한 컨테이너 안의 Composable Node 두 개로 돈다. 두 계열 모두 같은 토픽 이름으로 발행하므로, 애플리케이션은 어떤 카메라 계열이 돌고 있는지 알 필요가 없다.

## 지원 장치

| 계열 | 모델 | 연결 | depth 계산 위치 | 노드 |
| --- | --- | --- | --- | --- |
| CND | `cnd100`, `cnd110` | USB | 카메라 칩 | `usb_camera_node` |
| CNS | `cns100`, `cns101` | GMSL (Jetson) | 호스트 (정렬 + SGBM 또는 NSDNet) | `gmsl_capture_isp_node` + `stereo_depth_node` |

## 요구 사항

- ROS 2: JetPack 6.x(Ubuntu 22.04)는 Humble, JetPack 7.x(Ubuntu 24.04)는 Jazzy를 쓴다. 아래 예시의 `<distro>`는 `humble` 또는 `jazzy`로 바꾼다.
- cndcam SDK와, SDK가 링크하는 OpenCV 빌드(4.10). SDK 기본 설치 위치는 `/usr/local`이다. 다른 위치에 설치했다면 [사용자 지정 SDK 설치 경로](#사용자-지정-sdk-설치-경로)를 본다.
- GMSL에서 NSDNet 백엔드를 쓸 때: libcndcam 체크아웃의 `resource/models`에 있는 NSDNet 엔진 파일(`nsdnet_*.engine`). `resource/models`는 SDK의 Linux 빌드가 보드의 JetPack에 맞춰 `resource/models_jetpack6.2.1` 또는 `resource/models_jetpack7.2.2`로 거는 링크다. 설치된 SDK와 같은 버전이어야 한다. SDK 설치본에는 들어 있지 않다.
  - 엔진 파일은 만든 TensorRT 버전에 묶인다. 보드의 TensorRT 버전(JetPack 6.x는 10, JetPack 7.x는 11)으로 만든 엔진을 써야 한다. 다른 버전으로 만든 엔진은 불러오지 못한다.
  - JetPack 7.x(TensorRT 11)용 엔진의 동작은 아직 확인하지 않았다.

## 빌드

```bash
source /opt/ros/<distro>/setup.bash   # humble 또는 jazzy
cd <workspace>            # 이 패키지는 <workspace>/src 아래에 둔다
colcon build --packages-select cndcam_ros
source install/setup.bash
```

### 사용자 지정 SDK 설치 경로

예: `$HOME/libcndcam/install`에 설치한 경우. 아래 `<prefix>`는 그 경로다(`bin`, `include`, `lib`가 있는 디렉터리).

**빌드.** `CMakeLists.txt`는 SDK를 `find_package(cndcam_depthcam CONFIG)` 등으로 찾고, 이 패키지들은 `<prefix>/lib/cmake/cndcam_*`에 있다. `CMAKE_PREFIX_PATH`에 `<prefix>`를 주면 된다. 패키지마다 `cndcam_*_DIR`을 따로 줄 필요는 없다. `/usr/local`에도 SDK가 있으면 `CMAKE_PREFIX_PATH`가 우선한다.

```bash
source /opt/ros/<distro>/setup.bash   # humble 또는 jazzy
cd <workspace>
colcon build --packages-select cndcam_ros --cmake-args -DCMAKE_PREFIX_PATH=$HOME/libcndcam/install
source install/setup.bash
```

어느 SDK를 찾았는지는 `build/cndcam_ros/CMakeCache.txt`의 `cndcam_depthcam_DIR`로 확인한다. 이미 `/usr/local`로 빌드한 워크스페이스라면 `--cmake-clean-cache`를 함께 준다. OpenCV 4.10은 여전히 `/usr/local`에서 찾는다.

**실행.** 설치된 노드(`install/cndcam_ros/lib/...`)에는 SDK 경로가 RUNPATH로 들어가지 않는다. SDK 라이브러리 자체는 `$ORIGIN/../lib`로 서로를 찾지만, 노드가 처음 여는 SDK 라이브러리는 동적 링커의 기본 검색 경로에서 찾는다. 그래서 실행 전에 `LD_LIBRARY_PATH`를 지정한다.

```bash
export LD_LIBRARY_PATH=$HOME/libcndcam/install/lib:$LD_LIBRARY_PATH
ros2 launch cndcam_ros camera.launch.py camera_type:=usb
```

없으면 `/usr/local`에 다른 SDK가 있을 때 그쪽이 조용히 로드되고, 없을 때는 `libcndcam_depthcam.so`를 찾지 못해 시작이 실패한다. 실제로 로드된 SDK는 `ldd install/cndcam_ros/lib/libusb_camera_node_component.so | grep cndcam`으로 확인한다.

**영구 설정.** 매번 지정하지 않으려면 다음 중 하나를 쓴다.

- `~/.bashrc`에 위 `export LD_LIBRARY_PATH=...` 줄을 넣는다.
- 빌드할 때 SDK 경로를 노드에 넣는다. 이렇게 빌드하면 `LD_LIBRARY_PATH` 없이 그 SDK를 쓴다. SDK 위치를 옮기면 다시 빌드해야 한다.

  ```bash
  colcon build --packages-select cndcam_ros --cmake-args \
    -DCMAKE_PREFIX_PATH=$HOME/libcndcam/install -DCMAKE_INSTALL_RPATH=$HOME/libcndcam/install/lib
  ```

- 시스템 전체에 등록한다. `sudo`가 필요하고, 같은 이름의 라이브러리가 `/usr/local/lib`에 있으면 어느 쪽이 쓰일지 헷갈리므로 SDK가 한 곳에만 있을 때 쓴다.

  ```bash
  echo "$HOME/libcndcam/install/lib" | sudo tee /etc/ld.so.conf.d/cndcam.conf
  sudo ldconfig
  ```

## 빠른 시작

```bash
# USB 카메라
ros2 launch cndcam_ros camera.launch.py camera_type:=usb

# GMSL 카메라 (NSDNet depth)
ros2 launch cndcam_ros camera.launch.py camera_type:=gmsl model_dir:=<libcndcam>/resource/models

# 좌우 카메라를 직접 지정한 GMSL 카메라
ros2 launch cndcam_ros camera.launch.py camera_type:=gmsl model_dir:=<libcndcam>/resource/models \
  left_serial:=101 right_serial:=100
```

USB 노드는 컴포넌트(`cndcam_ros::UsbCameraNode`)로도 등록돼 있어 사용자 컨테이너에 로드할 수 있다.

노드마다 단독 실행 파일도 있다. `--help`는 카메라를 열지 않고 토픽과 파라미터를 출력한다.

```bash
ros2 run cndcam_ros usb_camera_node --help
ros2 run cndcam_ros gmsl_capture_isp_node --help
ros2 run cndcam_ros stereo_depth_node --help
```

## Launch 인자

`camera.launch.py`는 `config/common.yaml`을 먼저 읽고, 그다음 `config/usb.yaml` 또는 `config/gmsl.yaml`, `params_file`(주었을 때), 마지막으로 아래 값을 적용한다.

설정 파일은 설치된 share 디렉터리(`install/cndcam_ros/share/cndcam_ros/config`)에서 읽는다. 소스의 `config/`를 고친 경우 `colcon build`로 다시 설치해야 반영된다. 다시 빌드하지 않으려면 YAML 사본을 `params_file:=<경로>`로 주거나 `width:=`/`height:=`/`fps:=` 인자를 쓴다.

| 인자 | 기본값 | 설명 |
| --- | --- | --- |
| `camera_type` | `usb` | `usb` 또는 `gmsl` |
| `camera_name` | `camera` | 모든 토픽의 네임스페이스(`/<camera_name>/...`)이자 frame_id 접두사(`<camera_name>_left_optical_frame`, ...) |
| `model_dir` | `""` | GMSL: NSDNet 엔진 폴더. 기본 백엔드 `nsdnet`에서는 반드시 줘야 한다 |
| `engine_table` | 설치된 `config/nsdnet_engines.yaml` | GMSL: NSDNet 엔진 표 파일. 표 내용은 이 파일을 본다 |
| `left_serial`, `right_serial` | `""` | GMSL: 좌우 카메라의 `/dev/video` 번호. 파라미터 절 참조 |
| `gpu_rectify` | `true` | GMSL: GPU에서 정렬하고, 정렬된 쌍을 장치 메모리에 둔 채 depth 엔진에 넘긴다 |
| `use_ipc` | `true` | GMSL: 같은 컨테이너 안 두 노드 사이의 인트라프로세스 통신 |
| `width`, `height`, `fps` | `""` | 캡처 크기/fps. 비우면 YAML 값을 그대로 쓴다(YAML의 `0` = 장치/모델 기본값) |
| `params_file` | `""` | common.yaml과 usb.yaml/gmsl.yaml 다음에 적용할 파라미터 YAML. 다시 빌드할 필요 없음 |

## 토픽

모든 토픽은 `/<camera_name>` 기준 상대 이름이고 `SensorDataQoS`(best effort)를 쓴다.

| 토픽 | 타입 | USB | GMSL |
| --- | --- | --- | --- |
| `left/image_rect` | `sensor_msgs/Image` | `bgr8`, 카메라가 정렬 | `bgr8`, `stereo_depth_node`가 정렬 |
| `left/camera_info` | `sensor_msgs/CameraInfo` | 정렬 후 모델: `K = P`, `D` 비움, `R = I` | 모듈 캘리브레이션 (아래 참조) |
| `depth/image_rect_raw` | `sensor_msgs/Image` | `16UC1` mm, `left/image_rect`에 정렬 | `16UC1` mm, `left/image_rect`에 정렬 |
| `depth/camera_info` | `sensor_msgs/CameraInfo` | `left/camera_info`와 같음 | depth 영상의 정렬 후 모델 |
| `depth/image_color` | `sensor_msgs/Image` | depth를 색으로 표시한 `bgr8` 영상 | 같음 |
| `left/image_raw`, `right/image_raw` | `sensor_msgs/Image` | — | `bgr8`, ISP 후, 정렬 전 |
| `right/camera_info` | `sensor_msgs/CameraInfo` | — | 오른쪽 카메라 캘리브레이션 |

- **frame_id.** `left/*`, `depth/*`는 `<camera_name>_left_optical_frame`, `right/*`(GMSL)는 `<camera_name>_right_optical_frame`이다. TF는 발행하지 않는다. 로봇 장착은 사용자 URDF에서 이 frame까지 정의한다.
- **Depth.** 계산된 값을 그대로 발행하고(후처리 필터를 걸지 않는다. 필요하면 구독 측에서 SDK의 `cndcam_depthfilter`를 쓴다), 측정 실패만 `0`(값 없음, REP-118)이다. 단위는 밀리미터다. 다른 depth 스케일을 보고하는 카메라는 경고를 남긴다.
- **`depth/image_color`.** JET 컬러맵을 적용한다. 색 범위는 캘리브레이션 baseline에 따라 고정이다(40 mm 미만 0.07–0.94 m, 그 외 0.19–2.83 m). 가까우면 파랑, 멀면 빨강, 값 없음은 검정이다. 보기 전용이며, `publish_depth_color:=false`로 없앨 수 있다.
- **GMSL `camera_info`.** `stereo_image_proc` 관례를 따른다. 눈마다 메시지 하나가 그 눈의 `image_raw`와 `image_rect`를 함께 설명한다.
  - `width`, `height`, `K`, `D`는 정렬 전 영상의 값이다.
  - `R`은 정렬 회전이고, `P`는 정렬 후 투영이다.
  - 오른쪽 카메라의 `P[3]`은 `-fx' * baseline`이다.
  - 한 프레임의 네 메시지는 같은 `header.stamp`를 쓴다.
- **구독자가 없는 토픽**은 비용이 거의 없다. 필요한 것만 구독하면 된다.

## 파라미터

기본값은 코드 기본값이다. `camera.launch.py`로 띄울 때는 `config/*.yaml`이 그중 일부를 덮어쓴다(아래 표시).

**해당 파라미터가 있는 노드 공통**

| 이름 | 타입 | 기본값 | 설명 |
| --- | --- | --- | --- |
| `camera_name` | string | `"camera"` | frame_id 접두사. 같은 이름의 launch 인자로 정해진다 |
| `publish_depth_color` | bool | `true` | `false`: `depth/image_color`를 광고하지 않는다. 색 범위는 baseline에 따라 고정이다(토픽 절 참조) |

**`usb_camera_node`**

| 이름 | 타입 | 기본값 | 설명 |
| --- | --- | --- | --- |
| `camera_model` | string | `"cnd110"` | `"cnd100"` 또는 `"cnd110"` |
| `serial` | string | `""` | 여러 대가 연결됐을 때 시리얼로 카메라를 고른다 |
| `width`, `height`, `fps` | int | `0` | `0` = 장치 기본값 |

**`gmsl_capture_isp_node`**

| 이름 | 타입 | 기본값 | 설명 |
| --- | --- | --- | --- |
| `camera_model` | string | `"cns100"` | `"cns100"` 또는 `"cns101"` |
| `left_serial`, `right_serial` | string | `""` | `/dev/video` 번호(`"101"`. `"/dev/video101"`도 받는다). 둘 다 비면 모듈 기본값(왼쪽 `101`, 오른쪽 `100`)을 쓴다. 그 밖에는 둘 다 서로 다른 장치로 줘야 하며, 나머지는 시작 시 거부한다. 노드는 연 눈과 센서 모드를 로그로 남긴다. 예: `eyes: left /dev/video100 (left_serial), right /dev/video101 (right_serial); sensor mode 3, 1920x1080` |
| `module_profile` | string | `""` | SW ISP 모듈 프로필. `""` = 설치된 기본값 |
| `width`, `height`, `fps` | int | `0` | `0` = 모델 기본값(1920x1080). 센서 모드는 SDK가 이 값으로 고른다. 어떤 모드에도 없는 크기면 시작이 실패하고 가능한 모드 목록이 로그에 나온다 |

**`stereo_depth_node`**

| 이름 | 타입 | 기본값 | 설명 |
| --- | --- | --- | --- |
| `depth_backend` | string | `"sgbm"` (`gmsl.yaml`: `"nsdnet"`) | `"sgbm"` 또는 `"nsdnet"` |
| `model_dir` | string | `""` | NSDNet 엔진 폴더. 엔진은 baseline과 정렬 출력 크기로 고른다 |
| `engine_table` | string | 설치된 `config/nsdnet_engines.yaml` | 자동 선택에 쓰는 엔진 표(baseline 그룹, 허용 범위, 크기별 엔진 파일). `model_path`를 주면 읽지 않는다 |
| `model_path` | string | `""` | NSDNet 엔진 파일. `model_dir`보다 우선한다 |
| `min_disparity`, `num_disparities` | int | `0`, `128` | SGBM 탐색 범위 |
| `gpu_rectify` | bool | `true` | CUDA를 지원하는 SDK에서 NSDNet 백엔드일 때 적용된다. 그렇지 않으면 CPU에서 정렬한다. 어느 쪽인지는 시작 로그(`rectify: GPU ...` / `rectify: CPU`)에 나온다 |

## 미들웨어와 원격 수신

이 패키지는 어떤 RMW(`RMW_IMPLEMENTATION`)에서도 동작한다. 카메라를 띄우는 셸과 모든 구독자의 셸에서 같은 RMW를 쓴다. RMW는 다른 프로세스의 구독자에게만 영향을 준다. 두 GMSL 노드는 한 프로세스 안에서 주고받는다.

**같은 호스트**

- **Fast DDS (기본):** 설정할 것이 없다. 프로세스 사이에 공유 메모리를 쓴다.
- **Cyclone DDS + iceoryx 공유 메모리:** 영상 한 장이 들어가는 크기의 풀로 RouDi를 먼저 띄운다(1920x1080 `bgr8` 영상은 약 6.2 MB). 그다음 모든 프로세스에서 공유 메모리를 켠다.

  ```bash
  cat > roudi.toml <<'EOF'
  [general]
  version = 1
  [[segment]]
  [[segment.mempool]]
  size = 16384
  count = 1000
  [[segment.mempool]]
  size = 1048576
  count = 50
  [[segment.mempool]]
  size = 8388608
  count = 16
  EOF
  iox-roudi -c roudi.toml &

  cat > cyclone_shm.xml <<'EOF'
  <CycloneDDS xmlns="https://cdds.io/config">
    <Domain id="any">
      <SharedMemory><Enable>true</Enable></SharedMemory>
    </Domain>
  </CycloneDDS>
  EOF
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI=file://$PWD/cyclone_shm.xml
  ```

- **Zenoh:** 어떤 노드보다 먼저 라우터를 띄운다: `ros2 run rmw_zenoh_cpp rmw_zenohd`. 모든 곳에서 `RMW_IMPLEMENTATION=rmw_zenoh_cpp`를 쓴다.

**다른 기기, 멀티캐스트 없음**

- **Zenoh (영상에 권장):** 카메라 호스트에서 라우터를 띄운다. 원격 기기에서는 다음과 같이 설정한다.

  ```bash
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/<camera-host>:7447"]'
  ```

  원격 쪽은 반드시 `client` 모드로 돌아야 한다. 기본 peer 모드에서는 아무것도 받지 못한다.
- **Fast DDS:** 원격 기기에서만, 카메라 호스트를 initial peer로 적은 파일을 만들고 `FASTRTPS_DEFAULT_PROFILES_FILE`을 그 파일로 지정한다. 이 방식은 큰 best-effort 영상을 UDP로 보내므로 프레임이 많이 빠질 수 있다.

  ```xml
  <profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
    <participant profile_name="peer_camera" is_default_profile="true">
      <rtps><builtin><initialPeersList>
        <locator><udpv4><address><camera-host-ip></address></udpv4></locator>
      </initialPeersList></builtin></rtps>
    </participant>
  </profiles>
  ```

## rviz2로 보기

- `/camera/left/image_rect`에 `Image` 디스플레이를 추가하거나, `DepthCloud` 디스플레이를 추가한다.
  - Topic: `/camera/depth/image_rect_raw`
  - Color Image Topic: `/camera/left/image_rect`
  - Fixed Frame: `camera_left_optical_frame` (TF가 없으므로 영상의 frame_id를 그대로 쓴다)
- raw `16UC1` depth는 `Image` 디스플레이에서 검게 보인다. 대신 `/camera/depth/image_color`를 쓰고, 그 토픽의 Reliability Policy를 `Best Effort`로 둔다.

## 관련 문서

- [DESIGN_KO.md](DESIGN_KO.md)
