# 视觉组校内赛 · ChArUco 板识别与位姿解算 实现报告

- **姓名**：师泽亚
- **学号**：2026932029
- **完成日期**：2026-12-25
- **仓库**：https://github.com/shizeya24-lang/HEU-apriltag
- **分支**：`develop`（已合并到 `main`）

---

## 1. 实现思路

### 1.1 软件结构

仓库里有三个 ROS 2 包：

| 包 | 作用 | 来源 |
| --- | --- | --- |
| `interfaces` | 定义 `BoardObservation.msg` 识别状态消息 | 题目提供，未改动 |
| `camera_frame` | 回放视频（`source:=video`）或对接实车相机，发布图像与 `CameraInfo` | 题目提供，未改动 |
| `board_recognition` | **本次实现的识别包**：订阅图像和内参，完成 ChArUco 检测、位姿解算、状态与调试图发布 | 本次新增 |

```
camera_frame / 实车相机
   │ /camera/front/capture       sensor_msgs/Image      (SensorDataQoS, bgr8)
   │ /camera/front/camera_info   sensor_msgs/CameraInfo (SensorDataQoS)
   ▼
board_recognition
   ├─ 缓存 CameraInfo 的 K、D
   ├─ 每帧：灰度化 → detectMarkers → interpolateCornersCharuco → PnP → 平移到板中心
   ├─ 成功才发布 /recognition/board_pose       geometry_msgs/PoseStamped
   ├─ 每帧发布   /recognition/board_observation interfaces/BoardObservation
   └─ 可选发布   /recognition/debug_image      sensor_msgs/Image
```

### 1.2 单帧处理流程

1. 记下收到图像的时间，后面用它判断是否超时。
2. 如果内参还没就绪，就发布一条 `pose_valid=false` 的观测，然后返回。
3. 用 `cv_bridge::toCvShare` 把图像转成 `bgr8` 的 `cv::Mat`。
4. `CharucoDetector` 内部先转灰度，再用 `cv::aruco::detectMarkers` 找 4×4 标记，并用 `cv::aruco::interpolateCornersCharuco` 插值出棋盘角点。
5. `solve_pose` 调用 `cv::aruco::estimatePoseCharucoBoard` 做 PnP，得到 `rvec` 和 `tvec`；再用 `cv::Rodrigues` 换成旋转矩阵，并把原点从板的物理角平移到板中心。
6. 解算成功时更新历史位姿，发布 `PoseStamped`，时间戳沿用图像时间戳。
7. `BoardObservation` 不管成功失败都发，失败时 `pose_valid=false`。
8. 发布调试图：画出标记边框和 ID、角点、坐标轴以及 XYZ 文字；失败但已有历史位姿时显示 `STALE` 和经过的秒数。

### 1.3 板中心平移（本作业的关键点）

OpenCV 的 `CharucoBoard` 把板坐标系原点放在板的物理角上，而作业要求以**板中心**为原点。本题的板是 6 × 6 方格，方格边长 0.15 m，整块板边长 0.9 m，所以板中心在板坐标系里的位置是 `(0.45, 0.45, 0)`。平移关系为：

```
t_center = t_origin + R * (0.45, 0.45, 0)
```

第一张测试图在不平移时算出的距离是 3.055 m，平移后是 3.521 m，平移后的中心投影正好落在纸面中心，说明偏移公式是对的。

### 1.4 状态、超时与时间戳约定

- 订阅和发布的话题都用 `SensorDataQoS().keep_last(1)`：BEST_EFFORT，只保留最新一帧，和回放节点一致。
- `PoseStamped` 只在某帧解算成功时发布，`header` 直接沿用**图像 header**（时间戳 + `camera_frame`）。
- `BoardObservation` 每帧都会发布：
  - 正常帧：`pose_valid` 表示本帧的结果，`input_stale=false`，`header` 沿用图像 header；
  - 超时帧：看门狗每 100 ms 检查一次，超过 `input_timeout_sec` 没有新图像时，`input_stale=true`、`pose_valid=false`、`tag_ids` 为空，`header.stamp` 改用 `now()`；
  - 超时期间 `last_pose`、`last_pose_stamp`、`has_last_pose` 保持不动，不刷新；
  - `pose_age_sec = now() - last_pose_stamp`，按 ROS 时间域计算；从未成功过时填 `-1`。
- 位姿约定：`position` 是板中心在 `camera_frame` 下的坐标，单位是米；`orientation` 是板坐标系（平移到中心后）相对相机的旋转，由 `rvec` 转成旋转矩阵，再转成四元数并归一化。

### 1.5 代码文件

| 文件 | 作用 |
| --- | --- |
| `src/board_recognition/package.xml` | 依赖声明（含 `interfaces`、`cv_bridge`、`libopencv-dev`、`camera_frame`） |
| `src/board_recognition/CMakeLists.txt` | 编译共享库和可执行文件，注册组件，安装 launch |
| `src/board_recognition/include/board_recognition/board_config.hpp` | `BoardConfig` 结构体与配置加载接口 |
| `src/board_recognition/src/board_config.cpp` | 用 `cv::FileStorage` 读 `board.yaml`，映射字典名，建 `CharucoBoard`，算中心偏移 |
| `src/board_recognition/include/board_recognition/charuco_detector.hpp` | `Detection` 结构体与检测器接口 |
| `src/board_recognition/src/charuco_detector.cpp` | 灰度化、标记检测、ChArUco 角点插值、tag ID 整理 |
| `src/board_recognition/include/board_recognition/pose_solver.hpp` | `PoseResult` 与解算接口 |
| `src/board_recognition/src/pose_solver.cpp` | PnP 解算、Rodrigues、板中心平移 |
| `src/board_recognition/include/board_recognition/recognition_node.hpp` | 识别节点类声明（参数、状态、ROS 接口） |
| `src/board_recognition/src/recognition_node.cpp` | 主流程：订阅、内参缓存、状态维护、发布和画调试图 |
| `src/board_recognition/src/main.cpp` | `rclcpp::spin` 入口 |
| `src/board_recognition/launch/recognition.launch.py` | `source:=video/live` 两种启动模式 |

---

## 2. 板坐标轴方向

- 板坐标系沿用 OpenCV `CharucoBoard` 的右手系定义，**原点平移到板中心**：
  - **+X**：沿棋盘方格列方向（板面内，从板的左侧到右侧）；
  - **+Y**：沿棋盘方格行方向（板面内，从板的上侧到下侧）；
  - **+Z = X × Y**：垂直于板面，方向由右手定则决定。
- 位姿在 `camera_frame` 相机光学坐标系中表达：相机 **X 向右、Y 向下、Z 向前**。
- 板子正向面对相机时，板 +X、+Y、+Z 分别与相机 +X、+Y、+Z 近似同向（板 +Z 指向远离相机的一侧）。
  实际视频里板子贴在墙上，相对相机有倾斜和旋转，旋转矩阵每帧都在变。以第一张测试图为例，旋转矩阵三列（板 X、Y、Z 轴在相机系下的方向）为：

  ```
  X ≈ ( 0.588,  0.185,  0.787)
  Y ≈ (-0.125, -0.941,  0.315)
  Z ≈ ( 0.799, -0.283, -0.530)
  ```

- 调试图中的红、绿、蓝箭头分别对应板 **X、Y、Z** 轴，从平移后的**板中心**画出。
- 这张图对应的板中心位置是 `t_center = (-0.143, -0.066, 3.518) m`，距离约 3.521 m。

---

## 3. 编译与启动

### 3.1 测试环境

- Ubuntu 22.04（WSL2）
- ROS 2 Humble
- OpenCV 4.5.4（含 `aruco` 模块，`libopencv-contrib-dev`）
- g++ 11.4、CMake 3.22

缺少回放依赖时先安装：

```bash
sudo apt update
sudo apt install -y ros-humble-camera-info-manager
# 或按题目说明：
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
```

### 3.2 编译

```bash
cd ~/repos/HEU-apriltag
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1      # WSL2 下建议设置，避免 DDS 发现慢
colcon build --symlink-install
source install/setup.bash
```

### 3.3 视频模式（调试）

```bash
cd ~/repos/HEU-apriltag
source install/setup.bash
ros2 launch board_recognition recognition.launch.py source:=video \
  video_path:="$PWD/media/Video_20261122192405053.avi" \
  camera_info_url:="file://$PWD/config/DA3113952.yaml" \
  board_yaml:="$PWD/config/board.yaml"
```

常用参数：`input_timeout_sec:=0.5`（默认 0.5）、`axis_length_m:=0.1`（默认 0.1）、`publish_debug_image:=true`、`loop:=true`。
也可以只启动题目提供的回放 launch，再单独运行识别节点：

```bash
ros2 run board_recognition board_recognition_node --ros-args \
  -p board_yaml:="$PWD/config/board.yaml"
```

### 3.4 实车模式（`source:=live`）

```bash
ros2 launch board_recognition recognition.launch.py source:=live \
  board_yaml:="$PWD/config/board.yaml"
```

`source:=live` 只启动识别节点，不会自己打开相机；需要已有的相机驱动节点把图像和 `CameraInfo` 发布到 `/camera/front/capture` 和 `/camera/front/camera_info`，用 SensorDataQoS。如果相机驱动的话题名不同，可以用 `image_topic` 和 `camera_info_topic` 指定：

```bash
ros2 launch board_recognition recognition.launch.py source:=live \
  board_yaml:="$PWD/config/board.yaml" \
  image_topic:=/你的图像话题 \
  camera_info_topic:=/你的标定话题
```

如果只有图像、没有有效的 `CameraInfo`，调试图和 `BoardObservation` 仍会发布（`pose_valid=false`），要等内参有效后才会解算位姿。

`video` 和 `live` 两种模式共用 `board_recognition_node` 的同一份识别代码，区别只是要不要额外启动回放节点。

### 3.5 查看输出

```bash
# 位姿（每次只取一条）
ros2 topic echo /recognition/board_pose --once --qos-reliability best_effort
# 识别状态
ros2 topic echo /recognition/board_observation --once --qos-reliability best_effort
# 调试图
ros2 run rqt_image_view rqt_image_view /recognition/debug_image
```

> 注意：本作业的话题用的是 `SensorDataQoS`（BEST_EFFORT），`ros2 topic echo` 默认是 RELIABLE，得加上 `--qos-reliability best_effort` 才能收到。

---

## 4. 测试结果

### 4.1 离线图片测试

用 `config/board.yaml` 和 `config/DA3113952.yaml` 的配置，通过同样的 OpenCV 4.5.4 API 对三张 BMP 实拍图做了测试：

| 图片 | 检出 marker | ChArUco 角点 | 解算结果 | 板中心 tvec (m) | 距相机 (m) |
| --- | --- | --- | --- | --- | --- |
| `Image_20261122192618491.bmp` | 16 | 19 | 成功 | (-0.143, -0.066, 3.518) | 3.521 |
| `Image_20261122192626869.bmp` | 12 | 14 | 成功 | (0.091, 0.014, 3.471) | 3.472 |
| `Image_20261122192652741.bmp` | 10 | 4 | 失败（角点不足/共线，未解出） | — | — |

三张图检出的 marker ID 都在 0–17 内，与 `board.yaml`（`DICT_4X4_50`、6×6、0.15 m、0.12 m、默认 ID 0–17）一致。第三张图只插值出 4 个角点，`estimatePoseCharucoBoard` 返回失败，`pose_valid=false`，正好用来验证失败分支。

### 4.2 编译与视频回放测试

- `colcon build --symlink-install`：`board_recognition` 编译耗时 22.0 s，0 错误 0 警告。
- 测试视频：1440 × 1080，98.95 FPS，1944 帧。
- 运行日志示例：`tag=16 charuco=19 pose=OK`、`tag=13 charuco=11 pose=OK`、`tag=15 charuco=17 pose=OK`、`tag=17 charuco=23 pose=OK`。
- 一帧 `PoseStamped` 示例：`position=(0.033, -0.131, 3.591) m`，`header.frame_id=camera_frame`，时间戳等于对应图像时间戳。
- 调试图（实际运行时抓的）：绿色边框和 marker ID、蓝色 ChArUco 角点编号、板中心红/绿/蓝 X/Y/Z 轴、左上角 XYZ（米）：

![调试图](docs/debug_frame.jpg)

### 4.3 状态与超时（STALE）测试

正常运行（回放节点在跑）：

- `pose_valid=true`，`has_last_pose=true`，`input_stale=false`，`tag_ids` 包含检出的 ID（如 0–17）。

停掉回放节点（模拟图像源断开），等超过 0.5 s 后：

- `input_stale=true`，`pose_valid=false`，`has_last_pose=true`；
- `last_pose` 仍是上一次的有效值，`last_pose_stamp` 保持原图像时间戳；
- `pose_age_sec` 持续增长（实测 10.75 s）；
- `tag_ids` 为空；
- `header.stamp` 是当前 ROS 时间（和 `last_pose_stamp` 不同）；
- `/recognition/board_pose` 不再发布新消息。

重新收到图像后，`input_stale` 恢复为 `false`，可以重新解算并发布位姿。

---

## 5. 说明与已知问题

1. `board.yaml` 首行是 `%YAML:1.0`，这是 OpenCV FileStorage 的格式，必须用 `cv::FileStorage` 读取，换成 yaml-cpp 会解析失败。
2. `detectMarkers` 只接受灰度图；`estimatePoseCharucoBoard` 失败时不保证会写 `rvec/tvec`，要先判断返回值。
3. 所有话题都用 `SensorDataQoS`，`ros2 topic echo` 要加 `--qos-reliability best_effort`。
4. WSL2 下建议 `export ROS_LOCALHOST_ONLY=1`，否则节点发现可能要等约 20 秒。
5. 回放节点启动时会打印 `[video_camera] does not match DA3113952 in file ...` 的 WARN。这是 `camera_info_manager` 在比较相机名，K、D 都读对了，不影响识别。
6. `media/` 下的测试素材和 `作业资料/` 都只在本地保存，没有提交到 git（通过本地 `.git/info/exclude` 排除）；`build/`、`install/`、`log/` 由原 `.gitignore` 忽略。
7. 在 WSL2 上启动（尤其第一次）可能要等 1–2 秒才收到第一帧，偶尔冷启动需要几秒，这是 DDS 初始化延迟，和识别逻辑无关。

---

## 6. 提交记录

开发过程中按功能分多次提交到 `develop` 分支，完成后将 `develop` 合并到 `main`：

- `feat(build): 新建 board_recognition 包骨架`
- `feat(config): 解析 board.yaml 并构建 CharucoBoard`
- `feat(detect): 检测 ArUco 标记并插值 ChArUco 角点`
- `feat(pose): PnP 解算板位姿并平移到板中心`
- `feat(node): 实现识别节点、状态发布与调试图`
- `docs: 用实现报告替换 README`
