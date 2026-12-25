# 视觉组校内赛 · ChArUco 板识别与位姿解算 实现报告

- **姓名**：师泽亚
- **学号**：2026932029
- **完成日期**：2026-12-25
- **仓库**：https://github.com/shizeya24-lang/HEU-apriltag
- **分支**：`develop`（已合并到 `main`）

---

## 1. 实现思路

### 1.1 软件结构

仓库由三个 ROS 2 包组成：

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

1. 记录收到图像的时间（用于超时判断）。
2. 内参尚未就绪 → 发布 `pose_valid=false` 的观测后返回。
3. `cv_bridge::toCvShare` 把图像转为 `bgr8` 的 `cv::Mat`。
4. `CharucoDetector`：转灰度 → `cv::aruco::detectMarkers` 检测 4×4 标记 → `cv::aruco::interpolateCornersCharuco` 插值棋盘角点。
5. `solve_pose`：`cv::aruco::estimatePoseCharucoBoard` 做 PnP，得到 `rvec`、`tvec`；`cv::Rodrigues` 转旋转矩阵；把原点从板的物理角平移到板中心。
6. 解算成功时更新历史位姿并发布 `PoseStamped`（沿用图像时间戳）。
7. 无论成功失败都发布 `BoardObservation`；失败时 `pose_valid=false`。
8. 发布调试图：标记边框/ID、角点、坐标轴、XYZ 文字；失败但有历史位姿时显示 `STALE` 和秒数。

### 1.3 板中心平移（本作业的关键点）

OpenCV 的 `CharucoBoard` 板坐标系原点在板的物理角，而作业要求位姿以**板中心**为原点。本题板为 6 × 6 方格、方格边长 0.15 m，板边长 0.9 m，所以板中心在板坐标系里的坐标是 `(0.45, 0.45, 0)`。位姿平移关系为：

```
t_center = t_origin + R * (0.45, 0.45, 0)
```

实测第一张测试图不平移时距离 3.055 m，平移后为 3.521 m，且平移后点投影正好落在纸面中心，验证了偏移公式正确。

### 1.4 状态、超时与时间戳约定

- 所有话题（订阅和发布）都使用 `SensorDataQoS().keep_last(1)`：BEST_EFFORT、只保留最新一帧，和回放节点一致。
- `PoseStamped` 只在某帧解算成功时发布，`header` 直接沿用**图像 header**（时间戳 + `camera_frame`）。
- `BoardObservation` 每帧都发布：
  - 正常帧：`pose_valid` 表示本帧结果，`input_stale=false`，`header` 沿用图像 header；
  - 超时帧（看门狗每 100 ms 检查，超过 `input_timeout_sec` 无新图像）：`input_stale=true`、`pose_valid=false`、`tag_ids` 为空、`header.stamp=now()`；
  - 超时时 `last_pose`、`last_pose_stamp`、`has_last_pose` **保持不变**（不刷新）；
  - `pose_age_sec = now() - last_pose_stamp`（ROS 时间域），从未成功过为 `-1`。
- 位姿约定：`position` 为板中心在 `camera_frame` 下的坐标（米）；`orientation` 为板坐标系（平移到中心后）相对相机系的旋转，由 `rvec` 转旋转矩阵再转四元数并归一化。

### 1.5 代码文件

| 文件 | 作用 |
| --- | --- |
| `src/board_recognition/package.xml` | 依赖声明（含 `interfaces`、`cv_bridge`、`libopencv-dev`、`camera_frame`） |
| `src/board_recognition/CMakeLists.txt` | 编译共享库、可执行文件、注册组件、安装 launch |
| `include/board_recognition/board_config.hpp` | `BoardConfig` 结构体与配置加载接口 |
| `src/board_recognition/board_config.cpp` | 用 `cv::FileStorage` 读 `board.yaml`、字典名映射、建 `CharucoBoard`、计算中心偏移 |
| `include/board_recognition/charuco_detector.hpp` | `Detection` 结构体与检测器接口 |
| `src/board_recognition/charuco_detector.cpp` | 灰度化、标记检测、ChArUco 角点插值、tag ID 整理 |
| `include/board_recognition/pose_solver.hpp` | `PoseResult` 与解算接口 |
| `src/board_recognition/pose_solver.cpp` | PnP 解算、Rodrigues、板中心平移 |
| `include/board_recognition/recognition_node.hpp` | 识别节点类声明（参数、状态、ROS 接口） |
| `src/board_recognition/recognition_node.cpp` | 节拍流程：订阅、内参缓存、状态机、发布、调试图绘制 |
| `src/board_recognition/src/main.cpp` | `rclcpp::spin` 入口 |
| `src/board_recognition/launch/recognition.launch.py` | `source:=video/live` 两种启动模式 |

---

## 2. 板坐标轴方向

- 板坐标系沿用 OpenCV `CharucoBoard` 的右手系定义，**原点平移到板中心**：
  - **+X**：沿棋盘方格列方向（板面内，从板的左侧到右侧）；
  - **+Y**：沿棋盘方格行方向（板面内，从板的上侧到下侧）；
  - **+Z = X × Y**：垂直于板面，方向由右手定则决定。
- 位姿以 `camera_frame` 相机光学坐标系表达：相机 **X 向右、Y 向下、Z 向前**。
- 当板子正向面对相机时，板 +X、+Y、+Z 分别与相机 +X、+Y、+Z 近似同向（板 +Z 指向远离相机的一侧）。
  实际视频中板子贴墙且相对相机有倾斜/旋转，旋转矩阵每帧变化。例如第一张测试图的旋转矩阵三列（板 X、Y、Z 轴在相机系下的方向）为：

  ```
  X ≈ ( 0.588,  0.185,  0.787)
  Y ≈ (-0.125, -0.941,  0.315)
  Z ≈ ( 0.799, -0.283, -0.530)
  ```

- 调试图中红、绿、蓝箭头分别表示板 **X、Y、Z** 轴，箭头从平移后的**板中心**出发。
- 第一张测试图 R 矩阵下，板中心位置 `t_center = (-0.143, -0.066, 3.518) m`，距离 ≈ 3.521 m。

---

## 3. 编译与启动

### 3.1 测试环境

- Ubuntu 22.04（WSL2）
- ROS 2 Humble
- OpenCV 4.5.4（含 `aruco` 模块，`libopencv-contrib-dev`）
- g++ 11.4、CMake 3.22

如缺少回放依赖，先安装：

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
也可以用题目提供的回放 launch 单独起回放，再单独运行：

```bash
ros2 run board_recognition board_recognition_node --ros-args \
  -p board_yaml:="$PWD/config/board.yaml"
```

### 3.4 实车模式（`source:=live`）

```bash
ros2 launch board_recognition recognition.launch.py source:=live \
  board_yaml:="$PWD/config/board.yaml"
```

`video` 和 `live` 两种模式共用 `board_recognition_node` 的同一份识别代码，差别只在是否额外启动回放节点。

### 3.5 查看输出

```bash
# 位姿（每次只取一条）
ros2 topic echo /recognition/board_pose --once --qos-reliability best_effort
# 识别状态
ros2 topic echo /recognition/board_observation --once --qos-reliability best_effort
# 调试图
ros2 run rqt_image_view rqt_image_view /recognition/debug_image
```

> 注意：本作业话题用 `SensorDataQoS`（BEST_EFFORT），`ros2 topic echo` 默认是 RELIABLE，必须加 `--qos-reliability best_effort` 才能收到。

---

## 4. 测试结果

### 4.1 离线图片测试

使用 `config/board.yaml` 和 `config/DA3113952.yaml`，用相同 OpenCV 4.5.4 API 对三张 BMP 实拍图测试：

| 图片 | 检出 marker | ChArUco 角点 | 解算结果 | 板中心 tvec (m) | 距相机 (m) |
| --- | --- | --- | --- | --- | --- |
| `Image_20261122192618491.bmp` | 16 | 19 | 成功 | (-0.143, -0.066, 3.518) | 3.521 |
| `Image_20261122192626869.bmp` | 12 | 14 | 成功 | (0.091, 0.014, 3.471) | 3.472 |
| `Image_20261122192652741.bmp` | 10 | 4 | 失败（角点不足/共线，未解出） | — | — |

三张图检出的 marker ID 均在 0–17 内，与 `board.yaml`（`DICT_4X4_50`、6×6、0.15 m、0.12 m、默认 ID 0–17）匹配。第三张图只有 4 个插值角点，`estimatePoseCharucoBoard` 返回失败，`pose_valid=false`，可用于验证失败分支。

### 4.2 编译与视频回放测试

- `colcon build --symlink-install`：`board_recognition` 编译 22.0 s，0 错误 0 警告。
- 测试视频：1440 × 1080，98.95 FPS，1944 帧。
- 运行日志示例：`tag=16 charuco=19 pose=OK`、`tag=13 charuco=11 pose=OK`、`tag=15 charuco=17 pose=OK`、`tag=17 charuco=23 pose=OK`。
- 一帧 `PoseStamped` 示例：`position=(0.033, -0.131, 3.591) m`，`header.frame_id=camera_frame`，时间戳等于对应图像时间戳。
- 调试图（实际运行抓取）：绿色边框 + marker ID、蓝色 ChArUco 角点编号、板中心红/绿/蓝 X/Y/Z 轴、左上角 XYZ（米）：

![调试图](docs/debug_frame.jpg)

### 4.3 状态与超时（STALE）测试

正常运行（回放节点在跑）：

- `pose_valid=true`，`has_last_pose=true`，`input_stale=false`，`tag_ids` 含检出 ID（如 0–17）。

停止回放节点（模拟图像源断开）后等待超过 0.5 s：

- `input_stale=true`，`pose_valid=false`，`has_last_pose=true`；
- `last_pose` 保持上一次有效值不变，`last_pose_stamp` 保持原图像时间戳；
- `pose_age_sec` 持续增长（实测 10.75 s）；
- `tag_ids` 为空；
- `header.stamp` 为当前 ROS 时间（与 `last_pose_stamp` 不同）；
- `/recognition/board_pose` 不再发布新消息。

重新收到图像后，`input_stale` 恢复 `false`，可重新解算并发布位姿。

---

## 5. 说明与已知问题

1. `board.yaml` 首行是 `%YAML:1.0`，属于 OpenCV FileStorage 格式，必须用 `cv::FileStorage` 读取，不能换 yaml-cpp。
2. `detectMarkers` 只接受灰度图；`estimatePoseCharucoBoard` 失败时不会保证写 `rvec/tvec`，必须先判断返回值。
3. 所有话题使用 `SensorDataQoS`；`ros2 topic echo` 需要加 `--qos-reliability best_effort`。
4. 在 WSL2 中运行建议 `export ROS_LOCALHOST_ONLY=1`，可避免节点发现等待约 20 秒的问题。
5. 回放节点启动时会打印 `[video_camera] does not match DA3113952 in file ...` 的 WARN，这是 `camera_info_manager` 对相机名的比较警告，内参（K、D）读取正确，不影响识别。
6. `media/` 下的测试素材未提交到 git（已通过本地 `.git/info/exclude` 排除）；`作业资料/` 同样仅本地保存，不进入仓库。`build/`、`install/`、`log/` 由原 `.gitignore` 忽略。
7. 启动（尤其在 WSL2 首次）可能需要等待 1–2 秒完成节点发现后才会开始收到第一帧；偶尔冷启动需要数秒，属 DDS 初始化延迟，不是识别逻辑错误。

---

## 6. 提交记录

开发过程中按功能分多次提交到 `develop` 分支，提交完成后将 `develop` 合并到 `main`：

- `feat(build): 新建 board_recognition 包骨架`
- `feat(config): 解析 board.yaml 并构建 CharucoBoard`
- `feat(detect): 检测 ArUco 标记并插值 ChArUco 角点`
- `feat(pose): PnP 解算板位姿并平移到板中心`
- `feat(node): 实现识别节点、状态发布与调试图`
- `docs: 用实现报告替换 README`
