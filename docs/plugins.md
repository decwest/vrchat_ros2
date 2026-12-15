# プラグイン設計

[全体設計](architecture.md)で分けた走行・状態配信・観測を、機体ごとに選べるようにします。ここでのプラグイン名は機能の設計名です。現在、ROS 2の `pluginlib` でロードする自作クラスは [`vrchat_ros2_control/VRChatSystem`](../ros2/vrchat_ros2_control/vrchat_system.xml) です。

## 機能と実装の対応

[Gazeboのシステム名](https://gazebosim.org/api/sim/8/namespacegz_1_1sim_1_1systems.html)に役割を合わせます。Gazeboの共有ライブラリを読み込む必要はありません。

| 設計名 | 担当 | 現在の状態 |
| --- | --- | --- |
| `DiffDrive` | 差動二輪の速度指令を左右の車輪へ配分する | `diff_drive_controller` を利用中。既存の運動計算を再利用する。 |
| `VelocityControl` | 全方位台車の前後・左右・旋回速度から平面姿勢を更新する | [カステラちゃん](castella.md)で使用。車輪ジョイント不要。 |
| `OdometryPublisher` | 運動状態から `Odometry` と動的TFを配信する | diffbotではコントローラーが担当。全方位台車では `velocity_control` ノードが担当。 |
| `PosePublisher` | VRChatで観測した機体の位置・姿勢を時刻とともに配信する | [シェーダーの観測を配信](pose_publisher.md)。Contactは[比較実験用](pose_trial.md)。 |
| `JointStatePublisher` | 可動関節の状態を配信する | diffbotでは `joint_state_broadcaster` を利用中。 |
| `Sensors` | 取付リンクと計測方式を対応付け、観測をROS 2に渡す | 19方向の距離変換を実装済み。[機体RGB-D](camera_trial.md)は同じ画面から取得するため、実験用のPosePublisherと受信処理を共用。汎用の選択機能は未実装。 |

センサーの型は [SDFormat](https://sdformat.org/spec/1.12/sensor/) を参考にします。例えば2D距離計の型は `lidar` とし、計測手段に `VRCRaycast` を選びます。`gpu_lidar` と同等の走査密度や更新周期を仮定しません。`camera`、`depth_camera`、`rgbd_camera` の検証内容は[センサー設計](sensors.md)にまとめています。

## ROS 2との境界

トピック名はルート名前空間での例です。**現行**の行は [diffbotの起動構成](../ros2/vrchat_ros2_examples/launch/diffbot.launch.py) で使用できます。**実験**の行は [PosePublisher](pose_publisher.md) を追加で起動します。**案**の行は今後の設計で、配信元や型の選択を含めて検証します。

| 区分 | トピック | 型 | 配信元 → 利用側 |
| --- | --- | --- | --- |
| 現行 | `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 走行試験 → `diff_drive_controller` |
| 現行 | `/joint_states` | `sensor_msgs/msg/JointState` | `joint_state_broadcaster` → `robot_state_publisher` |
| 現行 | `/diff_drive_controller/odom` | `nav_msgs/msg/Odometry` | `diff_drive_controller` → OSCブリッジ |
| 現行 | `/scan` | `sensor_msgs/msg/LaserScan` | OSCブリッジ → 記録・可視化 |
| 実験 | `/vrchat/pose` | `geometry_msgs/msg/PoseStamped` | `PosePublisher` → 描画姿勢の照合 |
| 実験 | `/vrchat/camera/{color,depth}/image_raw` | `sensor_msgs/msg/Image` | 機体カメラ → RGB・深度の評価 |
| 実験 | `/vrchat/camera/{color,depth}/camera_info` | `sensor_msgs/msg/CameraInfo` | 機体カメラ → 画素と視線の対応付け |
| カステラ | `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | 走行試験 → `VelocityControl` |
| カステラ | `/odom` | `nav_msgs/msg/Odometry` | `velocity_control` → OSCブリッジ |
| 案 | `/ground_truth/pose` | `geometry_msgs/msg/PoseStamped` | 検証済みの `PosePublisher` → 評価処理 |

同じ機体で二つの運動モデルを同時に動かしません。オドメトリの名前が違うだけならリマップで吸収します。`Twist` と `TwistStamped` の変換には、型と時刻の扱いを決めた変換処理が必要です。同じ名前に異なる型を同時に流さない構成を選びます。

## 走行方式の選択

### 差動二輪の例

[車輪の仮想ハードウェア](../ros2/vrchat_ros2_control/src/vrchat_system.cpp)は指令角速度をそのまま車輪の角速度として返し、周期ごとに車輪角度を積分します。コントローラーはその角度から車体のオドメトリを計算します。[現在の設定](../ros2/vrchat_ros2_examples/config/controllers.yaml)は車輪半径0.08 m、車輪間隔0.36 m、指令タイムアウト0.5秒です。通信やスキャン処理がこの計算を待たせないようにします。

### 全方位移動の案

カステラちゃんでは機体座標の `linear.x`（前）、`linear.y`（左）、`angular.z`（反時計回り）を使います。姿勢 `θ` は `odom` から見た機体のヨー角です。速度の単位はm/s、角速度はrad/sです。

```text
dx/dt = cos(θ) vx − sin(θ) vy
dy/dt = sin(θ) vx + cos(θ) vy
dθ/dt = ωz
```

時間切れの指令では速度をゼロにします。姿勢は一度だけ積分し、その同じ状態からオドメトリと表示用の指令を作ります。検証では正面を向いたままの横移動と、左90°旋回後の前進がともに `odom` の正のy方向になることを確認します。

## URDFとXacroの共用

1. **共通の機体記述**にリンク、関節、単位、車輪寸法、センサーの取付姿勢を置きます。
2. **起動先ごとの設定**で運動モデルとセンサー実装を選びます。現行の [diffbot.urdf.xacro](../ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro) は `backend:=vrchat` と `backend:=gazebo` でハードウェア名だけを切り替えます。Gazebo側の確認範囲はURDFの生成と構文検査までです。
3. **Unity Editor**には展開済みのURDFを渡します。[現在のインポーター](../unity/VRChatROS2/Editor/Urdf.cs)は `base_link` を根とし、`laser_link` を含む木構造を読み込みます。外観はbox、sphere、cylinderに対応します。車軸高0.08 m、Ray数、FXの移動範囲にもサンプル固有の値があります。
4. **汎用化時**には任意の根リンク、メッシュとスケール、地面からの高さ、センサー別の取付リンクを扱います。同じ設定からUnityの計測方向とROS 2の配列順・フレームを生成し、二重管理を減らします。

現段階では上記の責務に合わせてパッケージを増やす必要はありません。既存の `control`、`bridge`、`plugins`、`examples` とEditor拡張を使い、計測実験の結果から共通部分を切り出します。動的ロード方式や設定ファイルの書式は未決定です。

[センサーの検証方法](sensors.md) · [開発計画](roadmap.md) · [README](../README.md)
