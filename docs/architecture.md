# 全体設計

目標は、同じ機体記述とROS 2アプリケーションを使って、Gazeboでも既存のVRChatワールドでも走行実験ができることです。VRChatでの実験は、Windows版VRChatとROS 2だけで始められるようにします。

実験者は自分のアバターを装着し、ロボットを床に置いて横を歩きます。ロボットはアバターに組み込まれていますが、原点を固定した後は実験者が振り向いても機体の向きやカメラの視野が変わらないことを目指します。ワールドの改修、専用Udon、ロボット用の別アカウントは前提にしません。

## 試作機で動いている経路

[diffbotの起動手順と実験記録](../README.md)に対応します。Unity Editorはアバターの作成時に使います。実験中の計測はVRChatクライアントで行います。

```mermaid
flowchart TB
    subgraph ros["ROS 2（WSL 2・Docker）"]
        command["走行試験"] -->|/cmd_vel| controller["diff_drive_controller"]
        controller -->|車輪の速度指令| wheels["VRChatSystem"]
        wheels -->|車輪の角度と角速度| controller
        controller -->|/diff_drive_controller/odom| bridge["OSCブリッジ"]
        bridge -->|/scan| consumer["記録・可視化"]
        observation["PosePublisher（任意）"] -->|姿勢・RGB-D| consumer
    end
    subgraph win["Windows版VRChat"]
        fx["FXと固定アンカー"] --> robot["diffbot"]
        robot --> laser["laser_link の VRCRaycast"]
        world["ワールドのコライダー"] --> laser
        robot --> panel["姿勢マーカー・機体カメラ"]
    end
    bridge -->|UDP 9000 位置・姿勢| fx
    laser -->|UDP 9001 距離比| bridge
    panel --> reader["Windows側で画面を復号"]
    reader -->|UDP 9010| observation
```

- **生成時**　[Unity Editor拡張](../unity/VRChatROS2/Editor/RobotInstaller.cs)が展開済みURDFから複製アバターに機体、FX、Constraint、Rayを作ります。アバターに独自の実行時スクリプトは付けません。
- **走行時**　[コントローラー](../ros2/vrchat_ros2_examples/config/controllers.yaml)が車輪状態からオドメトリを更新します。[ブリッジ](../ros2/vrchat_ros2_bridge/vrchat_ros2_bridge/node.py)がその姿勢を送信し、受信した距離比から `LaserScan` を配信します。通信処理は車輪の制御ループの外に置きます。
- **観測時**　[PosePublisher](pose_publisher.md)はシェーダーから読んだ描画姿勢を配信します。[機体カメラ](camera_trial.md)を追加した場合はRGB、深度、内部パラメーターも配信します。走行指令とは独立に検査し、画像が欠けても姿勢だけで記録を続けられます。
- **検証範囲**　1クライアントのBuild & Testで前進・左旋回と距離変化、描画姿勢とRGB-Dの受信を確認しました。別の参加者から見た機体の位置、プレイヤーの検出、Nav2の動作は未検証です。

## 初期の運動モデル

平らな床で車体の前後・左右移動とヨー回転を扱います。差動二輪では横速度を使いません。重力、滑り、摩擦、接触反力、衝突による強制停止はモデルに含めません。

例えば壁まで1 mの地点で2 m前進する指令を出すと、距離計が壁を検出しても運動モデルは進み続けます。回避実験ではNav2が観測を使って速度指令を変えたことを記録します。将来、衝突で移動量を制限する場合は、制限後の状態を表示とオドメトリの両方に使います。

## 位置・姿勢の基準

| 値 | 基準と用途 |
| --- | --- |
| 運動モデル上の位置・姿勢 | 初期姿勢からの移動量。表示の指令元であり、理想的な運動を仮定するナビゲーションで利用する。VRChat未接続でも進む。 |
| VRChatで観測した機体の位置・姿勢 | [実験用アバター](pose_trial.md)で描画時のワールド座標とContactによる原点からの相対座標を読み、指令と照合する。 |
| ワールド内の地図 | 障害物や目標地点の座標。自己位置を既知と仮定しても地図は別途必要になる。 |

### 原点と軸

試作機では `VRCROS_Lock` でアンカーをワールドに固定し、等倍時にその1 m前方をロボットの原点とします。アンカーの向きが実験開始時の前方です。ROSの前・左・上をUnityの前・左・上へ写すと、[URDFの位置変換](../unity/VRChatROS2/Editor/Urdf.cs)は `(X, Y, Z) = (-y, z, x)` です。

[OSC変換](../ros2/vrchat_ros2_bridge/vrchat_ros2_bridge/osc.py)は、この原点からの平面移動を各軸5 m、ヨー角をπ radで正規化します。例えば前に2 m、左に1 m、左旋回90°なら `X = -0.2`、`Z = 0.4`、`Yaw = -0.5` です。いずれかの軸が±5 mを超えるとブリッジは姿勢送信とスキャン配信を保留します。オドメトリは停止しないため、範囲外の区間は観測と比較できません。

### TFと自己位置の方針

- 現在のdiffbotでは `diff_drive_controller` が `odom → base_link` を配信します。機体から各リンクへの変換は `robot_state_publisher` が担当します。
- 全方位台車では `odom → base_footprint → base_link` を想定します。機体記述に合わせて親子関係を選び、同じ変換の配信元を一つにします。
- 初期のNav2実験では、実験原点と地図原点を一致させれば `map → odom` を恒等変換にできます。既存地図を使う場合は初期位置と向きのずれを設定します。AMCLやSLAMによる推定は初期要件に含めません。
- [VRChat側の姿勢計測](sensors.md)は、まず照合専用に使います。計測結果で同じTFを二重に配信したり、送信姿勢をそのまま観測値として戻したりしません。

座標系は [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) と [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst) に沿って扱います。

## 開発環境と拡張方針

通常の開発はWindowsのデスクトップとWSL 2・Dockerで行います。姿勢の復号と記録はWindows側で行います。将来は、走行・姿勢・個々のセンサーについて実機、Gazebo、VRChatのどこからデータを得るかを選び、ROS 2側は同じ機体フレームとメッセージ型を使えるようにします。

PCVRでの観察は通常のVRChatクライアントを使います。HMDや手の姿勢の取得、コントローラー操作、Overlayは将来のオプション `vrchat_ros2_steamvr` に分離します。専用ワールドと複数クライアントでの運用も将来の選択肢です。

[プラグイン設計](plugins.md) · [センサー検証](sensors.md) · [開発計画](roadmap.md) · [関連事例](related_work.md)
