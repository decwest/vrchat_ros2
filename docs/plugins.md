# Phase 7　Gazeboと共通のURDF/Xacroを使う

Gazebo Sim向けの機体記述をそのまま保管し、[変換ツール](../tools/prepare_robot.py)でVRChat用の軽量なコピーを作ります。Unityと[robot.launch.py](../ros2/vrchat_ros2_examples/launch/robot.launch.py)には**同じ変換済みURDF**を渡します。[変換規則](../ros2/vrchat_ros2_plugins/vrchat_ros2_plugins/profile.py)は既知の宣言だけを読み、Gazeboの共有ライブラリを実行しません。変換後のファイルはGazebo用の物理情報を省いています。

## 変換と起動

実験の開始・一時停止・リセットや、OSCとSpoutの受信監視には[管理モードの起動手順](lifecycle.md)を使います。以下は従来の自動起動の例です。

[メッシュの準備とUnityの操作](mesh_robots.md)を参照してください。リポジトリのルートで、必要な機体だけを生成します。Xacroは信頼できる入力に限定してください。

```powershell
python -m pip install numpy pymeshlab==2025.7.post1 xacro==2.2.0
python samples/turtlebot3_burger.py ../with-sensors --lidar
python -X utf8 tools/prepare_robot.py ../ytlab_castella/ytlab_castella_modules/urdf/castella.urdf.xacro ../with-sensors --name castella --menu Castella --xacro --xacro-arg enable_hesai:=false --lidar lrf_1 --rgbd camera_2
```

- Burgerは[共通Xacro](../samples/burger.urdf.xacro)でROBOTISのURDFをincludeします。Gazebo向けに展開するときは、このXacroを `turtlebot3_burger.urdf` の隣に置きます。距離計は両環境で比較するために前方19方向に設定した例です。
- [カステラちゃんのXacro](https://github.com/Takahashi-Lab-Keio/ytlab_castella/blob/df336bfcad9a3811885f8004bfac4cd31054bae8/ytlab_castella_modules/urdf/castella.urdf.xacro)は編集不要です。`--xacro-arg` は繰り返し指定できます。Windowsで直接解決できる `$(find ...)` はトップレベルの自パッケージへのincludeです。他パッケージを参照する場合はROS環境で先に展開し、同じパッケージの `urdf/` に保存して `--xacro` を外します。メッシュは同一パッケージに置きます。

Unityで **Create Hybrid avatar from mesh URDF** を使い、ローカルのBuild & Testで確認します。VRChat本体と機体メニューのOSCを両方オンにします。以下はカステラちゃんの例です。Burgerでは `$model` を `../with-sensors/turtlebot3_description/urdf/turtlebot3_burger.urdf` に替えます。

```powershell
$model = (Resolve-Path ../with-sensors/ytlab_castella_modules/urdf/castella.urdf).Path
docker build -t vrchat-ros2:plugins .
docker run --rm -it --name robot -v "${model}:/model.urdf:ro" -p 127.0.0.1:9001:9001/udp -p 127.0.0.1:9010:9010/udp vrchat-ros2:plugins bash -c 'source install/setup.bash && exec ros2 launch vrchat_ros2_examples robot.launch.py model_file:=/model.urdf osc_host:=host.docker.internal listen_host:=0.0.0.0'
```

姿勢またはRGB-Dを組み込んだ場合だけ[Spout](spout.md)を有効にし、別のPowerShellで同じ `$model` を設定します。送信元名は一覧から選びます。

```powershell
python -m pip install SpoutGL==0.1.2
python tools/shader_stream.py --list-spout
python tools/shader_stream.py --spout VRCSender1 --urdf "$model" --publish 9010
```

## センサー選択をURDFに保存する

Gazeboの `<gazebo reference="..."><sensor name="...">` に取付先、トピック、測距範囲、カメラの画角などを一度だけ記述します。VRChatで使うセンサーの名前と配信設定は `<robot>` 直下に1つだけ置けます。以下はカステラちゃんの例です。

```xml
<vrchat_sensors lidar="lrf_1" rgbd="camera_2" scan_ttl="0.25">
  <depth_scan min_height="0.20" max_height="0.40"/>
</vrchat_sensors>
```

- LiDARとカメラはそれぞれ省略可能です。未指定の機器は従来の `--lidar`、`--rgbd` でも選べます。異なる名前の二重指定はエラーです。
- `scan_ttl` は各レイの値を保持する秒数です。既定は0.25秒で、LiDARが必要です。Gazeboの `update_rate` とは独立です。
- `depth_scan` はRGB-Dが必要です。高さは `base_footprint` 基準のメートル値で、省略時は中央2行を使います。[起動時の上書きとTF](sensors.md#床からの高さでdepth-scanを絞る)も参照してください。

### LiDARとRGB-Dの観測対象

Hybrid版で装着者を除外し、ワールドと他のプレイヤーを観測する例です。`visibility` はVRChat用の追加設定で、Gazeboのセンサー宣言はそのまま使います。

```xml
<vrchat_sensors lidar="lrf_1" rgbd="camera_2">
  <visibility world="true" self="false" others="true"/>
  <depth_scan min_height="0.20" max_height="0.40"/>
</vrchat_sensors>
```

| 属性 | 既定値 | 対象 |
|---|---|---|
| `world` | `true` | ワールド。LiDARはコライダー、RGB-Dは描画対象の面 |
| `self` | `false` | ローカルプレイヤー（PlayerLocal）。機体自身が映り込む可能性もあります |
| `others` | `false` | 他のプレイヤー（Player） |

センサー別に指定する場合は `sensor="lidar"` または `sensor="rgbd"` を付けます。次の例ではLiDARはワールドのみ、RGB-Dは他のプレイヤーのみです。後者には床や壁が映らず、壁による遮蔽も反映されない場合があります。通常の環境観測では `world="true"` を維持してください。

```xml
<vrchat_sensors lidar="lrf_1" rgbd="camera_2">
  <visibility sensor="lidar" world="true"/>
  <visibility sensor="rgbd" world="false" others="true"/>
</vrchat_sensors>
```

- 共通指定と個別指定がある場合は、記述順に関係なく個別指定がそのセンサーの設定全体を置き換えます。省略した属性は表の既定値に戻ります。指定なしの旧モデルもワールドのみです。
- 真偽値は `true` / `false`（大文字小文字を区別しない）または `1` / `0` です。全対象オフ、対象属性なし、同じスコープの重複、未選択のセンサーへの指定は変換時に拒否します。
- **変更時は再変換し、更新したUnityパッケージでHybridアバターを再生成してBuild & Testしてください。** `bringup.py --dry-run` は変換済みURDFに記録された設定を表示します。装着中のアバターの設定を読み取る機能はありません。
- [VRCRaycast](https://creators.vrchat.com/avatars/avatar-components/raycast/) はバージョン1.1を使います。自他を分ける場合はカスタムレイヤーを使い、ワールドを含めるときはDefault、Environment、22〜30も対象です。RGBと深度には同一の[レイヤー](https://creators.vrchat.com/worlds/layers/)設定を適用します。個人識別や人物ラベルの付与は行いません。
- [PR2の単独試験](sensors.md#pr2での装着者の観測)では3対象をすべて有効にしました。別参加者の観測は未検証です。アバターを観測する実験では、参加者と観測・記録範囲を事前に共有してください。

### Xacroで切り替える

[カステラちゃん用の設定](../samples/castella_sensors.xacro)を `castella.urdf.xacro` と同じ場所に置き、後者の `</robot>` の直前に次の行を追加します。通常の展開では追加設定が出力されず、`vrchat:=true` のときだけ有効です。

```xml
<xacro:include filename="castella_sensors.xacro"/>
```

```powershell
python -X utf8 tools/prepare_robot.py ../ytlab_castella/ytlab_castella_modules/urdf/castella.urdf.xacro ../shared --name castella --menu Castella --xacro --xacro-arg enable_hesai:=false --xacro-arg vrchat:=true
python tools/bringup.py ../shared/ytlab_castella_modules/urdf/castella.urdf --dry-run
```

[Burger](../samples/burger.urdf.xacro)は `--lidar` で内部的に `vrchat_lidar:=true` を指定します。PR2では次のコマンドで展開後のURDFに同じ形式の設定を追加し、変換します。

```powershell
python samples/pr2.py ../shared --lidar --rgbd --depth-scan-height 0.20 0.40
python tools/bringup.py ../shared/pr2_description/urdf/pr2.urdf --dry-run
```

変換後は `<vrchat>` に設定をまとめます。旧形式の変換済みURDFも従来の既定値で起動できます。新しい測距範囲を取り込むには元のURDF/Xacroから再変換し、ROS 2イメージも更新してください。センサーの選択や取付位置が同じで、測距範囲、保持時間、投影する高さだけを変える場合はアバターの再ビルドは不要です。

カステラちゃんでは上の変換コマンドに `--xacro-arg observe_others:=true` を追加すると、両センサーでワールドと他のプレイヤーを選べます。`observe_world`、`observe_self` も指定できます。BurgerとPR2のサンプルでは各センサーの対象を空白区切りで列挙します。

```powershell
python samples/turtlebot3_burger.py ../burger-demo --lidar --lidar-targets world others
python samples/pr2.py ../pr2-demo --lidar --rgbd --lidar-targets world others --rgbd-targets world others
python samples/pr2.py ../pr2-hri --lidar --rgbd --lidar-targets world self others --rgbd-targets world self others
```

Unityでの回帰試験には、使い捨てプロジェクトの `Assets/Editor` に [VisibilityCheck.cs](../tests/unity/VisibilityCheck.cs) をコピーし、バッチモードで `-executeMethod VisibilityCheck.Run` を実行します。`-avatarPrefab` に未加工のアバタープレハブ、`-worldModel` に既定の両センサー付きPR2、`-hriModel` に上記の全対象版、`-splitModel` に `--lidar --rgbd --lidar-targets world others --rgbd-targets self` で生成したPR2の各URDFを指定します。シーンを保存・再読込し、19本のレイと2台のカメラを確認します。

## 引き継ぐ設定と制約

| Gazebo側の宣言 | Hybrid版での扱い |
| --- | --- |
| `gz::sim::systems::DiffDrive` | 前後と旋回。`topic` と `odom_topic` を継承。横速度を含む指令は拒否。車輪半径や間隔、トルクは使いません。 |
| `VelocityControl` | `topic` を継承。平面上の前後・左右・旋回を積分。 |
| `OdometryPublisher` | `odom_topic` を継承。積分値を配信。TFは `odom → base_footprint` 固定。 |
| `PosePublisher` または `--pose` | Spoutで観測した機体の平面姿勢と高さを `/vrchat/pose` に配信。全リンクの真値は取得しません。 |
| `--lidar 名前` | 平面の `lidar`、`gpu_lidar`、Gazebo Classicの `ray` から1台を選択。取付リンクと `topic` を継承し、`ray` で未指定の場合は `libgazebo_ros_laser.so` の `topicName` を参照。VRCRaycastはワールドに対して±90°、19方向、0.02〜5 m。変化時のOSC出力を使用。 |
| `--rgbd 名前` | `rgbd_camera` または `camera` 1台の取付リンク、水平画角、トピック接頭辞を継承。深度はUnityで生成。80×60は維持、ほかは160×120。クリップ範囲は0.05〜8 mとの共通部分。アスペクト比が変わると垂直画角も変わります。姿勢も有効。 |

システム名は `gz::sim::systems::` または `ignition::gazebo::systems::` から始まる完全名で指定します。未対応のプラグインは変換時に表示して除外します。対応する走行宣言がない機体は従来どおり差動走行で、`--drive omni` も指定できます。競合する走行指定はエラーです。既定トピックは `cmd_vel`（TwistStamped）、`odom`、`scan`、`vrchat/camera` です。Gazeboのメッセージ型、更新周期、共分散設定は引き継ぎません。

センサーは名前で明示的に選び、姿勢は固定ジョイントで指定します。`sensor/pose` は省略または属性なしの `0 0 0 0 0 0` のみ対応します。多層LiDARは非対応です。カステラちゃんの例では `/model/castella/cmd_vel`、`/model/castella/odometry`、`/lrf_1/scan`、`/camera_2/depth/image_raw`、`/camera_2/points` などを使います。前方監視は自動起動しません。従来の `sync.launch.py` や `castella.launch.py` は同時起動しないでください。

LiDARの `lidar/range` または `ray/range` の `min`、`max` を読み、0.02〜5 mとの共通部分をLaserScanの有効範囲にします。範囲指定がなければ0.02〜5 mです。重なりのない範囲や片側だけの指定は拒否します。角度、サンプル数、分解能、ノイズ設定は引き継ぎません。

## センサー付きHybrid版のVRChat走行記録

2026-12-20、実装 `a695dba`、Windowsデスクトップ版VRChat、SDK Build & Test、Docker DesktopのROS 2 Lyricalで確認しました。両機とも着用者が全動作を目視しました。Gazeboでの実走行や他の参加者からの見え方は今回の確認範囲外です。

距離計の実験ではWindowsで [scan_relay.py](../tools/scan_relay.py) のフィルターを使い、VRChatのOSCからレイとアバター変更通知だけをコンテナへ中継しました。再現する場合は上記のDocker起動行で `127.0.0.1:9001:9001/udp` を `127.0.0.1:19001:9001/udp` に替え、Windowsの別端末で `python tools/scan_relay.py` を起動します。終了時はROS 2を停止し、固定解除を確認して中継とSpout Streamを停止します。

各方向へ2秒ずつ、並進は0.2 m/s、旋回は30°/sの時刻付き指令を送信しました。各動作後に約1.4秒停止しました。距離計は変化通知方式なので、スキャン数は一定周期の計測回数ではありません。

| 機体 | 実測結果 |
| --- | --- |
| Burger | 前後・左右旋回で `/scan` 450件。正面の最終有効値は開始3.100 m、前進後2.697 m、後退後3.098 m、左旋回後1.462 m、右旋回後3.100 m。 |
| カステラちゃん | 前後・左右移動・左右旋回。初回は `/lrf_1/scan` 598件。Spoutとの同時計測に成功した回は495件。各機体とも走行全体で19方向すべてに有限値あり。 |
| シェーダー姿勢 | 同時計測で771件。開始姿勢からの相対値は前進後x=0.4041 m、左移動後y=0.4029 m、左旋回後60.2949°。終了時はx=0.0025 m、y=−0.0035 m、ヨー角−0.014°。各停止時にオドメトリと記録の表示桁で一致。 |
| RGB-D | 160×120。ROS 2でRGB、深度、深度CameraInfo、点群の時刻がそろった組は770組。停止中の別計測では5秒で146組。時刻はROS側の受信時刻。 |

**再現時の注意点**

- 初回はプレビューにマーカーが見えても復号できず、画素位置をずらして調べた深度の整合率も最大約68%でした。Spout再接続後に復号できました。映像効果の影響は未確定です。
- 同時計測でWindows側が復号した775枚はすべて符号の整合率100%でした。有効深度は平均18,377/19,200画素ですが、中央2×2画素の距離を得たのは95枚です。無効画素を自由空間扱いしないでください。
- 再開時にオドメトリだけが動き、観測姿勢が静止した試行がありました。外部制御の固定を解除し、機体のOSCスイッチをオフ→オンにして `VRCROS_External` が真になってから再試行しました。走行確認には目視またはシェーダー姿勢も使います。

自動テストでは[ROS 2の模擬通信](../tests/ros_plugins.py)を使います。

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
| `Sensors` | 取付リンクと計測方式を対応付け、観測をROS 2に渡す | Hybrid版では距離計と[機体RGB-D](camera_trial.md)をそれぞれ名前で選択。 |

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

### 全方位移動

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
[センサーの検証方法](sensors.md) · [開発計画](roadmap.md) · [README](../README.md)
