# vrchat_ros2

このリポジトリの自作コードとドキュメントは [MIT License](LICENSE) で配布します。外部のロボットモデル、アバター、Unity、VRChat SDKなどには各提供元の利用条件が適用されます。任意の[RViz2操作パネル](https://github.com/decwest/q_simulation_interfaces)は別プロジェクトで、Apache-2.0です。

URDFで記述した移動ロボットを既存のVRChatワールドに持ち込み、ROS 2から走らせるためのプロジェクトです。Gazeboで使っている機体記述、コントローラー、Nav2のノードを共用し、実験者と参加者が同じワールドでロボットを観察できることを目指します。

**[TurtleBot3 Burgerを試す](docs/mesh_robots.md)** · [PR2を試す](docs/mesh_robots.md#pr2) · [Hybrid版の操作](docs/hybrid.md) · [センサー付きカステラちゃん](docs/castella.md)

**[Hybrid機体を一括起動する](docs/lifecycle.md)**　変換済みのURDFを指定すると、機体に必要なROS 2ノードが一時停止状態で起動します。Windows＋Docker Desktopでは `python tools/bringup.py <URDF>`、ROS 2環境では `ros2 launch vrchat_ros2_examples vrchat.launch.py model_file:=<URDF>` を使います。制御サービスの既定は `/vrchat` です。

**[RViz2で機体とセンサーを表示する](docs/rviz.md)**　任意で `--rviz` を追加できます。実験用の `--rviz-panel` では、同じ画面で機体の再生・一時停止・リセット・固定解除を操作できます。

既存ワールドに追加のUdonやサーバーを置かず、アバターのFXとOSCを使います。TurtleBot3 Burger、WHILL CR2、カステラちゃんは同じメッシュ変換手順で導入できます。以下は差動二輪のdiffbotとセンサーの試作手順です。ROS 2 Lyricalを主対象とし、Jazzy・Humbleでも動作を検査します。

- 走行指令は `/cmd_vel`（TwistStamped）から `diff_drive_controller`、`VRChatSystem` の車輪状態、オドメトリを経てアバターに届きます。
- センサーは `laser_link` に置いた19本のVRCRaycastから距離比を受け、`/scan`（LaserScan）として配信します。初期設定の対象はワールドの壁などです。
- 実験用の [PosePublisher](docs/pose_publisher.md) は、VRChatが描画した機体の位置と向きを `/vrchat/pose` に配信します。[カメラ版](docs/camera_trial.md)では機体視点の80 × 60 pxのRGB、深度、`CameraInfo` も取得できます。
- **検証範囲**　WSL 2とDocker DesktopでROS 2 Lyricalを起動し、Windows版VRChatでテストアバターの前進・左旋回・距離の変化を確認しました。[走行記録](#走行記録)と[Nav2による直進時の減速・停止](docs/front_monitor.md)はローカルでの結果です。カステラちゃんのStandalone走行では[複数参加者からの視認](docs/sync.md)も確認しました。迂回走行は未検証です。

[3環境の統合テスト結果](https://github.com/decwest/vrchat_ros2/actions/workflows/ros.yml?query=branch%3Aprototype%2Fdiffbot-osc) ・ [検証用URDF](samples/diffbot.urdf) ・ [ROS 2走行試験](tools/drive_trial.py) ・ [OSC単体デモ](tools/osc_demo.py)

## 設計と開発計画

- [シミュレーションの開始・一時停止・リセット](docs/lifecycle.md) — Hybrid機体を `managed:=true` で起動し、Gazeboと共通のROS 2サービスで制御する

[PC版の2人でカステラちゃんの同期を検証する手順](docs/sync.md)と[観察者向けの案内](docs/sync_observer.md)を用意しました。センサーを外した専用の試験構成です。
PC VRでヘッドセットを着けたまま操作するには、[Pilot版のExpressionsメニュー](docs/pilot.md)を使えます。
[Hybrid版](docs/hybrid.md)では、アバターだけで動くStandaloneと外部OSC制御を同じメニューで切り替えられます。

初期版は平面上の運動学モデルを使い、障害物による移動制限は行いません。GazeboやSteamVRを起動せずにデスクトップで開発できる構成を維持します。

- [全体設計](docs/architecture.md) — 実験者とロボットの関係、データの流れ、座標系
- [Gazeboと共通のURDF/Xacroから走行・センサーを選ぶ](docs/plugins.md) — Burgerとカステラちゃんの変換例、UnityとROS 2の共通設定
- [センサー](docs/sensors.md) — 距離の解釈、機体の位置・姿勢とRGB-Dの検証方法
- [位置・姿勢の計測手順](docs/pose_trial.md) ・ [実際の走行と精度比較](docs/pose_results.md) — シェーダーによる描画姿勢、Contactによる相対姿勢、ROS 2のオドメトリを照合
- [PosePublisherの設計と起動](docs/pose_publisher.md) ・ [RGB-Dの走行結果と再現手順](docs/camera_trial.md) — Windowsで読み取った姿勢と画像をDockerのROS 2へ配信
- [ロードマップ](docs/roadmap.md) — diffbotの走行実験からカステラちゃんの導入、ツクヨミでの実験まで
- [関連事例](docs/related_work.md) — 先行実装から利用できる知見と、追加検証が必要な点

[カステラちゃんの全方位走行](docs/castella.md)では、色付きモデルの軽量化、ローカルアバターの作成、ROS 2からの横移動と旋回、Spoutでの照合を説明します。

[URDFによるカメラ設定とカステラちゃんのプレビュー](docs/model.md)では、取付位置・画角・解像度をUnityとROS 2で共有する手順と、色・顔テクスチャの読み込みを説明します。

## 1. Windowsでテスト用アバターを作る

1. VCCでアバタープロジェクトの作業用コピーを開きます。Unity の **Window → Package Manager → ＋ → Add package from disk** から [unity/VRChatROS2/package.json](unity/VRChatROS2/package.json) を選びます。
2. シーンのHierarchyで `VRCAvatarDescriptor` が付いたアバターのルートを選び、**Tools → VRChat ROS 2 → Create test avatar from URDF** を実行します。[samples/diffbot.urdf](samples/diffbot.urdf) を選ぶと、Xacroの展開は不要です。
3. `(ROS 2 Test)` が付いた複製と、`Assets/VRChatROS2_…` に専用のFXとExpression Parametersができます。複製側のBlueprint IDは空にします。元のアバターを一時的に無効にし、複製を選択して **VRChat SDK → Show Control Panel → Builder → Build & Test** を実行します。アップロードは不要です。
4. Windows版VRChatの **アバター → その他（Other）→ SDK Test Avatars** から複製を選び、適用します。デスクトップでは **R** でアクションメニューを開き、**OSC → Enabled** をオンにします。平らな場所で正面を空け、アバターのスケールを等倍にします。原点は固定時のアバターの1 m前方です。

同期パラメーターに25 bitの空きが必要です。FXをカスタマイズ済みの場合は、複製できるAnimator Controllerを使用してください。カスタムのAvatar Maskや他のビルドツールを使う場合は、生成した階層がFXのアニメーション対象に含まれることを確認してください。独自の実行時スクリプトはアバターに付けません。

**位置・姿勢も計測する場合**は、手順2で **Create pose test avatar from URDF** を選び、`(ROS 2 Pose)` を適用します。[計測手順](docs/pose_trial.md)に従い、Windows側で画面左上のマーカーを読み取ります。通常の走行と距離計測にはこの追加手順は不要です。

**位置・姿勢とRGB-Dを計測する場合**は、手順2で **Create camera test avatar from URDF** を選び、`(ROS 2 Camera)` を適用します。[カメラ用の起動手順](docs/camera_trial.md#再現手順)では、観測用UDP 9010を追加し、45°刻みの生成FXに合わせてヨー角補正を有効にします。

**通常の視界に計測パネルを出したくない場合**は、手順2で **Create Spout test avatar from URDF** を選びます。[Spout版の手順と走行結果](docs/spout.md)では、VRChatのカメラを閉じたまま姿勢とRGB-Dを受信します。中央の青い輪は **Lens Visibility → Off** で小さくできます。

**色付き点群をRViz2で見る場合**は、[起動例と検証結果](docs/points.md)を参照してください。通常のSpout版と、画素数が4倍の **Create Spout 160 test avatar from URDF** に対応します。

### ROS 2なしで10秒間の動作を試す

Windows上のPython 3.9以降で、リポジトリ直下から実行します。外部Pythonパッケージは不要です。WindowsにPythonがない場合は、次節のDocker版デモを使えます。ROS 2ブリッジとの同時起動は避けてください。

```powershell
python tools/osc_demo.py
```

最初に原点を固定し、5秒で1 m前進、2秒で左90°旋回し、最後に固定を解除します。動作中に実験者が横に一歩動き、原点がずれないかを確認してください。端末の `front` は正面の距離です。更新がなければ `nan` を表示します。

## 2. Docker DesktopでROS 2から走らせる

Linuxコンテナーを有効にし、PowerShellまたはDocker Desktopと連携したWSL 2のUbuntuで、リポジトリ直下から実行します。次のビルドは初回にROS 2の依存パッケージを取得します。

```powershell
docker build -t vrchat-ros2 .
docker run --rm --name vrchat-diffbot -p 127.0.0.1:9001:9001/udp vrchat-ros2
```

別の端末で次を実行し、`joint_state_broadcaster` と `diff_drive_controller` が両方 `active` になったことを確認します。

```powershell
docker exec vrchat-diffbot bash -lc 'source /ws/install/setup.bash && ros2 control list_controllers'
```

### 前進・左旋回と距離の記録

次の例は初期位置から1 m前進して左に90°旋回し、旋回後の向きに0.6 m前進してから0.6 m後退します。最初の前方と旋回後の進路に十分な空間を確保してください。障害物による自動停止はありません。旋回までで終える場合は `--round-trip` を外します。

```powershell
docker exec vrchat-diffbot bash -lc 'source /ws/install/setup.bash && python3 -u tools/drive_trial.py --round-trip --csv /tmp/trial.csv'
docker cp vrchat-diffbot:/tmp/trial.csv ./trial.csv
```

- この試験は起動直後の仮想diffbot専用です。他の速度指令は止めてください。各区間の終端でゼロ速度を送り、オドメトリの更新が途絶えた場合も停止を指示します。
- CSVは `/scan` 1件ごとに区間、スキャンと直近のオドメトリの時刻（ns）、位置（m）、ヨー角（rad）、右から左の19距離（m）を記録します。正面は `r09_m` です。両時刻は別々で、各ビームには保持中の値も含まれます。
- CSVが不要なら `--csv /tmp/trial.csv` を外せます。コンテナー内の既存ファイルは上書きしません。再試験時は保存先を変えるか前回の記録を退避し、コンテナーを起動し直して原点をリセットします。
- オドメトリはVRChatが未接続でも進みます。`LaserScan: 0 messages` の場合は[OSC通信](#osc通信の切り分け)を確認してください。走行後に `ros2 topic echo /scan --once` を起動すると、次の距離変化まで待つことがあります。

### 速度指令を手動で試す場合

上の試験とは別に、次の例では0.2 m/sの前進指令を10 Hzで20回送り、最後の指令から0.5秒後にタイムアウトで停止させます。距離を観察するには、速度指令を送る前に別の端末で `docker exec vrchat-diffbot bash -lc 'source /ws/install/setup.bash && ros2 topic echo /scan --once --qos-reliability best_effort'` を実行します。

```powershell
docker exec vrchat-diffbot bash -lc 'source /ws/install/setup.bash && ros2 topic pub -r 10 --times 20 /cmd_vel geometry_msgs/msg/TwistStamped "{header: auto, twist: {linear: {x: 0.2}}}"'
```

コンテナーの停止は最初の端末で Ctrl+C を押します。WindowsにPythonがない場合は、上のコンテナーを停止後、同じイメージで10秒デモだけを実行できます。

```powershell
docker run --rm -p 127.0.0.1:9001:9001/udp vrchat-ros2 python3 -u tools/osc_demo.py --docker
```

### Ubuntu / WSL 2で直接使う場合

ROS 2、colcon、rosdepを導入済みのUbuntuで実行します。配布版に合わせて `lyrical` を変更してください。

```bash
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths ros2 --ignore-src -r -y
colcon build --base-paths ros2
source install/setup.bash
ros2 launch vrchat_ros2_examples diffbot.launch.py
```

生成した45°刻みのFXでは、起動引数 `compensate_yaw:=true` で[回転補間のずれ](docs/pose_results.md#四隅と回転補間)を補正できます。異なるキー間隔や補間方式のFXにも従来の指令を送れるように、省略時は無効です。

別の端末で同じ環境をsourceし、`ros2 topic pub -r 10 --times 20 /cmd_vel geometry_msgs/msg/TwistStamped '{header: auto, twist: {linear: {x: 0.2}}}'` を実行します。Nav2を接続する場合も入力はTwistStampedです。経路計画を使う場合はマップ、自己位置推定、Nav2の設定が別途必要です。

### OSC通信の切り分け

| 通信 | 既定値 | 確認方法 |
| --- | --- | --- |
| ブリッジ → VRChat | UDP 9000 | VRChatのOSCデバッグ表示で `VRCROS_Z` などが変化するか確認 |
| VRChat → ブリッジ | UDP 9001 | 正面の壁に近づけて `VRCROS_R09_Ratio` と `/scan` の変化を確認 |
| Windowsの読み取りツール → PosePublisher（任意） | UDP 9010 | 画面左上のマーカーと `/vrchat/pose` の更新を確認 |
| ROS 2内 | `/diff_drive_controller/odom`、`/joint_states`、`/tf` | `ros2 topic echo /diff_drive_controller/odom --once` で位置を確認 |

直接起動では送受信先がともに `127.0.0.1` です。別ホストからは `osc_host`、`osc_port`、`listen_host`、`listen_port` をlaunch引数で指定できます。WSL 2のNAT構成ではWindowsとlocalhostを共有できない場合があります。送信先の変更だけではVRChatからの戻り通信は転送されません。Docker Desktopの例では送信先に `host.docker.internal` を使い、Windowsのループバック上に受信用UDPポートを公開します。Windows側で9001番を別のOSCアプリが使っていないことも確認してください。

## 走行記録

2026-12-12に、WSL 2のUbuntu 22.04からDocker DesktopのLyricalイメージを起動し、Windows版VRChatで確認しました。Unity 2022.3.22f1・Avatars SDK 3.10.3の **Build & Test** で作ったローカルアバターを使用しました。

初回は前進と左旋回を目視で確認しました。次の表は `--round-trip` 付きの再試験で、各区間の最後に受信したスキャンと直近のオドメトリです。

| 区間 | オドメトリ (x, y) [m] | ヨー角 | 正面距離 [m] | スキャン数 |
| --- | ---: | ---: | ---: | ---: |
| 直進 | (0.997, 0.000) | 0.00° | 更新なし | 231 |
| 左旋回 | (0.997, 0.000) | 89.75° | 1.617 | 112 |
| 旋回後の前進 | (1.000, 0.597) | 89.75° | 1.020 | 163 |
| 後退 | (0.997, 0.002) | 89.75° | 1.615 | 132 |

計638件のスキャンを受信し、走行全体で19方向すべてに有限の距離が得られました。旋回後の前進ではオドメトリのyが約0.597 m増え、正面距離が約0.597 m縮まりました。停止後の左右車輪速度はともに0 rad/sでした。距離やスキャン数はワールドや開始位置によって変わります。ワールド内の絶対座標や角度を独立に測定した値ではありません。

2026-12-13には[姿勢の比較試験](docs/pose_results.md)に続いて[RGB-D版で走行](docs/camera_trial.md)しました。25秒間で姿勢と画像の組を742組受信しました。機体を停止して実験者だけが動いた別の試験では、姿勢を読めても画像を約3.2秒間取得できない区間がありました。

## 座標系と計測上の制約

| アバターのパラメーター | 内容 |
| --- | --- |
| `VRCROS_Lock` | Bool。VRCParentConstraintのFreeze To Worldを切り替える。 |
| `VRCROS_X`, `VRCROS_Z` | Float。ROSの左方向を負のX、前方を正のZに変換し、5 mで正規化。 |
| `VRCROS_Yaw` | Float。ROSの反時計回りのヨー角を符号反転してπで正規化。 |
| `VRCROS_R00_Ratio` 〜 `VRCROS_R18_Ratio` | ローカル専用Float。右90°から左90°まで10°刻み。09が正面。 |

- 車輪は理想的な速度追従を仮定します。オドメトリは車輪状態から計算します。PosePublisherの観測は比較用です。衝突による強制停止はありません。表示範囲は原点から各軸±5 mです。範囲外では姿勢の送信とスキャンの配信を保留します。
- VRChatのOSC出力は変化時に届きます。各ビームを受信後 `scan_ttl`（既定0.25秒）だけ保持し、未受信・期限切れはNaN、最大距離5 mまでヒットしなければ+Infです。更新のない間は新しいスキャンを出しません。時刻はROS側での受信処理時刻で、19本の同時測定は保証されません。
- SDK 3.10.3の生成設定は **Hit Worlds** です。他プレイヤーを測るにはVRCRaycast 1.1以降が使えるSDKとクライアントで、各RayのVersionと **Hit Worlds And Players** を設定して検証してください。
- アンカー固定は各クライアントで実行されます。途中入室や同期遅延で固定位置がずれる可能性があるため、参加者間での位置一致は別途測定してください。Build & Testはローカル確認用です。
- 走行用アバターのURDFは `base_link` を根とし、`laser_link` を含む木構造に対応します。box、sphere、cylinderのvisualと各jointの初期姿勢を読み込みます。車軸の高さはサンプル用の0.08 m固定です。色付きのメッシュは[Unityのモデルプレビュー](docs/model.md)に対応します。走行用アバターへのメッシュ組み込みと車輪の回転アニメーションは未対応です。

## 自動テスト

```bash
python3 -m unittest discover -s tests -v
docker build --build-arg DISTRO=lyrical -t vrchat-ros2 .
docker run --rm vrchat-ros2 bash -c 'source install/setup.bash && python3 tests/ros_smoke.py && python3 tests/ros_observation.py && python3 tests/ros_model.py'
```

ビルド中に両バックエンドのURDFを検査し、同梱サンプルをXacroの出力と比較します。統合テストはコンテナー内のUDP 19000/19001を使い、車輪状態、旋回時のOSC、正面2.5 mの模擬観測、指令途絶時の停止を検査します。続いて仮想機体を原点から起動し直し、走行試験のCSVで各区間の到達位置、模擬距離の往復変化、未受信方向のNaNを検査します。

[観測の統合テスト](tests/ros_observation.py)はUDP 19010に模擬データを送り、描画時刻の重複排除、姿勢だけの入力、画像の欠測、深度と色の符号化、`CameraInfo` と時刻の一致を確認します。実際の描画には別途[Unityでの検証](docs/camera_trial.md#unityでの距離と位置合わせの検証)を使います。

## サンプルの機体記述を試す

差動二輪のサンプル機 `diffbot` のXacroを展開して比較できます。`backend:=vrchat` と `backend:=gazebo` で生成結果を比較すると、左右の車輪ジョイント、速度指令・状態インターフェース、LiDAR取付位置は共通で、選択するハードウェアプラグイン名だけが変わります。車輪半径・車輪間隔・ジョイント名は [controllers.yaml](ros2/vrchat_ros2_examples/config/controllers.yaml) から読み込みます。

ROS 2、colcon、xacroを導入した環境で、リポジトリ直下から実行します。

```bash
source /opt/ros/lyrical/setup.bash
colcon build --base-paths ros2
source install/setup.bash

model="$(ros2 pkg prefix --share vrchat_ros2_examples)/urdf/diffbot.urdf.xacro"
xacro "$model" backend:=vrchat -o /tmp/diffbot-vrchat.urdf
xacro "$model" backend:=gazebo -o /tmp/diffbot-gazebo.urdf
diff -u /tmp/diffbot-gazebo.urdf /tmp/diffbot-vrchat.urdf
```

差分には `gz_ros2_control/GazeboSimSystem` と `vrchat_ros2_control/VRChatSystem` が表示されます。Gazebo側はURDFの切替と構文検査までを対象にしています。

## リポジトリ構成

| ディレクトリ | 担当する機能 |
| --- | --- |
| [ros2/vrchat_ros2_control](ros2/vrchat_ros2_control) | `ros2_control` のハードウェアプラグイン。左右車輪の速度指令を受け、台車モデルから車輪の状態を返す。 |
| [ros2/vrchat_ros2_bridge](ros2/vrchat_ros2_bridge) | VRChatとの通信、ROSとUnityの座標変換、観測時刻の取り扱い。 |
| [ros2/vrchat_ros2_plugins](ros2/vrchat_ros2_plugins) | `LaserScan` 用の距離列、姿勢の復号・座標変換、姿勢と画像の転送形式を扱う。 |
| [ros2/vrchat_ros2_examples](ros2/vrchat_ros2_examples) | サンプル機のURDF/Xacroとコントローラー設定。 |
| [unity/VRChatROS2](unity/VRChatROS2) | 展開済みURDFからアバター上のロボットを生成するUnityパッケージ。`Editor/` が選択したアバターの複製と専用FXを生成する。 |

## 目標とする実験（今後の検証）

1. 研究室のロボットのURDFから、車体の外観とセンサー取付位置を反映したアバター用モデルを生成する。
2. 実験者が対応アバターで既存ワールドに入室する。実験者が横を歩いても、ロボットは自分の位置と向きを保って走行する。
3. Nav2の速度指令で走行する。差動二輪では既存の `diff_drive_controller` を使い、全方位移動では横移動も扱える `VelocityControl` を使う。機体に取り付けたセンサーから壁や人の観測を得る。
4. 参加者が通路を横切ると、その観測に応じてNav2が減速・停止または迂回する。RVizの記録と、別の参加者から見えた停止位置を比較する。

ツクヨミを含む既存ワールドへの通常の入室を想定しています。新しいワールドに移るときは、その場所の地図や初期姿勢を設定し、機体の記述とROS 2側のアプリケーションを再利用します。

## 参考資料

- [VRChat Local Avatar Testing](https://creators.vrchat.com/avatars/#local-avatar-testing)
- [VRChat OSC Avatar Parameters](https://docs.vrchat.com/docs/osc-avatar-parameters)
- [VRChat Constraints と Freeze To World](https://creators.vrchat.com/common-components/constraints/)
- [VRCRaycast のパラメーターとバージョン差](https://creators.vrchat.com/avatars/avatar-components/raycast/)
- [ros2_control の DiffBot 例](https://control.ros.org/lyrical/doc/ros2_control_demos/example_2/doc/userdoc.html)
