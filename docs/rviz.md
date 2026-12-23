# Hybrid機体をRViz2で確認する

[一括起動](lifecycle.md)にGUIを追加できます。VRChatへのログイン、アバターの選択、本体のOSCと必要なSpoutの設定は通常どおり手動で行います。GUIを使わない場合は追加のビルドは不要です。

## Windows + Docker Desktop + WSLg

Docker Desktopで既定のWSLディストリビューションとの連携を有効にします。PowerShellで以下の2つが成功することを確認してください。

```powershell
wsl.exe --exec docker version
wsl.exe --exec test -S /mnt/wslg/.X11-unix/X0
```

リポジトリのルートでLyricalの基本イメージをビルドし、必要なGUIを選びます。例のパスは[変換したBurger](mesh_robots.md)のものです。

```powershell
docker build -t vrchat-ros2:desktop .
$model = "../robots-lite/turtlebot3_description/urdf/turtlebot3_burger.urdf"
```

機体とセンサーを確認する場合は次を実行します。

```powershell
docker build -f Dockerfile.rviz --build-arg BASE_IMAGE=vrchat-ros2:desktop -t vrchat-ros2:rviz .
python tools/bringup.py $model --rviz
```

操作パネルも使う場合は、上のセッションを終了してから次を実行します。ビルド時に[RobotecAIのパネルのFork](https://github.com/decwest/q_simulation_interfaces/tree/feat/lyrical-qt6)を固定コミットで取得します。

```powershell
docker build -f Dockerfile.rviz --build-arg BASE_IMAGE=vrchat-ros2:desktop --build-arg WITH_PANEL=true -t vrchat-ros2:panel .
python tools/bringup.py $model --rviz-panel
```

GUI付きではメッシュを読むため、変換先の `PACKAGE/urdf/FILE.urdf` を指定してください。コンテナにはその機体のパッケージディレクトリ全体とWSLgのX11ソケットを読み取り専用で渡します。WindowsとWSLのDocker CLIは同じDocker Desktopを使ってください。`--dry-run` で起動コマンドを確認できます。

## ROS 2環境で直接起動する場合

RViz2をインストールし、通常のワークスペースを読み込んでから実行します。

```bash
ros2 launch vrchat_ros2_examples vrchat.launch.py model_file:=/path/to/package/urdf/robot.urdf rviz:=true
```

操作パネルは上記のForkもビルドして読み込み、`rviz:=true` を `rviz_panel:=true` に変更します。Windows側の中継が必要な環境では[起動手順](lifecycle.md)の通信設定も指定します。

## 表示と操作

- 固定座標系は `odom`、追従対象は `base_footprint` です。機体はROSのオドメトリに基づいて表示されます。Unity固有の材質や表情は再現しません。
- `RobotModel` は `robot_description` を購読します。LiDAR付きなら `Scan`（オレンジ）、RGB-D付きなら `Depth scan`（水色）と `RGB-D`（色付き点群）が追加されます。[2種類のスキャンの違い](sensors.md)を確認してください。`ros2 topic info -v <トピック名>` でスキャンの送信側が `RELIABLE`、RViz2側が `BEST_EFFORT` の組み合わせは通信可能です。
- 操作パネル使用時は左側をSimulatorに割り当てます。表示項目を変更するときは `Panels → Add New Panel → Displays` から追加できます。

1. Servicesタブで4サービスの接続先を確認します。既定は `/vrchat` で、`--namespace` または `service_namespace` で変更できます。同じ名前空間に複数のサーバーを置かないでください。
2. Simulationタブの **GetSimCapabilities** と **GetSimState** で機能と現在状態を取得します。選択欄は要求する状態です。現在状態は取得ボタンで更新します。
3. 起動直後は一時停止です。[CLIのstatus](lifecycle.md) で `ready True` を確認し、`STATE_PLAYING` を選んで **SetSimState** を押します。走行には別途速度指令が必要です。
4. `STATE_PAUSED` でその場に固定します。原点に戻すときは `SCOPE_STATE` を選んで **ResetSim** を押します。ワールドの時刻は進み続けます。
5. `STATE_STOPPED` で固定を解除します。再開するときは先に `STATE_PAUSED` で固定を要求し、準備を確認して再生します。ステップ実行、ワールド操作、エンティティ生成は未対応です。

**RViz2のウィンドウを閉じてもROSの制御は継続します。** 終了時は速度指令を止め、固定解除を確認してから起動元でCtrl+Cを押します。パネルの終了に問題がある場合もCLIで停止できます。

```powershell
docker exec vrchat-ros2 bash -c 'source install/setup.bash && ros2 run vrchat_ros2_bridge sim stop'
docker stop vrchat-ros2
```

## 検証範囲

Lyrical・Qt6でBurgerの表示とカステラちゃんのパネル付き起動をWSLgで確認しました。2台の模擬サーバーで接続先を指定した際は、選択した名前空間だけが要求を受信しました。

2026年12月23日にWindows版VRChat、Castella Sensors、Spoutを使って一括起動しました。RViz2は管理用4サービス、機体記述、`/lrf_1/scan`、`/camera_2/points` に接続しました。静止状態の5秒間に別のROS購読ノードで、同一時刻のRGB・深度・点群・姿勢を146組受信しました。中央深度は無効でした。距離計の送受信は双方ともBest Effortでしたが、静止中のスキャンは0件です。走行指令は出していません。CLIで停止し、外部制御解除を確認しました。

このときRViz2が終了時にシグナル11で異常終了しました。模擬RGB-D入力でもパネルの有無にかかわらず通信スレッドで再現しました。Linux版Lyricalの標準配置でFast DDSを使用する場合、RViz2プロセスだけに `LD_PRELOAD=/opt/ros/lyrical/lib/librmw_fastrtps_cpp.so` を設定し、終了まで通信ライブラリを保持します。既存の `LD_PRELOAD` がある環境は変更しません。

対策後の模擬点群による終了試験は、パネルあり・なし各5回とも正常でした。WSLgで下記の回帰試験も両構成で通過しました。

### 対策後のVRChat実接続

2026年12月23日に上記と同じ機体で `--rviz-panel` を使い、起動から終了まで3回繰り返しました。各回とも4つの管理サービスへの接続と `PAUSED`、`ready True` を確認し、5秒間だけ時刻を集計しました。画像は保存していません。

| 回 | RGB・深度・点群（各） | 姿勢 | 4トピックで同一時刻 | RViz2終了 |
|---|---:|---:|---:|---|
| 1 | 149 | 148 | 148 | 正常 |
| 2 | 148 | 147 | 147 | 正常 |
| 3 | 146 | 146 | 145 | 正常 |

毎回CLIで停止を要求し、`STOPPED` と `external False` を確認してから `docker stop` を実行しました。ROS 2 launchの終了だけでなく、RViz2の正常終了ログも確認しました。全回とも走行指令は送っていません。静止中のスキャンは0件で、各計測終了時の中央深度は無効でした。走行中の終了試験、異常終了の根本原因の特定、他のROS 2配布版でのGUI試験は残っています。

### VRChatを使わずに終了処理を試す

上の2種類のイメージをビルドした後、PowerShellで実行します。模擬OSCと模擬Spoutをコンテナ内で生成します。パネルの接続確認にROSグラフを使い、状態遷移はテストノードが要求します。RViz2プロセス自体の正常終了も検査します。

```powershell
wsl.exe --exec docker run --rm -e DISPLAY=:0 -e LIBGL_ALWAYS_SOFTWARE=1 -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro vrchat-ros2:rviz bash -c 'source install/setup.bash && python3 tests/ros_lifecycle.py --viewer rviz'
wsl.exe --exec docker run --rm -e DISPLAY=:0 -e LIBGL_ALWAYS_SOFTWARE=1 -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro vrchat-ros2:panel bash -c 'source install/setup.bash && python3 tests/ros_lifecycle.py --viewer rviz_panel'
```
