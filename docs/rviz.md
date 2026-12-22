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
- `RobotModel` は `robot_description` を購読します。距離計とRGB-Dが設定された場合だけ、URDFのトピックに合わせて `LaserScan` と `PointCloud2` が追加されます。起動直後に信頼性の警告が出たら、`ros2 topic info -v <トピック名>` で最終的な購読が `BEST_EFFORT` になったか確認します。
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

Lyrical・Qt6でBurgerの表示とカステラちゃんのパネル付き起動をWSLgで確認しました。検証用のOSC送信先はコンテナ内に限定しています。2台の模擬サーバーで接続先の指定も試験しました。実際のVRChatに接続した先行版では操作後に試験プログラムが異常終了したことがあり、原因は未確定です。新しい一括起動でのVRChat実走と、他のROS 2配布版でのGUI確認は残っています。
