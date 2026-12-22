# Hybrid機体の開始・一時停止・リセット

[GazeboのROS 2 Simulation Interfaces](https://gazebosim.org/docs/rotary/ros2_sim_interfaces/)と共通のサービスで、[共通URDF](plugins.md)から生成したHybrid機体を1台制御します。管理対象はロボットの運動とアバターの固定です。参加者、ワールド、時計、センサーは一時停止中も動きます。実時間のまま使い、`use_sim_time` は有効にしません。

## 一括起動

GUIは既定でオフです。[RViz2の表示と操作パネル](rviz.md)を追加する場合は、先に対応するイメージを用意します。

1. 初回のみUnityで[機体を作成](plugins.md)します。Docker Desktopを使う場合はリポジトリのルートで `docker build -t vrchat-ros2:desktop .` を実行します。Spoutを使う場合はWindowsのPythonに `python -m pip install SpoutGL==0.1.2 numpy` を実行します。
2. 手動でVRChatにログインし、参加するワールドと対応するHybridアバターを選びます。VRChat本体のOSCをオンにします。姿勢またはカメラを選択した機体はストリームカメラで自身を描画対象にしてSpout Streamをオンにします。Pilotや既存の中継は止め、開始地点で静止します。Unity Editorは起動不要です。
3. 以下の環境に合う方法を**一つだけ**実行します。機体メニューのOSC切り替えと固定は管理モードが要求します。起動だけで走行は始まりません。

### Windows + Docker Desktop（WSL 2）

PowerShellで、Unityに渡したものと同じURDFを指定します。

```powershell
python tools/bringup.py ../with-sensors/ytlab_castella_modules/urdf/castella.urdf
```

[Windows起動ツール](../tools/bringup.py)はURDFを確認し、ローカルUDP 9001を確保します。Spoutが必要な機体だけWindows側の受信プロセスを起動します。DockerにURDFを読み取り専用で渡し、下記のROS 2 launchを実行します。OSC中継はWindows側で動作し、UDP 19001からコンテナの9001へ転送します。Spout用のUDP 9010は必要なときだけ公開します。ホスト側の公開先はループバックに限定します。

- Burgerは `python tools/bringup.py ../with-sensors/turtlebot3_description/urdf/turtlebot3_burger.urdf`。Spoutは不要です。
- `--dry-run` で起動予定を確認できます。送信元を変更するときは `--spout VRCSender2`、コンテナ名を変更するときは `--name robot` を指定します。
- 別のPowerShellで `docker exec -it vrchat-ros2 bash`、続いて `source install/setup.bash` を実行して下のCLIを使います。終了時は `sim stop` 相当の操作後に起動端末でCtrl+Cを押します。別端末の `docker stop vrchat-ros2` でも終了できます。起動ツールが自身のコンテナと受信プロセスを片付けます。VRChat本体とSpout Streamは手動で終了します。

### ROS 2がインストールされたホスト

```bash
ros2 launch vrchat_ros2_examples vrchat.launch.py model_file:=/path/to/robot.urdf
```

[vrchat.launch.py](../ros2/vrchat_ros2_examples/launch/vrchat.launch.py) は `robot_state_publisher` と管理ノードを起動します。管理ノードが速度制御、OSC送受信、距離計、状態管理を担当します。姿勢またはRGB-Dがあれば `pose_publisher` も起動します。WindowsネイティブのROS 2ではVRChatと直接OSC通信し、必要な場合は同じPythonでSpout受信も起動します。Linuxでのlaunch単独実行時はWindowsのプロセスを起動できないため、Windowsからの転送が必要です。Dockerの場合は上の一括起動を推奨します。

### 名前空間と旧構成

既定は `/vrchat` です。旧スクリプトが `/gzserver` を使う場合のみ、launchに `service_namespace:=/gzserver`、起動ツールとCLIには `--namespace /gzserver` を指定します。別名のサービスは同時に登録しません。この設定は管理サービスだけが対象です。Gazeboと同時起動する場合は機体の指令・観測・TFが衝突しないようにROSドメインなども分けます。

## 個別起動（切り分け用）

既存の `robot.launch.py` に `managed:=true` を追加します。省略時は従来どおり自動で走行指令を受け付けます。

1. VRChatで対応するHybridアバターを装着し、本体のOSCを有効にします。実験の開始位置で静止し、機体の前に空間を確保します。管理モードが機体メニューのOSCを切り替えます。
2. Windowsで以下を実行します。センサーなしの機体でも固定と外部制御の応答が必要です。中継を使う場合はホスト側のUDP 9001をDockerに直接割り当てません。

```powershell
python tools/scan_relay.py --feedback
```

3. 姿勢またはRGB-Dを選んだ機体では[Spout](spout.md)をオンにし、別のPowerShellで次を実行します。送信元とモデルのパスを環境に合わせます。

```powershell
$model = (Resolve-Path ../with-sensors/ytlab_castella_modules/urdf/castella.urdf).Path
python tools/shader_stream.py --list-spout
python tools/shader_stream.py --spout VRCSender1 --urdf "$model" --publish 9010
```

4. 別のPowerShellでROS 2を起動します。Burgerの場合はモデルを `../with-sensors/turtlebot3_description/urdf/turtlebot3_burger.urdf` に替えます。

```powershell
$model = (Resolve-Path ../with-sensors/ytlab_castella_modules/urdf/castella.urdf).Path
docker build -t vrchat-ros2:life .
docker run --rm -it --name robot -v "${model}:/model.urdf:ro" -p 127.0.0.1:19001:9001/udp -p 127.0.0.1:9010:9010/udp vrchat-ros2:life bash -c 'source install/setup.bash && exec ros2 launch vrchat_ros2_examples robot.launch.py managed:=true model_file:=/model.urdf osc_host:=host.docker.internal listen_host:=0.0.0.0'
```

5. 別端末から `docker exec -it robot bash` で入り、`source install/setup.bash` を実行します。

## 操作コマンド

| コマンド | 動作 |
| --- | --- |
| `ros2 run vrchat_ros2_bridge sim status` | 状態、準備状況、受信からの秒数、直近の中断理由を表示。 |
| `ros2 run vrchat_ros2_bridge sim play` | 準備済みなら新しいTwistStampedの受け付けを開始。STOPPEDからは先に固定を依頼し、最長5秒待機。 |
| `ros2 run vrchat_ros2_bridge sim pause` | 速度をゼロにしてその位置を維持。STOPPEDからは現在の場所で固定を準備。 |
| `ros2 run vrchat_ros2_bridge sim reset` | 固定を維持し、開始位置・向きに即時復帰してPAUSED。STOPPEDならそのまま。 |
| `ros2 run vrchat_ros2_bridge sim stop` | 内部状態を初期化し、固定と機体のOSCモードを解除して追従に戻す。 |

起動時はPAUSEDで、外部制御への切り替えと機体の固定を自動で要求します。`play` 後はモデルに設定したトピックへ新しい速度指令を送ります。一時停止以前の指令は再利用しません。終了時は `stop` を実行して追従を目視し、ROS 2、中継、受信プログラム、Spout Streamを停止します。UDPのため強制終了や通信断時の解除は保証できません。

## ROS 2サービス

[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces) の標準型を使用します。サービスの成功は制御状態の変更を表します。描画側の反映は `/diagnostics` の `vrchat_ros2/session` と `/vrchat/pose` で確認します。

```bash
ros2 service call /vrchat/get_simulator_features simulation_interfaces/srv/GetSimulatorFeatures '{}'
ros2 service call /vrchat/get_simulation_state simulation_interfaces/srv/GetSimulationState '{}'
ros2 service call /vrchat/set_simulation_state simulation_interfaces/srv/SetSimulationState '{state: {state: 2}}'
ros2 service call /vrchat/set_simulation_state simulation_interfaces/srv/SetSimulationState '{state: {state: 1}}'
ros2 service call /vrchat/reset_simulation simulation_interfaces/srv/ResetSimulation '{scope: 2}'
ros2 service call /vrchat/set_simulation_state simulation_interfaces/srv/SetSimulationState '{state: {state: 0}}'
```

状態値は0がSTOPPED、1がPLAYING、2がPAUSEDです。直接サービスを呼ぶ場合、停止後はPAUSEDを要求して `ready=True` を確認してからPLAYINGを要求します。未準備時の再生要求はエラーになり、後から自動実行されません。リセットはSTATE（2）、DEFAULT（0）、ALL（255）を受け付け、この実装が保持する機体状態を初期化します。時刻リセット、動的生成、ステップ実行、VRChatの終了は未対応です。

## 実験中の時刻

一時停止中も参加者は移動でき、視線や映像の観測には時間順序が必要です。現段階の対人実験ではROS時刻を実時間で進め、通信監視には単調増加時計を使います。リセットでもタイムスタンプは巻き戻しません。今後の試行区切りは開始・一時停止・再開・終了イベントとして記録する案です。記録の再生や倍速評価では別途 `/clock` の利用を検討できます。

## 観測と異常時の動作

- `VRCROS_External` が真になった後、姿勢と固定指令を送ります。`VRCROS_Lock` の応答が必要です。機体の外部制御が解除された場合、明示的な固定解除、アバター変更通知ではSTOPPEDに戻ります。
- 固定応答、設定されたシェーダー姿勢または有効深度の途絶が1秒を超えるとPAUSEDになります。Spoutの送信停止と復号失敗はROS側では同じ受信途絶として扱います。
- シェーダー搭載時は最初のワールド姿勢を原点とします。オドメトリとの差が15 cmまたは15°を超えた状態が0.5秒以上続くとPAUSEDになります。原因を解消し、必要ならリセットしてから手動で再開します。姿勢のない機体ではこの比較はできません。
- RGB-Dの中央2×2画素がすべて無効なら警告します。ほかに有効な画素があれば手動走行は可能です。距離計は変化通知のため静止時に配信が止まる場合があります。`ready` は通信と状態の確認用で、前方の安全性や障害物回避を保証しません。

## 動作確認

### 一括起動から終了まで（2026-12-22〜23）

実装 `998999f`、PC版VRChatのCastella Sensors、Windowsの `tools/bringup.py`、Docker DesktopのROS 2 Lyricalで確認しました。VRChat本体のOSCとSpout Streamを有効にした後、一括起動で外部制御、固定、センサー受信が成立し、PAUSEDで待機しました。操作には `/vrchat` のサービスを使用しました。

| 試験 | 観測結果 |
| --- | --- |
| 一時停止と再開 | PAUSED中の速度入力では変位0 m。前進後に一時停止し、さらに1秒間前進指令を送っても、再開して1.2秒間新しい指令を送らなくても、前進量は0.4073 mのまま。 |
| 走行とリセット | 左移動後の相対yは0.4079 m、左旋回後の相対ヨー角は61.1729°。往復後に再度前進し、相対xが0.2040 mの位置からリセット。シェーダー姿勢とオドメトリがともに原点へ復帰しPAUSED。着用者も前後・左右・旋回と原点復帰を確認。 |
| 同時計測 | 約27.3秒の観測区間でLaserScan 601件、全体で19方向に有限値あり。姿勢807件。RGB、深度、深度CameraInfo、点群が同一ROS時刻で807組。160×120の有効深度は平均18,406画素。中央2×2に有効値のある画像は203枚。 |
| 切断と終了 | 停止から再固定・再生後、速度ゼロのPLAYING中にVRChat側でSpout Streamをオフ。自動でPAUSEDになり、再生要求を拒否。STOPPED、外部制御解除、コンテナと中継の終了を確認。 |

この結果はROS 2で受け取ったデータの集計です。中央の深度が取得できないフレームもあるため、前方の空きや自律走行の可否を受信件数だけで判定できません。

### 個別起動

2026-12-21、PC版VRChatのCastella SensorsとDocker DesktopのROS 2 Lyricalで確認しました。PAUSED中の速度入力で変位は0 m。再生して約1秒前進した後、一時停止時と新規指令なしの再開時はともに0.1016 m、リセット後は0 mでした。シェーダー観測とオドメトリの両方で確認しました。停止から再生した後にWindowsの受信プログラムを終了するとPAUSEDへ移り、受信途絶中の再開要求は拒否されました。

[統合テスト](../tests/ros_lifecycle.py)は実際のサービスと模擬OSC・Spoutを使い、故障時に機体位置が変わらないケースやアバター変更も検査します。
