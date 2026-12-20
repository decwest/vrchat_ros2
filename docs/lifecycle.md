# Hybrid機体の開始・一時停止・リセット

[GazeboのROS 2 Simulation Interfaces](https://gazebosim.org/docs/rotary/ros2_sim_interfaces/)と共通のサービスで、[共通URDF](plugins.md)から生成したHybrid機体を1台制御します。管理対象はロボットの運動とアバターの固定です。参加者、ワールド、時計、センサーは一時停止中も動きます。実時間のまま使い、`use_sim_time` は有効にしません。

## 起動

既存の `robot.launch.py` に `managed:=true` を追加します。省略時は従来どおり自動で走行指令を受け付けます。管理モードは同一ROSドメインのGazeboとサービス名が重なるため、併用する場合はROSドメインを分けてください。PilotやほかのOSC送信プログラムは停止します。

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

5. 別端末から `docker exec -it robot bash` で入り、`source install/setup.bash` を実行します。次のコマンドは必要なときに1行ずつ使います。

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
ros2 service call /gzserver/get_simulator_features simulation_interfaces/srv/GetSimulatorFeatures '{}'
ros2 service call /gzserver/get_simulation_state simulation_interfaces/srv/GetSimulationState '{}'
ros2 service call /gzserver/set_simulation_state simulation_interfaces/srv/SetSimulationState '{state: {state: 2}}'
ros2 service call /gzserver/set_simulation_state simulation_interfaces/srv/SetSimulationState '{state: {state: 1}}'
ros2 service call /gzserver/reset_simulation simulation_interfaces/srv/ResetSimulation '{scope: 2}'
ros2 service call /gzserver/set_simulation_state simulation_interfaces/srv/SetSimulationState '{state: {state: 0}}'
```

状態値は0がSTOPPED、1がPLAYING、2がPAUSEDです。直接サービスを呼ぶ場合、停止後はPAUSEDを要求して `ready=True` を確認してからPLAYINGを要求します。未準備時の再生要求はエラーになり、後から自動実行されません。リセットはSTATE（2）、DEFAULT（0）、ALL（255）を受け付け、この実装が保持する機体状態を初期化します。時刻リセット、動的生成、ステップ実行、VRChatの終了は未対応です。

## 観測と異常時の動作

- `VRCROS_External` が真になった後、姿勢と固定指令を送ります。`VRCROS_Lock` の応答が必要です。機体の外部制御が解除された場合、明示的な固定解除、アバター変更通知ではSTOPPEDに戻ります。
- 固定応答、設定されたシェーダー姿勢または有効深度の途絶が1秒を超えるとPAUSEDになります。Spoutの送信停止と復号失敗はROS側では同じ受信途絶として扱います。
- シェーダー搭載時は最初のワールド姿勢を原点とします。オドメトリとの差が15 cmまたは15°を超えた状態が0.5秒以上続くとPAUSEDになります。原因を解消し、必要ならリセットしてから手動で再開します。姿勢のない機体ではこの比較はできません。
- RGB-Dの中央2×2画素がすべて無効なら警告します。ほかに有効な画素があれば手動走行は可能です。距離計は変化通知のため静止時に配信が止まる場合があります。`ready` は通信と状態の確認用で、前方の安全性や障害物回避を保証しません。

## 動作確認

2026-12-21、PC版VRChatのCastella SensorsとDocker DesktopのROS 2 Lyricalで確認しました。PAUSED中の速度入力で変位は0 m。再生して約1秒前進した後、一時停止時と新規指令なしの再開時はともに0.1016 m、リセット後は0 mでした。シェーダー観測とオドメトリの両方で確認しました。停止から再生した後にWindowsの受信プログラムを終了するとPAUSEDへ移り、受信途絶中の再開要求は拒否されました。

[統合テスト](../tests/ros_lifecycle.py)は実際のサービスと模擬OSC・Spoutを使い、故障時に機体位置が変わらないケースやアバター変更も検査します。
