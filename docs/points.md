# RGB-DをRViz2で見る

[従来のSpout版](spout.md)は80 × 60、**Create Spout 160 test avatar from URDF** で生成した `(ROS 2 Spout 160)` は160 × 120です。大きい方ではSpoutの出力解像度を最低968 × 640 pxにし、読み取り時に `--large` を指定します。機体カメラの垂直画角60°、深度の単位、取付位置は共通です。

## Windows・WSL 2での起動

Docker DesktopのWSL連携とWSLgを使います。リポジトリ直下で、通常のROS 2イメージにRViz2を追加します。既存の走行コンテナーが同じポートを使用していれば先に停止します。

```bash
docker build -t vrchat-ros2 .
docker build -t vrchat-viewer -f Dockerfile.rviz .
docker run -d --rm --name vrchat-view -e DISPLAY=:0 -e LIBGL_ALWAYS_SOFTWARE=1 \
  -v /mnt/wslg/.X11-unix:/tmp/.X11-unix:ro \
  -p 127.0.0.1:9001:9001/udp -p 127.0.0.1:9010:9010/udp \
  vrchat-viewer bash -lc 'source /ws/install/setup.bash && exec ros2 launch vrchat_ros2_examples diffbot.launch.py osc_host:=host.docker.internal listen_host:=0.0.0.0 compensate_yaw:=true'
docker exec -d vrchat-view bash -lc 'source /ws/install/setup.bash && exec ros2 run vrchat_ros2_bridge pose_publisher --ros-args -p listen_host:=0.0.0.0'
docker exec -d vrchat-view bash -lc 'source /ws/install/setup.bash && exec ros2 run tf2_ros static_transform_publisher --qx -0.5 --qy 0.5 --qz -0.5 --qw 0.5 --frame-id laser_link --child-frame-id vrchat_camera_optical_frame'
docker exec -d vrchat-view bash -lc 'source /ws/install/setup.bash && exec rviz2 -d /ws/tools/rgbd.rviz'
```

VRChatでOSCとSpout Streamを有効にします。Windows側では[Spoutの準備](spout.md)を済ませて、送信元名を確認してから次を実行します。

```powershell
python tools/shader_stream.py --spout VRCSender1 --large --publish 9010
```

別の端末で購読数と時刻を検査できます。80 × 60版では両方のコマンドから `--large` を外します。

```bash
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && python3 tools/camera_topics.py --large --points --seconds 10'
```

終了時は読み取りをCtrl+Cで止め、`docker stop --signal SIGINT vrchat-view` を実行して、VRChatでもSpout Streamをオフにします。

## 点群の仕様

- `/vrchat/camera/points` に `sensor_msgs/msg/PointCloud2` をSensor Data QoSで配信します。購読者がいるときだけ計算します。位置姿勢、画像、内部パラメーターと同じ受信処理時刻を使います。
- [光学フレーム](camera_trial.md#画像の仕様)で深度をZとし、X = (u − cx) Z / fx、Y = (v − cy) Z / fy とします。右・下・前が正で、単位はmです。RGBはPCL互換の32 bit領域に0x00RRGGBBで格納します。
- 行と列は画像のまま保持します。無効な奥行きではXYZをすべてNaNにします。80 × 60で4,800点、160 × 120で19,200点分の領域を持ちます。
- [RViz2の設定](../tools/rgbd.rviz)は固定フレームを `laser_link` にし、機体と一緒に移動する視点で表示します。グリッドの高さはサンプル機の床面を仮定しています。地図への蓄積やSLAMは行いません。
- 160 × 120では画像を30行ずつ4分割します。各UDPパケットは[従来形式](pose_publisher.md)の識別子を `VRH` と1バイトの行群番号（0〜3）に置き換えたものです。同じ描画時刻・姿勢の4件がそろってから配信します。新しいフレームを受けると古い未完成のフレームを破棄します。

## 2026-12-14の検証

Unity 2022.3.22f1、SDK 3.10.7、WindowsのVRChatデスクトップ版、Spout 1920 × 1080、WSL 2・DockerのROS 2 Lyricalで実施しました。初回はアバターを切り替えた後にパネルもOSCの応答も得られませんでした。VRChatの再起動後、Spout 160版を装着し、走行系を起動すると復旧しました。原因は未特定です。

### 実走

RViz2をWSLgに表示し、色付きの点群を目視で確認しました。25秒間でWindows側は初期化中の3回を除き726組を復号しました。ROS 2側では姿勢、RGB、深度、両CameraInfo、点群の6トピックが同一時刻で725組（平均29.0組/秒）そろいました。1組の差は、UDPの欠落か、受信周期内の最新値選択かを区別できません。これは配信頻度で、各Cameraの描画頻度は未測定です。

| 停止点 | 描画位置 (x, y) [m] | ヨー角 | 中央深度 [m] | 有効点数 |
| --- | ---: | ---: | ---: | ---: |
| 開始 | (0, 0) | 0° | 無効 | 17,260 |
| 前進後 | (0.9974, 0) | 0° | 無効 | 17,029 |
| 左旋回後 | (0.9974, 0) | 89.7468° | 1.195 | 19,200 |
| 再前進後 | (1.0000, 0.5974) | 89.7468° | 0.567 | 19,200 |
| 後退後 | (0.9974, 0.0024) | 89.7468° | 1.193 | 19,200 |

各停止点の記録直前0.25秒の中央値です。中央4画素に有限の深度があったのは422組でした。点群全体の有効点数は17,008〜19,200です。正面Rayは左旋回後1.715 m、再前進後1.118 m、後退後1.713 mでした。描画面とコライダーの距離に差があり、一定の補正量は仮定していません。

### 既知の形状と転送試験

- [Unity検証シーン](camera_trial.md#unityでの距離と位置合わせの検証)で、0.5〜7.5 mの平面の最大差は両解像度とも1 mmでした。160 × 120版では、赤い目印の正面825画素と側面25画素の計850画素が深度の手前の領域と一致しました。80 × 60版では221画素でした。
- WindowsからDockerへ検証画像40組を送る試験で、4パケットを続けて送ると7組、3 ms間隔で39組、4 ms間隔で40組がそろいました。各1試行の結果です。現在は4 ms間隔です。RViz2でも赤い目印と緑の壁の描画を確認しました。
- [点群テスト](../tests/test_cloud.py)で両解像度の投影と無効点、[転送テスト](../tests/test_observation.py)で断片の逆順・重複・欠落、[ROS 2テスト](../tests/ros_observation.py)で点群の時刻・座標・色を確認できます。

[Spoutの手順](spout.md) · [README](../README.md)
