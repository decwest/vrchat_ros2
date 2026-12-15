# Phase 4　カステラちゃんをVRChatで走らせる

[色付きモデル](model.md)の外観と固定リンクを使い、ROS 2の速度指令で全方位移動します。Windows版VRChatとDockerで動作します。Gazebo・SteamVR・ワールドの改修は不要です。

## 軽量モデルを作る

[ytlab_castella の検証版](https://github.com/Takahashi-Lab-Keio/ytlab_castella/tree/df336bfcad9a3811885f8004bfac4cd31054bae8/ytlab_castella_modules)を隣に用意し、vrchat_ros2のルートで実行します。Windows PowerShell、Python 3.12で検証しました。

```powershell
python -m pip install numpy pymeshlab==2025.7.post1 SpoutGL==0.1.2
python tools/prepare_castella.py ../ytlab_castella/ytlab_castella_modules ../castella-lite
$pkg = (Resolve-Path ../castella-lite/ytlab_castella_modules).Path
$model = "$pkg/urdf/castella.urdf"
```

[変換処理](../tools/prepare_castella.py)は新しい出力先を必要とします。STLの頂点を共有化し、部品別に二次誤差を使って辺を縮約します。外装パネル、ディスプレイ、顔のDAEとPNGはそのままコピーします。部品の外接箱の各端が3 mmを超えて変わる場合、または全体が30,000三角形を超える場合は失敗します。失敗した出力は使わず別の出力先で再生成してください。元のモデル、生成物、アバターはこのリポジトリには含みません。

| Unityで確認した項目 | 元のモデル | 軽量版 |
| --- | ---: | ---: |
| visual数 | 13 | 13 |
| ロボットの三角形数 | 743,098 | 24,390 |
| 外形（前後 × 左右 × 高さ） | 約0.82 × 0.50 × 0.84 m | 約0.82 × 0.50 × 0.84 m |

削減率は96.72%です。部品別の外接箱の最大変化は2.65 mmで、表面全体の誤差は未評価です。丸い車輪やセンサーには多角形の角が残ります。アバター全体の負荷、描画回数、フレームレートは別途評価が必要です。

## UnityとVRChat

1. [Unityパッケージ](../unity/VRChatROS2)を追加した作業用プロジェクトで、ロボットを付けていないアバターのルートを選択します。
2. **Tools → VRChat ROS 2 → Create Castella test avatar from URDF** で生成した `castella.urdf` を選びます。元のアバターを無効にし、複製だけを **Build & Test** します。アップロードはしません。
3. VRChatのホームでSDK Test Avatarsから末尾が **(ROS 2 Castella)** のものを選び、OSCと[Spout Stream](spout.md)をオンにします。1920 × 1080、Lens VisibilityはOffで構いません。

## ROS 2と走行試験

```powershell
docker build -t vrchat-ros2:castella .
docker run --rm -d --name vrchat-castella -v "${pkg}:/model:ro" -p 127.0.0.1:9001:9001/udp -p 127.0.0.1:9010:9010/udp vrchat-ros2:castella bash -lc 'source /ws/install/setup.bash && exec ros2 launch vrchat_ros2_examples castella.launch.py model_file:=/model/urdf/castella.urdf osc_host:=host.docker.internal listen_host:=0.0.0.0'
python tools/shader_stream.py --list-spout
```

起動すると機体の基準位置を固定します。送信元名は実際の出力に合わせます。周囲に十分な余裕を取り、別の速度配信元は止めてください。

```powershell
docker exec -d vrchat-castella bash -lc 'source /ws/install/setup.bash && python3 tools/camera_topics.py --large --points --seconds 32 >/tmp/report 2>&1'
$reader = Start-Process python -ArgumentList "-B tools/shader_stream.py --spout VRCSender1 --urdf `"$model`" --publish 9010 --seconds 26" -PassThru -WindowStyle Hidden
Start-Sleep -Seconds 3
docker exec vrchat-castella bash -lc 'source /ws/install/setup.bash && python3 -u tools/omni_trial.py'
$reader.WaitForExit()
Start-Sleep -Seconds 8
docker exec vrchat-castella cat /tmp/report
docker stop --signal SIGINT --timeout 10 vrchat-castella
```

[試験](../tools/omni_trial.py)は開始時と各停止点で新しい姿勢を要求します。途中で異常終了した場合も最後のdocker stopを実行します。終了後はVRChatでSpoutをオフにできます。

- [VelocityControl](../ros2/vrchat_ros2_plugins/vrchat_ros2_plugins/velocity.py) は時刻入りの `/cmd_vel`（TwistStamped）の機体前方・左方向・左旋回を積分します。空のframe_id、base_footprint、base_linkを受け付けます。並進合成速度1 m/s、角速度π rad/s、各軸±5 mの範囲で動きます。範囲外の指令や0.5秒の期限切れで停止します。ヨー補正は既定で有効です。
- `/odom` とTFは指令から求めた運動です。シェーダーは `base_footprint` の描画姿勢を `/vrchat/pose` として別に観測します。原点は各々の開始姿勢です。車輪の回転、慣性、衝突応答、障害物回避は扱いません。
- `realsense_2_link` のRGB-Dは160 × 120、水平画角1.518 rad、0.4〜8 mです。TFで光学軸の正のZが機体前方、取付位置が前方0.310 m、高さ0.8114 mであることを確認しました。実センサーと同じ解像度やノイズは再現していません。
- `/scan` は機体前方0.40 m、高さ0.20 mに設けた仮想の19方向の距離計です。実機の複数のLRFや3D LiDARは未実装です。OSCの変化通知を使うため静止時には配信が止まることがあります。

## 2026-12-16の実験

Starlight Home、デスクトップ、Unity 2022.3.22f1、SDK 3.10.7、WSL 2・Docker、ROS 2 Lyricalで実施しました。顔・色と走行は利用者も目視確認しました。

| 初回の停止点 | シェーダーの前方位置 m | 左方向位置 m | 左旋回 ° |
| --- | ---: | ---: | ---: |
| 左移動 | 0.0000 | 0.3751 | 0 |
| 前進 | 0.3750 | 0.3751 | 0 |
| 後退 | -0.0001 | 0.3751 | 0 |
| 右移動 | -0.0001 | 0.0000 | 0 |
| 旋回・停止 | -0.0001 | 0.0000 | 45.012 |

各停止点でオドメトリとの差は小数第2位までのmm表示で0.00、角度は小数第3位までの度表示で0.000でした。停止後の比較であり、走行中の遅延や絶対位置の精度は示しません。24秒のSpout受信で姿勢・RGB・深度・両CameraInfo・点群の同一スタンプが691組、走行試験中に337件のスキャンを受け取りました。フレームが揃っていても深度無効画素はあります。

コンテナ再起動後は目視用の再走行、続いて計測付き再走行を実施しました。後者では697組を受信し、旋回は45.010°でした。再起動後の2試行とも走行中のスキャンは0件でした。原因は未確定です。その後の[再接続試験と前方監視](front_monitor.md)で、欠測時の停止を確認しました。

[CI試験](../tests/ros_omni.py)はモデル資産を必要としない代替URDFで斜め移動、期限切れ停止、TF、OSCの符号を確認します。実際のメッシュ・VRChat・Spoutは上記のローカル試験で確認します。
