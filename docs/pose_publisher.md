# PosePublisher の設計と動かし方

目的は、VRChatがローカルで描画した `base_link` をROS 2から観測し、コントローラーのオドメトリと比較することです。[2方式の実測結果](pose_results.md)から、主経路にはワールド座標と描画時刻を取得できるシェーダーを選びました。Contactは原点からの相対姿勢を別途照合するために使います。

## データの流れ

```mermaid
flowchart LR
    A["base_link のモデル行列"] --> B["VPR1 マーカー"]
    C["機体の Camera 2台"] --> D["色・深度パネル（任意）"]
    B --> E["Windowsで検査・復号"]
    D --> E
    E -->|UDP 9010| F["PosePublisher"]
    F --> G["/vrchat/pose"]
    F --> H["画像と CameraInfo（任意）"]
```

[Windows側](../tools/shader_stream.py)は画面の観測に専念し、アバターへ指令を送りません。[ROS側](../ros2/vrchat_ros2_bridge/vrchat_ros2_bridge/pose_publisher.py)はオドメトリや `/cmd_vel` を購読しません。通常の走行系と並行して起動でき、追加のUnityランタイムスクリプトは不要です。

| 項目 | 実験用ノードの契約 |
| --- | --- |
| 出力 | `/vrchat/pose`、[geometry_msgs/msg/PoseStamped](https://github.com/ros2/common_interfaces/blob/rolling/geometry_msgs/msg/PoseStamped.msg)、Sensor Data QoS |
| 基準 | `header.frame_id = vrchat_world`。そのワールドのUnity座標 (X,Y,Z) をROSの (Z,−X,Y) に変換。単位はm |
| 向き | 前方ベクトルから平面のヨー角 ψ を算出。クォータニオンは (0,0,sin(ψ/2),cos(ψ/2))。高さは実測値を残す。ロール・ピッチの測定は対象外 |
| 時刻 | `header.stamp` は受信ループで最新値を採用した時点のROS時刻。描画側の [`_VRChatTimeNetworkMs`](https://creators.vrchat.com/worlds/udon/vrc-graphics/vrchat-shader-globals/) は新旧の判定に使用。露光時刻やROS時刻への変換は行わない |
| 未観測 | 読めない場合は配信を休止。直近の姿勢の再送、オドメトリの代入、Contactへの自動切り替えは行わない。利用側は最終受信からの経過時間を監視する |
| TF | 既存の `odom → base_link` は `diff_drive_controller` が担当。実験ノードはTFを発行しない。ワールド、地図、オドメトリの原点が一致するとは仮定しない |

### オドメトリと比較する手順

1. 等倍のアバターを平面に置き、ブリッジが原点を固定してから機体が静止した状態で0.5秒以上待ちます。観測の欠落や固定直後の過渡状態に注意します。
2. 同じ停止区間から観測の初期姿勢 `W0` とオドメトリの初期姿勢 `O0` を別々に記録します。移動量は平面剛体変換 `inverse(W0) × W(t)` と `inverse(O0) × O(t)` で比較します。[相対姿勢の計算](../ros2/vrchat_ros2_plugins/vrchat_ros2_plugins/pose.py)では初期ヨー角も取り除きます。
3. 実験者だけが移動する場合は、基準を更新せず `vrchat_world` 内の静止を検査します。再固定、アバター変更、スケール変更、別ワールドへの移動では試行を分けます。シェーダーだけではこれらの境界を自動判定できません。読み取りと受信ノードを再起動してください。

`/ground_truth/pose` は今後の設計候補です。自動で試行を区切る仕組み、配信停止を検知する仕組み、ワールド間の再現性を確認するまでは評価用の名前で使います。

## Windows と WSL 2・Docker で試す

1. [姿勢計測版](pose_trial.md)または[カメラ版](camera_trial.md)を **Build & Test** で装着し、OSCを有効にします。既存のコンテナーがUDP 9001を使用中の場合は先に停止します。
2. リポジトリ直下からDocker Desktopで実験用のdiffbotを起動します。下の例は、このリポジトリが生成する45°刻みのFX用にヨー角補正を明示的に有効にしています。

```powershell
docker build -t vrchat-ros2 .
docker run -d --rm --name vrchat-view -p 127.0.0.1:9001:9001/udp -p 127.0.0.1:9010:9010/udp vrchat-ros2 bash -lc 'source /ws/install/setup.bash && exec ros2 launch vrchat_ros2_examples diffbot.launch.py osc_host:=host.docker.internal listen_host:=0.0.0.0 compensate_yaw:=true'
docker exec -d vrchat-view bash -lc 'source /ws/install/setup.bash && exec ros2 run vrchat_ros2_bridge pose_publisher --ros-args -p listen_host:=0.0.0.0'
```

3. WindowsのPythonで左上のマーカーを読み取ります。カメラも使う場合は次のコマンドを[カメラ用](camera_trial.md)に置き換えます。読み取りプロセスは1つだけ起動します。

```powershell
python -m pip install mss==10.1.0
python tools/shader_stream.py --publish 9010
```

4. 別の端末で受信を確認します。ウィンドウが左上に重ならないようにします。

```powershell
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && ros2 topic echo /vrchat/pose --once --qos-reliability best_effort'
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && python3 -u tools/drive_trial.py --round-trip'
```

5. 読み取りをCtrl+Cで止め、`docker stop --signal SIGINT vrchat-view` でコンテナーを停止します。OSCブリッジの正常終了時に原点固定を解除します。

通常の視界にパネルを表示せずに計測するには、[Spout版](spout.md)で手順1と3を置き換えます。ROS 2の起動は共通です。

### 補正の適用範囲

[実測した中間角度のずれ](pose_results.md#四隅と回転補間)を補う処理は[OSC送信側](../ros2/vrchat_ros2_bridge/vrchat_ros2_bridge/osc.py)で1回だけ行います。実験用コマンドでは有効を推奨します。従来の起動コマンドや手製のFXとの互換性のため、引数省略時は `false` です。将来、生成アバターが回転キー間隔を伝えられるようになれば、対応する設定で自動的に有効にできます。実測した姿勢には逆補正をかけません。

### ローカル転送の境界

以下は80 × 60版の形式です。160 × 120版では[4分割転送](points.md#点群の仕様)を使います。どちらでも購読者がいれば同じ時刻の色付き点群も配信します。

[転送形式 VRO1](../ros2/vrchat_ros2_plugins/vrchat_ros2_plugins/observation.py)は、識別子4バイト、描画時刻uint32、x・y・yaw・高さのfloat64をネットワークバイト順で並べます。40バイトの姿勢だけ、またはRGB8とリトルエンディアン32FC1を続けた33,640バイトのペアだけを受け付けます。受信側は32 bit時刻の周回を考慮し、重複と逆順を破棄します。最大16件を1回で読み、最新の有効値を採用します。

この形式は同一PC内の試験用です。送信先は固定の `127.0.0.1` です。Dockerではポートをホストのループバックに限定して公開します。外部ネットワークでの断片化、認証、再送、帯域制御は対象外です。ROS 2の配信範囲はDDSのネットワーク設定にも依存します。

[全体設計](architecture.md) · [プラグイン](plugins.md) · [README](../README.md)
