# Phase 5　前方の障害物で減速・停止する

2026-12-16、[Phase 4のカステラちゃん](castella.md)で、Nav2 Collision Monitorによる直進時の減速・停止と、深度の受信が途絶えたときの停止を確認しました。Windows版VRChatのStarlight Home、ローカルのSDK Test Avatar、Unity 2022.3.22f1、SDK 3.10.7、WSL 2・Docker Desktop、ROS 2 Lyricalを使いました。アバターの再ビルドは不要です。経路計画や迂回、動く人の検出は未検証です。

## 距離の受信を分けて確認する

- VRChatの19方向のRaycastは値が変わったときだけOSCで届きます。静止中に届かない方向は空き領域とみなせません。前回のコンテナ再起動後の欠測は今回の直接受信2試行では再現しませんでした（83、89スキャン）。原因は未確定です。
- [Windows用中継](../tools/scan_relay.py)がローカルのUDP 9001を保持します。各秒の受信数、転送数、エラー数を表示し、19方向の有効なRatioと匿名化したアバター変更通知だけを127.0.0.1:19001へ送ります。Docker側で19001を9001に転送します。キャッシュの再送は行いません。
- Windows直接受信では約6 cmの往復で9方向830更新を確認しました。中継を動かしたままROSコンテナを毎回作り直すと、約6 cmの往復3回でそれぞれ84、84、83件の `/scan` を受信しました。更新数とスキャン数は別です。1スキャンに複数の更新が含まれます。
- `local` が0ならWindowsまでのOSC受信、移動しても `forwarded` が0ならアバターのレイ出力、転送されても `/scan` が届かなければDockerのポートとブリッジを順に確認します。OSC全体の受信件数は距離更新の証拠になりません。

## 前方監視の構成

[起動設定](../ros2/vrchat_ros2_examples/launch/castella.launch.py)の `front_monitor:=true` で有効になります。既定のfalseは従来どおり全方位移動用です。直進監視では停止中も更新を判定できるRGB-Dを使います。Raycastの `/scan` は同時に記録でき、監視の入力からは独立しています。

```text
Spout → PosePublisher → /vrchat/camera/front_points ─┐
/cmd_vel (TwistStamped) ──────────────→ Collision Monitor
                                      ↓ /monitored_cmd_vel
                               velocity_control → /odom → OSC
```

- [点群の選別](../ros2/vrchat_ros2_plugins/vrchat_ros2_plugins/cloud.py)では画像中央の幅半分・高さ6画素を左右8区画に分け、全区画で範囲内の深度が80%以上ある場合だけ監視用の点群を配信します。通常の画像と点群は引き続き取得できます。
- [設定](../ros2/vrchat_ros2_examples/config/front_monitor.yaml)では機体の `base_footprint` 基準で左右各0.35 m、高さ0.12〜1.05 mを見ます。前方1.40 m以内に3点で速度を40%にし、1.00 m以内に3点で停止します。距離は機体先端からの隙間とは異なります。
- 観測の期限は0.25秒、監視後の指令期限は0.20秒です。監視モードの許可速度は前進0〜0.25 m/sで、横移動・後退・旋回は拒否します。新しい有効な観測と前進指令があれば再発進できます。停止を維持するときは指令も止めます。
- 監視対象はカメラに映った面です。近距離の死角、透明面、視野外、部分的な深度欠落があります。時刻はROS受信時刻であり、同じ映像に新しい時刻が付き続ける障害は検出できません。実機の安全機能としては使えません。

## 再現手順

[軽量版の準備と着替え](castella.md)を済ませ、通常の走行コンテナを停止します。SpoutとOSCをオンにします。Windows PowerShellでリポジトリのルートから実行します。

```powershell
docker build -t vrchat-ros2:castella .
docker build -f Dockerfile.nav2 -t vrchat-ros2:nav .
docker run --rm vrchat-ros2:nav bash -lc 'source install/setup.bash && python3 tests/ros_front.py'
python tools/scan_relay.py
```

中継を動かしたまま、別のPowerShellで以下を実行します。機体の前に2〜3 mの空間とその奥に壁がある位置で試します。起動時に位置が固定されます。ほかの速度指令は止めてください。

```powershell
$pkg = (Resolve-Path ../castella-lite/ytlab_castella_modules).Path
docker run --rm -d --name vrchat-castella -v "${pkg}:/model:ro" -p 127.0.0.1:19001:9001/udp -p 127.0.0.1:9010:9010/udp vrchat-ros2:nav bash -lc 'source /ws/install/setup.bash && exec ros2 launch vrchat_ros2_examples castella.launch.py front_monitor:=true model_file:=/model/urdf/castella.urdf osc_host:=host.docker.internal listen_host:=0.0.0.0'
try {
  python tools/shader_stream.py --list-spout
  $reader = Start-Process python -ArgumentList "-B tools/shader_stream.py --spout VRCSender1 --urdf `"$pkg/urdf/castella.urdf`" --publish 9010 --seconds 32" -PassThru -WindowStyle Hidden
  Start-Sleep -Seconds 3
  docker exec vrchat-castella bash -lc 'source /ws/install/setup.bash && python3 -u tools/front_trial.py'
  docker logs vrchat-castella
  $reader.WaitForExit()
} finally {
  docker stop --signal SIGINT --timeout 10 vrchat-castella
}
```

送信元名は実際の表示に合わせます。終了時に中継をCtrl+Cで停止します。[走行ツール](../tools/front_trial.py)は最大20秒、開始時のodom原点から前方約2.5 mまでです。起動時に有効な観測がなければ発進しません。走行中の受信途絶は別の試行で受信秒数を32から9に短縮して確認します。最後の観測は停止位置とは限らないため、必要なら固定解除前に読み取りを再開します。

## ホームでの結果

| 経過秒 | 指令 m/s | 監視後 m/s | odom前進 m | シェーダー前進 m | 前方の点 m |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.05 | 0.20 | 0.20 | 0.008 | 0.000 | 2.520 |
| 5.71 | 0.20 | 0.08 | 1.135 | 1.116 | 1.378 |
| 13.27 | 0.20 | 0.00 | 1.736 | 1.731 | 0.990 |
| 14.33 | 0.20 | 0.00 | 1.736 | 1.736 | 0.988 |

点群の範囲内で前から3番目の点を記録しました。Nav2のSlow・Stop両領域の作動ログと、利用者による壁または柱の手前での停止の目視確認が得られました。走行ツールは534件の監視用点群と603件のスキャンを受信しました。

別の位置では深度中央が無効で発進しませんでした。位置を変え、0.20 m/sの指令中に受信を切ると、Nav2が最後の点群から約0.290秒後に期限超過を検知しました。最後に観測した前進量は0.440 m、停止後の再観測は0.520 m、再観測44フレームの位置変化は0でした。この約8 cmの差には描画・転送遅延も含まれます。

[模擬試験](../tests/ros_front.py)は外部モデルを使わず、未受信・通常・減速・停止・深度無効・受信途絶・横移動拒否を検査します。次の課題は、機体の周囲の未知領域を区別したコストマップと、側方を観測してから迂回できる経路計画です。
