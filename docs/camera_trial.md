# 機体視点のRGB・RGB-Dを測る

Windows版VRChatのローカルテストで、diffbotに固定した **80 × 60 pxのRGBと深度をROS 2まで配信** できました。機体を動かすと画像と深度が変わり、機体を止めて実験者が歩いた試験では一部の画像が欠落しました。画面左上を使う実験用の方式です。専用ワールド、Gazebo、SteamVR、Spoutは使用していません。

通常の視界を空ける場合は、後から追加した[Spout版の手順](spout.md)を使います。

## VRChatでの走行結果

2026-12-13、Windowsデスクトップ版VRChat 2026.4.2p3（build 1956）、ホームの単独インスタンス、Unity 2022.3.22f1、Avatars SDK 3.10.7、WSL 2・Docker DesktopのROS 2 Lyricalで試験しました。アバターは作業用コピーから **Build & Test** で生成し、ヨー角補正を有効にしました。

[往復走行](../tools/drive_trial.py)を含む25秒間に、Windowsで742組を復号しました。Docker内の購読側では、姿勢、色画像、深度画像、両方の `CameraInfo` の5トピックで同一のROS時刻を持つ組が742組ありました。平均29.68組/秒は画面から読み出して配信できた頻度です。Unityのカメラが毎回描画したか、2台が同時に露光したかは分かりません。

| 停止点 | 描画位置 (x, y) [m] | 描画ヨー角 | 中央深度 [m] | RGB平均値 [0–255] |
| --- | ---: | ---: | ---: | ---: |
| 開始 | (0, 0) | 0° | 4.999 | 16.90 |
| 前進後 | (0.9974, 0) | 0° | 4.010 | 21.24 |
| 左旋回後 | (0.9974, 0) | 89.7469° | 3.893 | 21.38 |
| 再前進後 | (1.0000, 0.5974) | 89.7469° | 3.292 | 22.04 |
| 後退後 | (0.9974, 0.0024) | 89.7469° | 3.890 | 21.39 |

各区間の終了をWindows側で受け取る直前の0.25秒（7〜8件）で中央値を求めました。姿勢は動き始める前を原点に変換し、中央深度は各画像の中央2 × 2画素の有限値の中央値、RGB平均は全画素・全チャンネルの平均です。左旋回後のオドメトリは89.7469°でした。目標の90°との差には、走行試験の停止許容差0.3°が含まれます。

- 旋回後にオドメトリのyが0.597 m増えたとき、中央深度は0.601 m縮みました。後退後は旋回直後との差が3 mmでした。画像間のRGB絶対差の平均値は、開始前の中央値0.44に対して、旋回区間の中央値4.14でした。
- 深度の符号検査には全742組で全画素が通り、有限の深度が得られたのは各画像4,402〜4,800画素でした。中央深度は734組で有限値でした。左旋回中の8組は中央4画素すべてが無効で、画像の欠落とは区別します。
- 同時に `/scan` を567件受信し、試行全体で19方向の更新がありました。旋回後の往路で正面Rayの最初と最後の有限値は3.698 mと3.108 m、復路の最後は3.703 mでした。Rayはコライダーを測り、深度は描画面を測ります。更新時刻と中心の方向にも差があるため、約0.19 mの差を一定のオフセットとして補正しません。

### 実験者だけが歩く試験

機体を後退後の位置で固定し、実験者が左右に移動して視線を変更しました。操作の報告に加え、OSCQueryの `VelocityMagnitude` と `AngularY` の変化を確認しました。走行試験とは別に約15 Hzで44.7秒間読み取り、最初の有効な画像をメモリ上で比較に使いました。VRChatの画像は保存していません。

- 672回すべてで新しい姿勢を読めました。うち623回で色と深度を復号でき、中央深度はすべて3.890 mでした。有限画素は毎回同じ4,563画素です。初回との画素ごとの深度絶対差の95パーセンタイルは各回0 m、RGB絶対差の全画素・全チャンネル平均は中央値0.50、最大2.07でした。
- 約27.3秒から30.4秒まで連続49回（全体の7.3%）は深度の検査に通りませんでした。この区間内のOSCQueryの28件では移動・旋回の値はともに0でした。原因は未特定で、欠測中の視野や描画更新は判定できません。
- 各読み取りに最も時刻が近いOSCQueryの記録を対応付けました。移動または旋回の絶対値が0.01を超えた131回（時刻差は最大63 ms）では全回で画像を復号でき、機体の視野はほぼ維持されました。
- 次は画面への重なり、ポストエフェクト、描画省略を切り分け、カメラごとの描画時刻、GPU負荷、別ワールドでの欠測率を測ります。長時間の連続動作、PCVR、複数参加者は未検証です。

## 再現手順

1. [アバター作成手順](diffbot_trials.md#1-windowsでテスト用アバターを作る)の手順2で、ロボットを付ける前のアバターから **Tools → VRChat ROS 2 → Create camera test avatar from URDF** を実行します。[diffbot.urdf](../samples/diffbot.urdf)を指定し、複製を **Build & Test** でビルドします。VRChatで `(ROS 2 Camera)` を装着し、OSCを有効にします。
2. [PosePublisherの起動手順](pose_publisher.md#windows-と-wsl-2docker-で試す)の手順2まで実行します。原点が固定されると画面左上に姿勢マーカー、その下にRGB・深度のプレビューと白黒の符号が出ます。左上の幅488 px、高さ400 pxを空けます。
3. WindowsのPowerShellで次を実行します。CSVは新規ファイルを指定します。時間制限を外す場合は `--seconds 60` を省略し、Ctrl+Cで終了します。

```powershell
python -m pip install mss==10.1.0 numpy
python tools/shader_stream.py --camera --publish 9010 --seconds 60 --csv camera.csv
```

4. 別の端末で次を実行します。走行は原点で停止した状態から始めます。障害物による強制停止はありません。

```powershell
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && ros2 topic echo /vrchat/camera/color/camera_info --once --qos-reliability best_effort'
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && python3 -u tools/drive_trial.py --round-trip --csv /tmp/scan.csv'
docker cp vrchat-view:/tmp/scan.csv ./scan.csv
```

5. 読み取りの終了後、`docker stop --signal SIGINT vrchat-view` で停止します。画面が隠れると計測が途切れるため、VRChatを最小化しないでください。

走行中のROS側の受信数も調べるには、手順4の走行開始前に別の端末で[受信確認ツール](../tools/camera_topics.py)を起動します。5トピックで共通する時刻の数と中央深度の範囲を確認できます。購読開始時の接続待ちや計測終了時刻のずれによって、Windows側の件数と差が出る場合があります。

```powershell
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && python3 tools/camera_topics.py --seconds 25'
```

[読み取りツール](../tools/shader_stream.py)のCSVには数値と状態のみを記録します。`--publish` を省くと観測データを送信しません。指定時には色画像もROS 2に届くので、単独インスタンスで試し、画面に別アプリや通知を重ねないでください。可視性の検査は領域内の一部の点で行います。色画像の重なりや反射像を完全には検出できません。

| CSVの状態 | 動作 |
| --- | --- |
| `ok` | 新しい姿勢と画像ペアを取得。`center_m` は中央深度、`valid_depth` は有限画素数、`rgb_change` は前回画像との平均絶対差 |
| `pose_only` | 符号の検査を通った割合 `intact_fraction` が95%未満。姿勢だけを送信。直前の画像を再送しない |
| `old_tick` | 描画時刻が重複または逆順。送信を休止 |
| `invalid`、`obscured`、`unavailable` | 姿勢マーカー破損、別ウィンドウによる遮蔽、最小化など。送信を休止 |

## 画像の仕様

[生成処理](../unity/VRChatROS2/Editor/CameraProbe.cs)は `laser_link` に同じ向きの[ローカルCamera](https://creators.vrchat.com/avatars/whitelisted-avatar-components/whitelisted-avatar-components/#cameras-on-avatars)を2台重ね、色と[深度](https://docs.unity3d.com/2022.3/Documentation/ScriptReference/RenderTextureFormat.Depth.html)を別々の[RenderTexture](https://docs.unity3d.com/2022.3/Documentation/ScriptReference/Camera-targetTexture.html)に描画します。ローカルで原点固定中だけ有効です。プレイヤー、ミラー、UIなどの[レイヤー](https://creators.vrchat.com/worlds/layers/)を除外しています。透明物体、独自シェーダー、鏡やワールド固有の描画は個別に確認が必要です。

| ROS 2の出力 | 内容 |
| --- | --- |
| `/vrchat/camera/color/image_raw` | `sensor_msgs/msg/Image`、80 × 60、`rgb8`。表示経由の色値 |
| `/vrchat/camera/depth/image_raw` | `sensor_msgs/msg/Image`、80 × 60、[REP-118](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst)の `32FC1`、光軸方向のZ [m]、無効値はNaN |
| `/vrchat/camera/{color,depth}/camera_info` | `sensor_msgs/msg/CameraInfo`、垂直画角60°、fx = fy ≈ 51.9615 px、cx = 39.5、cy = 29.5、歪みなし |

すべてSensor Data QoSで、フレームは `vrchat_camera_optical_frame`（右・下・前が正のx・y・z）です。サンプルの取付位置は `base_link` 基準で (0.12, 0, 0.09) m、`laser_link` から見た光学フレームの回転はクォータニオン (x,y,z,w) = (−0.5, 0.5, −0.5, 0.5) です。光学フレームのTFは[RViz2用の起動例](points.md)で追加します。時刻は[PosePublisher](pose_publisher.md)と同一のROS受信処理時刻です。

[シェーダー](../unity/VRChatROS2/Runtime/CameraGrid.shader)は画面の左上から (8, 160) pxの位置に480 × 240 pxのパネルを描きます。左は2倍表示の色とグレースケール深度、右は1画素につき4 × 4個の白黒ビットです。near = 0.05 m、far = 8 mを使って透視投影の深度をメートルに変換し、2 mm刻みの12 bit値と4 bitの検査値を格納します。未ヒットは0です。[復号処理](../tools/camera_grid.py)は検査に失敗した画素と未ヒットを無効化します。検査値は複数ビットの破損を見逃す場合があります。

## Unityでの距離と位置合わせの検証

VRChatでの走行とは別に、Unity 2022.3.22f1のD3D11で既知の平面を描画しました。

- 正面の平面を0.5、1、1.235、2、4、7.5 mに置いたとき、全画素を通して最大差は1 mmでした。平面を除くと全画素が無効になりました。これは既知の平面での量子化を含む結果で、VRChat内の絶対精度は未評価です。
- 2 m先の壁の手前に置いた1 mの赤い目印は、RGBの赤い領域と深度1 mの領域が221画素すべてで一致しました。観察者の位置と向きだけを変えたとき、両画像は全画素一致しました。機体を左に10°回すと目印は右へ動き、初期姿勢から0.6 m前進すると中央の壁は1.4 mになりました。

再試験には、生成したカメラ版を1体だけ含む検証用シーンを用意し、他の描画物を無効にして保存します。[CameraGridCheck.cs](../tests/unity/CameraGridCheck.cs)を作業用プロジェクトの `Assets/Editor` にコピーし、Unityを閉じて次の例のパスを置き換えます。GPUを使用するため `-nographics` は付けません。出力先は新しいディレクトリを指定します。

```powershell
& $unity -batchmode -quit -projectPath $project -executeMethod CameraGridCheck.Run -cameraScene Assets/CameraLab.unity -cameraOutput $output -logFile $log | Out-Null
python tests/check_camera_render.py $output
```

[センサー](sensors.md) · [PosePublisher](pose_publisher.md) · [README](../README.md)
