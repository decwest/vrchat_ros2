# diffbotの位置・姿勢を測る

目的は、自分のVRChatクライアントに描画された `base_link` の位置と向きを検証することです。通常の [ROS 2走行](diffbot_trials.md#2-docker-desktopでros-2から走らせる)はそのまま使えます。計測には専用のテストアバターとWindows上のPythonを使います。Gazebo、SteamVR、専用ワールド、アバターのアップロードは不要です。

| 観測経路 | 何を読むか | 何が分かるか |
| --- | --- | --- |
| [シェーダー](../unity/VRChatROS2/Runtime/PoseGrid.shader) | 機体に固定したRendererのワールド変換を画面左上に表示し、[Pythonで復号](../ros2/vrchat_ros2_plugins/vrchat_ros2_plugins/pose.py) | ローカル描画時のワールド座標、機体の高さとヨー角、開始時からの移動。原点自体が動いた場合も検出できる |
| [ContactとOSC](../unity/VRChatROS2/Editor/PoseProbe.cs) | 実験原点の受信器で、機体の中心と1 m前方の2点の相対座標を取得 | 原点に対する平面姿勢。原点と機体が一緒に動くと、その移動は分からない |

いずれも表示用指令とは別に取得します。クライアント間の位置の一致や物理衝突は保証しません。このページでは2方式を評価用CSVに記録します。シェーダーの観測をROS 2に配信する場合は [PosePublisher](pose_publisher.md) を使います。`/ground_truth/pose` の配信や既存のTFの上書きは行いません。

[実際の走行と精度比較](pose_results.md)に、停止姿勢、実験者が移動したときの変化、欠測、回転補間の影響をまとめています。

## 準備

1. [アバター作成手順](diffbot_trials.md#1-windowsでテスト用アバターを作る)の手順2で、元のアバターから **Tools → VRChat ROS 2 → Create pose test avatar from URDF** を実行します。SDK 3.10.6以降では[送信点の相対位置](https://creators.vrchat.com/releases/release-3-10-6/)を使うContactを追加します。3.10.3はシェーダーだけの構成です。
2. **Build & Test** で作った `(ROS 2 Pose)` をWindows版VRChatの **アバター → その他 → SDK Test Avatars** から適用し、OSCを有効にします。デスクトップモードで等倍のアバターを使い、平坦で進路が空いた場所に立ちます。試験中はワールド、アバター、スケールを変更しません。
3. VRChatのウィンドウの左上が隠れないようにします。[計測ツール](../tools/pose_trial.py)はクライアント領域の左端と上端から各8 pxの位置にある128 × 32 pxだけを読み、画像は保存しません。画面の拡大縮小、ワールドのポストエフェクト、描画省略などで読めない場合があります。
4. WindowsのPowerShellでリポジトリ直下から次を実行します。仮想環境を使う場合は先に有効化してください。

```powershell
python -m pip install mss==10.1.0
```

## OSC単体で両方式を比較する

ROS 2ブリッジや他のOSC送受信ツールを停止します。送信は `127.0.0.1:9000`、受信は `127.0.0.1:9001` です。ファイル名は試験ごとに変えてください。

```powershell
python tools/pose_trial.py --drive --csv pose.csv
python tools/pose_report.py pose.csv
```

約21秒間の試験です。Contactの各軸の変化を促すため、最初に小さく動かして戻します。原点で0.5秒静止してから基準を取り、1 m前進、左90°旋回、さらに0.6 m前進、0.6 m後退します。各区間の終了後に静止し、最後に原点固定を解除します。指令の値は各時点の目標です。このモードでは車輪やコントローラーを経由しません。

[集計ツール](../tools/pose_report.py)は停止開始から0.5秒以降の位置・角度の中央値と指令との差の最大値を出します。行数が0なら評価を保留します。Contactには変化がなかった軸の保持値も含むので、各軸が更新された回数と経過時間を併せて調べます。

複数回の集計には `python tools/pose_report.py run1.csv run2.csv run3.csv` のように、同じ条件のCSVを並べます。`stops` は停止後の差、`moving` は走行中の同一行の差、`prevCmd` は走行中の観測と直前の行の目標との差です。試行ごとに基準を分け、水平距離と角度差の絶対値について95パーセンタイルと最大値を表示します。

### 任意の追加試験

`--checkpoints` はロボットを中間角度と±5 mの四隅に瞬時に置き、各点で1.5秒静止させます。経路の障害物は無視するため、単独で検証できるワールドで試してください。`--compensate-yaw` はこのアバターの45°刻みのFX用の補正で、`--drive` にも指定できます。`cmd_yaw` は目標角、`sent_yaw` は正規化してOSCに渡す前の送信角です。

```powershell
python tools/pose_trial.py --checkpoints --csv points.csv
python tools/pose_trial.py --checkpoints --compensate-yaw --csv corrected.csv
python tools/pose_report.py points.csv
python tools/pose_report.py corrected.csv
```

## ROS 2から走行し、描画結果を独立に記録する

1. [Dockerの起動手順](diffbot_trials.md#2-docker-desktopでros-2から走らせる)で新しい `vrchat-diffbot` を起動します。原点に停止した状態で、画面左上の白黒マーカーを確認します。ブリッジがOSCの両ポートを使います。
2. Windows側で次の読み取りを開始します。`--observe` はOSCに触れず、最初に読めた姿勢を基準にします。

```powershell
python tools/pose_trial.py --observe 45 --csv rendered.csv
```

3. 数秒待って別の端末から次を実行します。計測中も左上を空けておきます。

```powershell
docker exec vrchat-diffbot bash -lc 'source /ws/install/setup.bash && python3 -u tools/drive_trial.py --round-trip --csv /tmp/trial.csv'
docker cp vrchat-diffbot:/tmp/trial.csv ./trial.csv
```

4. 停止区間の `relative_*` と走行試験のオドメトリを比較します。`trial.csv` はスキャンごとの記録で、静止後に行が増えない場合があります。コントローラーが停止したときの端末出力も保存します。
5. 別の試行ではロボットを停止させたまま、実験者だけ横に歩き、視線を変えます。異なる時刻の有効な観測が継続し、`world_*` が一定かを調べます。再固定時はファイルを分けます。

## データの読み方

- 長さはm、角度はradです。Unityの右・上・前を、ROSの前・左・上へ `(z, -x, y)` と変換します。ヨー角はUnityの前方ベクトルから `atan2(-fx, fz)` で求めます。水平面上の動きだけを対象にします。
- `world_*` はシェーダーが取得したワールド基準、`height_m` は機体中心の高さ、`relative_*` は基準姿勢からの移動です。`--drive` では `origin` 区間の最初の有効値を基準にします。基準を失った試行では相対姿勢を空欄にします。
- マーカーは4 px角のセルを32列8行に並べ、上から識別子 `VPR1`、[VRChatのネットワーク時刻](https://creators.vrchat.com/worlds/udon/vrc-graphics/vrchat-shader-globals/)、Unityの位置3成分と前方2成分のfloat32、検査値を格納します。各行の左端は最上位ビットです。FXで `IsLocal` と `VRCROS_Lock` が両方有効なときに表示し、鏡・撮影カメラ用の描画を除外します。
- `grid` は新しい有効な時刻を `ok`、直近と同じ時刻を `repeat` とします。最小化などで座標を取得できない場合は `unavailable`、四隅のいずれかが別ウィンドウに隠れていれば `obscured`、マーカーを復号できない場合は `invalid` です。初期試験ではこの3種を `missing` にまとめていました。`ok` 以外ではシェーダー観測欄を空にします。目標は毎秒30回で、行数は描画フレーム数と一致しません。
- `elapsed_s` はWindows側の単調時計による経過秒、`read_unix_ns` は読み取り直後のシステム時刻です。`network_ms` は周回する32 bitの値で、ROS時刻との直接の差から通信遅延を求めることはできません。
- `contact_*` は原点に対する姿勢です。[Contact](https://creators.vrchat.com/common-components/contacts/)の送信点は位置制約で原点からの距離を1/8に縮め、自己接触だけを許可します。受信値 `Body_SenderLocalPosition{X,Z}` と `Nose_SenderLocalPosition{X,Z}` を8倍し、2点間距離が1 mから±5 cm以内のときに向きを計算します。この判定だけでは4軸の同時性は保証できません。
- [OSCは値の変化に応じて届きます](https://docs.vrchat.com/docs/osc-avatar-parameters)。`age_*_s` は軸ごとの最終受信からの経過秒です。変化のない座標は保持され、受信が止まっても古い値が残るため、更新を確認できない区間は静止の根拠に使いません。アバター変更の通知を受けたら単体試験を中断します。

## Unityで再試験する

計測用の複製を1体だけ含むシーンを `Assets/PoseLab.unity` として保存し、元のアバターは無効にします。作業用プロジェクトに [PoseGridCheck.cs](../tests/unity/PoseGridCheck.cs) を `Assets/Editor/` にコピーし、Unityを閉じます。以下はリポジトリ直下での例です。描画にはGPUを使うので `-nographics` は付けません。

```powershell
$project = 'C:\path\to\test-project'
$env:VRCROS_GPU_LOG = Join-Path $env:TEMP 'vrchat-ros2-grid.log'
& 'C:\Program Files\Unity\Hub\Editor\2022.3.22f1\Editor\Unity.exe' -batchmode -quit -projectPath $project -logFile $env:VRCROS_GPU_LOG -executeMethod PoseGridCheck.Run -poseScene Assets/PoseLab.unity | Out-Null
python -m unittest discover -s tests
Remove-Item Env:VRCROS_GPU_LOG
```

[テスト](../tests/test_pose.py)はログの256ビットを再構成し、通常の復号器に通します。環境変数を指定しないCIではUnityログの試験だけをスキップします。

## 2026-12-13の検証範囲

Unity 2022.3.22f1、Avatars SDK 3.10.7、Direct3D 11、GeForce RTX 4060 Laptop GPUで検証しました。

- 640 × 360のRenderTextureで既知の5姿勢を測定し、水平位置差の最大は約0.000000043 m、ヨー角差は約0.0000069°でした。座標の符号化と復号の試験です。
- 生成したFXの停止姿勢6件でも、カメラ移動中の静止、1 m前進、左90°旋回、0.6 m往復を復号しました。ローカル判定と原点固定の組み合わせでマーカーの表示・非表示も確認しました。
- 19本のRayとContactの両方を含むローカルアバターを **Build & Test** で作成しました。SDK 3.10.3の従来のテストアバターでも移動・旋回・原点固定を再確認しました。

Windows版VRChatでの[走行結果と2方式の比較](pose_results.md)は、Unityでの試験と分けて記録しています。

[センサー検証](sensors.md) · [ロードマップ](roadmap.md) · [README](../README.md)
