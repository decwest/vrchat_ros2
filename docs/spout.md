# 通常視点にパネルを出さずにRGB-Dを取得する

Windowsのデスクトップ版VRChatで **Spout Streamをオン、Lens VisibilityをOff** にすると、カメラの操作画面を閉じたまま機体の姿勢・RGB・深度をROS 2に送れます。従来の[画面読み取り版](camera_trial.md)と同じトピック・画素形式・解像度（80 × 60）を使います。

160 × 120版は別メニューと読み取り引数を使います。[点群と高解像度版の手順](points.md)も参照してください。

## 試す手順

1. [アバター作成手順](diffbot_trials.md#1-windowsでテスト用アバターを作る)の手順2で **Tools → VRChat ROS 2 → Create Spout test avatar from URDF** を選びます。元のアバターから作り、Build & Testで生成した `(ROS 2 Spout)` に着替えます。OSCを有効にします。
2. [PosePublisherの手順2](pose_publisher.md#windows-と-wsl-2docker-で試す)まで実行し、機体を固定します。既存の画面読み取りプロセスは停止しておきます。
3. VRChatの **カメラ → ストリームカメラ** で自分のアバターを描画対象に含め、**Spout Stream** をオンにします。プレビュー左上に姿勢マーカーと画像パネルが現れることを確認します。中央の青い輪が気になる場合は **Lens Visibility → Off** を選びます。[カメラの説明](https://wiki.vrchat.com/wiki/Camera)では小さい光だけが残ります。カメラとメニューを閉じます。
4. Windows上のPythonで次を実行します。検証環境はPython 3.12 x64です。

```powershell
python -m pip install SpoutGL==0.1.2 numpy
python tools/shader_stream.py --list-spout
python tools/shader_stream.py --spout VRCSender1 --publish 9010 --csv spout.csv
```

`VRCSender1` は今回の送信元名です。実際の一覧からVRChatに対応するものを指定してください。既存のCSVは上書きしません。`--publish` を省くとWindows内で復号と集計だけを行います。Spout入力時にデスクトップ画面をキャプチャする処理は起動しません。

5. 別の端末で受信を確認します。静止時も姿勢と画像のメッセージが更新されます。走行を試すには、起動直後の原点から[往復走行の手順](camera_trial.md#再現手順)を使います。

```powershell
docker exec vrchat-view bash -lc 'source /ws/install/setup.bash && python3 tools/camera_topics.py --seconds 10'
```

6. 走行終了後に読み取りをCtrl+Cで止め、`docker stop --signal SIGINT vrchat-view` を実行します。**VRChat側のSpout Streamもオフにします。** カメラを閉じても送信は続きます。Lens Visibilityは自分の見え方の設定です。

## 仕組みと制限

[機体に固定したCamera](../unity/VRChatROS2/Editor/CameraProbe.cs)が色と深度を描画します。[姿勢](../unity/VRChatROS2/Runtime/PoseGrid.shader)と[RGB-D](../unity/VRChatROS2/Runtime/CameraGrid.shader)のシェーダーは、Spout版に限り [`_VRChatCameraMode`](https://creators.vrchat.com/worlds/udon/vrc-graphics/vrchat-shader-globals/) が1または2の手持ちカメラにだけパネルを描きます。[VRChatのSpout出力](https://docs.vrchat.com/docs/vrchat-202533)を[Windowsの受信処理](../tools/spout_reader.py)で読みます。通常視点、ミラー、モード3のスクリーンショットでは非表示です。

- 手持ちカメラにはSpout専用の識別子を使っていません。プレビューや手持ちカメラを使う撮影にもパネルが映り得ます。通常の撮影には原点固定を解除してください。
- Spoutはカメラ全体を同じPC上の受信アプリに渡します。背景や他の参加者が映り得るため、単独インスタンスで検証してください。このツールは検査後の姿勢と機体画像だけをROS側に送り、CSVには数値と状態だけを保存します。
- `no_sender` は指定名が見つからない状態です。ストリームをオフ→オンにして一覧を再確認します。`resizing` は受信バッファ再設定中です。`too_small` の場合は出力を488 × 400 px以上にします。`invalid` が続けば原点固定、カメラの自分のアバター表示、フィルターや露出を確認します。上下が反転する環境では `--invert` を試せます。
- 画面読み取りへの自動切り替えはありません。受信停止や重複時には直前の画像を再送しません。ROS時刻は受信処理時刻で、描画時刻や露光の同期は保証しません。

## 2026-12-14の結果

Windows版VRChatのホーム、Unity 2022.3.22f1、SDK 3.10.7、Docker DesktopのROS 2 Lyricalで検証しました。初回は送信元が列挙されず、Spout Streamを入れ直して `VRCSender1` を確認しました。画像は保存せず、数値と実験者の目視で評価しました。

| 条件 | Windowsで復号 | ROSで時刻が一致した5トピックの組 | 中央深度 |
| --- | ---: | ---: | --- |
| 前進・左旋回・再前進・後退、25秒 | 729 | 729 | 旋回後1.886 m → 再前進後0.919 m → 後退後1.884 m |
| カメラを閉じて短距離を往復、15秒 | 373 | 372 | 1.884〜2.036 m |
| レンズ表示Off・静止、10秒 | 275 | 274 | 1.886 m |

通常視点からパネルが消え、さらにレンズ表示Offで中央の青い輪が目立たなくなったことを実験者が確認しました。カメラを閉じた試験の冒頭は57回送信元が見つかりませんでした。後半2試験で各1組の差がありました。受信ノードは同じ処理周期内の最新値を採用するため、件数差だけでは原因を特定できません。

25秒間で毎秒平均29.16組を受信しました。深度の符号検査は有効な729組で全画素が通り、中央4画素に有限値があったのは422組でした。再前進後の正面Rayは1.290 mで、中央深度と約0.37 mの差がありました。コライダーと描画面の違いを含めて要調査です。PCVRと他ワールドでの連続動作は未検証です。

Unityでは[検証シーン](camera_trial.md#unityでの距離と位置合わせの検証)で従来版とSpout版の両方について、カメラモード0〜3の表示切替と既知の平面での最大差1 mmを確認しました。さらに以下の試験でUnityの検証パネルを別プロセスからSpoutで送り、姿勢の復号と全画素のBGRバイトの一致を確認できます。

```powershell
python tests/spout_loopback.py $output
```

[カメラの仕様](camera_trial.md) · [PosePublisher](pose_publisher.md) · [README](../README.md)
