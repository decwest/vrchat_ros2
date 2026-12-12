# 関連事例と技術選択

2026-12-13時点で公開コードと文献を調べ、今回の設計に使える点と検証課題を整理しました。各プロジェクトの動作や性能は手元の環境では未検証です。

## ロボットの位置をどう取り出すか

### [vrc-position-hud](https://github.com/njm2360/vrc-position-hud/blob/137967b3088d9178add7e3935c88bca258b3dc86/README.md)

[シェーダー](https://github.com/njm2360/vrc-position-hud/blob/137967b3088d9178add7e3935c88bca258b3dc86/Assets/njm2360/PositionHUD/Shaders/PositionHUD.shader#L124-L155)がカメラの位置、前方・上方向、時刻、チェックサムを画素に符号化し、[Python側](https://github.com/njm2360/vrc-position-hud/blob/137967b3088d9178add7e3935c88bca258b3dc86/decoder/src/posehud/decode.py)で検査・復号します。

ここでの計測対象は描画中のカメラです。機体の観測に応用する場合は、機体と一緒に動くオブジェクトの[モデル行列](https://docs.unity3d.com/2022.3/Documentation/Manual/SL-UnityShaderVariables.html)を使い、描画条件を変えても同じ座標を取得できるかを試します。

### [VRChatAvatarContactTrackerPositionExporter](https://github.com/Miniontoby/VRChatAvatarContactTrackerPositionExporter/blob/e5bb1a7d6921d72c4ea38b49b9d4ac9430111df4/README.md)

[計測用Prefab](https://github.com/Miniontoby/VRChatAvatarContactTrackerPositionExporter/blob/e5bb1a7d6921d72c4ea38b49b9d4ac9430111df4/Packages/io.github.miniontoby.vrchatavatarcontacttrackerpositionexporter/Runtime/Track%20Position.prefab)がワールド基準のConstraintと3軸に向けたBox形状のContactを利用します。[受信例](https://github.com/Miniontoby/VRChatAvatarContactTrackerPositionExporter/blob/e5bb1a7d6921d72c4ea38b49b9d4ac9430111df4/Packages/io.github.miniontoby.vrchatavatarcontacttrackerpositionexporter/Runtime/OSC/contact_position_osc.py)はOSCの3値を位置に換算します。

原点を固定する工夫と座標の換算方法が参考になります。1点から取り出せるのは位置です。機体の向きには別の計測点などが必要で、各軸の更新時刻にも注意が必要です。

## 人間の視点と機体の視点

| 先行実装 | 確認した内容 | 今回の設計への示唆 |
| --- | --- | --- |
| [Cyzzz19/vrchat_robot](https://github.com/Cyzzz19/vrchat_robot/blob/84310818379cd1a13958bcd79052abe3ecdaac45/README.md) | [仮想HMDドライバー](https://github.com/Cyzzz19/vr_stream_driver/blob/62ad9fa654cd1e769b0b911d5480e06455c9f7d2/src/hmd_device_driver.cpp#L725-L861)が左右の映像を取得し、[ROS 2ブリッジ](https://github.com/Cyzzz19/vrchat_robot/blob/84310818379cd1a13958bcd79052abe3ecdaac45/src/vr_bridge/vr_bridge/stream_bridge.py#L176-L244)が左右の画像と `CameraInfo` を配信する。 | [RTAB-Mapの設定](https://github.com/Cyzzz19/vrchat_robot/blob/84310818379cd1a13958bcd79052abe3ecdaac45/src/vr_bridge/launch/slam.launch.py#L155-L164)はステレオ入力。HMD視点の画像と機体固定のRGB-D、[仮想HMDへの指令姿勢](https://github.com/Cyzzz19/vrchat_robot/blob/84310818379cd1a13958bcd79052abe3ecdaac45/src/vr_bridge/vr_bridge/stream_bridge.py#L73-L77)とワールド内の機体姿勢を区別する。 |
| [PointCloudVideoAvatar](https://github.com/Spiritmarsrover/PointCloudVideoAvatar/blob/d9a51670539f99f29689f122323033a56a872406/README.md) | アバターに搭載したカメラから色と深度を得て、[映像の上下に格納する](https://github.com/Spiritmarsrover/PointCloudVideoAvatar/blob/d9a51670539f99f29689f122323033a56a872406/PointCloudVideoAvatar/Shader/SplitRT.shader#L848-L868)。記録が目的。 | デスクトップで機体固定視点を取得する候補。復号後の単位、深度誤差、同期、ROS 2での連続配信を別途確かめる。 |
| [ShaderMotion](https://github.com/CuteWaterBeary/ShaderMotion/blob/9d53d6e8588501764674e031ef196e22b6f332ef/README.md) | 姿勢などの情報を映像に埋め込んで伝送する。 | 画素配置と符号化の参考。映像に対する拡大縮小や色変換で復号値が変わらないかを見る。 |

HMD（ヘッドマウントディスプレイ）の映像からは、実験者の視野に何が入っていたかを調べられます。初期開発では、実験者がロボットを横から眺めてもロボットの正面が映り続ける構成を優先します。[具体的な比較手順](sensors.md)を参照してください。

## 既存ワールドでの操作と通常のUnityでの検証

- [robotics-mcpのVRChatガイド](https://github.com/sandraschi/robotics-mcp/blob/4a7680fedd446d3e44ce6d9c267ee44fb430807d/docs/guides/VRChat_INTEGRATION.md)にはワールド内でのロボット生成例があります。[VRChat向け処理](https://github.com/sandraschi/robotics-mcp/blob/4a7680fedd446d3e44ce6d9c267ee44fb430807d/src/robotics_mcp/tools/robot_virtual.py#L797-L815)と[OSCアドレス定義](https://github.com/sandraschi/robotics-mcp/blob/4a7680fedd446d3e44ce6d9c267ee44fb430807d/src/robotics_mcp/osc_bridge.py#L24-L32)で確認できるのは、準備済みのアバターパラメーターへの送信です。任意の既存ワールドに `/world/spawn/scout` の受信機能があるとは仮定しません。
- [VRChatBotROS](https://github.com/Geson-anko/VRChatBotROS/blob/78ea8284399bba54fd676b51183ea18c861ba5b6/README.md)はROS 2で音声や対話を扱う例です。[「ノア」の研究](https://www.jstage.jst.go.jp/article/vconf/2025/0/2025_78/_article/-char/ja)は対話相手に向かって移動するアバターを扱っています。人間とのインタラクションを設計するときの参考になります。
- [UnitySensors](https://github.com/Field-Robotics-Japan/UnitySensors)と[ROS-TCP-Connector](https://github.com/Unity-Technologies/ROS-TCP-Connector)は、通常のUnityで既知のシーンとROS 2を接続する候補です。VRChatの[アバターで利用できるコンポーネント](https://creators.vrchat.com/avatars/whitelisted-avatar-components/whitelisted-avatar-components/)には制約があるため、通常のUnityでの結果とVRChat内の結果は分けて記録します。

## 外部へのフィードバック

計測上の制約を報告する場合は、機体固有のデータを含まない最小例を用意し、SDK・クライアントの版、期待値、観測値、再現手順を添えます。[Raycast追加要望の実例](https://feedback.vrchat.com/avatar-30/p/add-raycast-component-to-avatars-sdk)、[VRChatの公式フィードバック窓口](https://feedback.vrchat.com/)、[ドキュメントへの貢献手順](https://creators.vrchat.com/contribute/)が参考になります。

[全体設計](architecture.md) · [開発計画](roadmap.md) · [README](../README.md)
