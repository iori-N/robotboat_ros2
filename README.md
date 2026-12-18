# 水草刈払いロボットボートの ROS 2 ワークスペース

MINIX 制御用PCで使用する自律航行・電力計測システム。五十嵐氏の [robotboat_ros2](https://github.com/IgarashiBME/robotboat_ros2) を基に、LG580P、ILOS による経路追従、ESP32・INA228 の電力計測を組み合わせた。

## 使用する版

| 版 | 用途 |
|---|---|
| main（正式版 v1.0.0） | 達古武湖版に引き継ぎ資料を追加。新規構築の起点 |
| [takkobu-2026](https://github.com/iori-N/robotboat_ros2/tree/45dbde8485b6d25772c6e93236de8be7fa105ef1) | 知床版から bme_common_msgs、maestro_driver、power_logger の参照のみ更新 |
| [shiretoko-2026](https://github.com/iori-N/robotboat_ros2/tree/9846b41ecfffce7b8109be13f99e7d53783d1fb3) | 整理前の知床8月の構成 |

達古武湖版は実験時のワークスペースが残っていないため、実験者の記録と GitHub 上の更新履歴から復元した。実験時の起動引数や配線までの一致は未確認。知床版では当時の資料と設定を優先する。

## 構成資料の訂正

既存のシステム構成資料には地上ローバーと Pure Pursuit の説明が残っている。実機は水上のロボットボートであり、経路追従では横偏差に積分状態と Kcte の積を加えて先読み距離から補正角を求める（ILOS）。ローバーはシミュレーションと地上局向けの機体表現に使う。Maestro の launch 設定を適用する場合は下記の起動例を使う。

## 読み進め方

- [機器と左右パドルの接続](doc/hardware.md) で出力先を照合する。
- [システム構成](doc/system-overview.md) で測位から指令までの流れを追う。
- [自動起動](doc/deployment.md) と [QGroundControl の操作](doc/operation.md) は実機運用時に参照する。

## 取得前の確認

`minix_ws.repos` は各パッケージのコミットを固定する。取得には GitHub の SSH 認証と非公開の lg580p_gnss_driver、power_logger へのアクセス権が必要。過去版は別ディレクトリに取得し、セットアップの前に `git switch --detach origin/shiretoko-2026` または `git switch --detach origin/takkobu-2026` を実行する。

## 環境

| 項目 | バージョン |
|------|-----------|
| OS | Ubuntu 24.04.4 LTS |
| ROS2 | Jazzy |
| Gazebo | Harmonic (シミュレーション使用時) |
| Python | 3 |
| 制御PC | NEO-Z150-Aero (MINIX) |

### 追加依存

- **pyproj**: `~/minix_ws/.venv` 内にインストール済み (rosdep管理外)
  - 使用パッケージ: `lg580p_gnss_driver`, `look_ahead_control`, `ublox_gnss_driver` (legacy)
- **pyserial**: `lg580p_gnss_driver`, `maestro_driver`, `ublox_gnss_driver` (legacy) で使用

## セットアップ

依存パッケージのインストール、ソース取得、venv作成、`pyproj` インストール、ビルドまでまとめて実行する場合:

```bash
git clone git@github.com:iori-N/robotboat_ros2.git ~/minix_ws
cd ~/minix_ws
tools/setup_workspace.sh
```

ビルドを後で行う場合:

```bash
tools/setup_workspace.sh --no-build
```

ソースのみ手動で取得する場合（依存関係と仮想環境は別途用意）:

```bash
git clone git@github.com:iori-N/robotboat_ros2.git ~/minix_ws
cd ~/minix_ws
mkdir -p src
vcs import --recursive src < minix_ws.repos
```

既に `vcs import` 済みで `mavlink_ros2_bridge/include/c_library_v2/` が未取得の場合:

```bash
git -C src/mavlink_ros2_bridge submodule update --init --recursive
```

パッケージ一覧と各リポジトリのURLは `minix_ws.repos` を参照。
`iori-N/` のものは自作・改造済みフォーク、それ以外は upstream (IgarashiBME等) をそのまま参照している。

## ビルド

```bash
# 1. ROS2環境のセットアップ
source /opt/ros/jazzy/setup.bash

# 2. pyproj用venvの有効化
source ~/minix_ws/.venv/bin/activate

# 3. bme_common_msgs を先にビルド (他パッケージが依存)
cd ~/minix_ws
colcon build --symlink-install --packages-select bme_common_msgs
source install/setup.bash

# 4. 残りのパッケージをビルド
colcon build --symlink-install
source install/setup.bash
```

### 単体パッケージのビルド

```bash
colcon build --symlink-install --packages-select <package_name>
```

## 起動

### 実機

各ノードは別端末で起動し、各端末で先頭の環境設定を行う。自動起動との重複に注意し、推進用電源を切った状態で左右の出力先を確認する。

```bash
source /opt/ros/jazzy/setup.bash
source ~/minix_ws/install/setup.bash

ros2 launch lg580p_gnss_driver lg580p_gnss.launch.py
# legacy (u-blox 2受信機構成): ros2 launch ublox_gnss_driver ublox_gnss.launch.py
ros2 launch ntrip_client ntrip_client.launch.py
ros2 launch mavlink_ros2_bridge mavlink_bridge.launch.py
ros2 launch look_ahead_control look_ahead_following.launch.py
ros2 launch maestro_driver maestro_driver.launch.py
ros2 launch power_logger power_logger.launch.py
```

### シミュレーション

```bash
source /opt/ros/jazzy/setup.bash
source ~/minix_ws/install/setup.bash

ros2 launch bme_simplerover_gazebo sim.launch.py
ros2 launch mavlink_ros2_bridge mavlink_bridge.launch.py
ros2 launch look_ahead_control look_ahead_following.launch.py
```

### systemd による自動起動

実機での運用では systemd を利用して全ノードをOS起動時に自動実行できる。
詳細は [doc/deployment.md](doc/deployment.md) を参照。

## 運用

QGroundControl を使用したミッション作成・自律航行の操作手順については [doc/operation.md](doc/operation.md) を参照。

## 改良と引用

パッケージを改良するときは、そのリポジトリ内で作業ブランチを作成する。変更をコミットしてリモートへ送った後、統括側の [minix_ws.repos](minix_ws.repos) で対象の version を更新する。取得できることを新規ワークスペースで確認し、関連するメッセージ型と購読側の組み合わせも検証する。

引用時は使った版の統括コミットを明記する。五十嵐氏らの原開発と本ワークスペースでの変更を区別し、元のリポジトリや文献も併記する。
