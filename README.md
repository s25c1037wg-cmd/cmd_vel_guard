# cmd_vel_guard

![test](https://github.com/s25c1037wg-cmd/cmd_vel_guard/actions/workflows/test.yml/badge.svg)

`cmd_vel_guard` は、移動ロボット向けの速度指令（`geometry_msgs/msg/Twist`）を安全にフィルタリングする ROS 2 パッケージです。
上位の制御ノードやテレオペレーションノードとロボットのモータードライバの間に挟むことで、過大速度の抑制、急加減速の防止、通信途絶時の自動停止、非常停止サービスを提供します。

## 特徴

- 並進速度（`linear.x`）、横方向速度（`linear.y`）、角速度（`angular.z`）の上限クランプ（対向二輪はデフォルトで横方向 `0.0`、オムニ・メカナムにも対応）
- 加減速レート制限による滑らかな速度変化
- `NaN` や無限大（`inf`）を含む異常値の安全なゼロ化と警告ログ出力
- 一定時間コマンドが途絶えた場合のウォッチドッグ自動停止
- サービス呼び出しによる即時非常停止（`/estop`）と状態リセット（`/reset_guard`）
- 非常停止状態を他ノードから参照しやすい真偽値トピック（`/estop_active`）で配信
- 状態変化や安全アラートをログ出力する監視ノード（`status_monitor`）を同梱
- すべての安全パラメータを ROS 2 パラメータ、YAML ファイル、または `launch` 引数で変更可能

## 動作確認環境

- Ubuntu 24.04
- ROS 2 Jazzy
- ROS 2 標準パッケージ以外の外部ライブラリ不要

## ノードと通信仕様

### 1. ノード: `guard_node`

生の速度指令を購読し、安全制限を適用した速度指令と現在の安全状態を一定周期で配信します。

#### サブスクライブするトピック

| トピック名 | メッセージ型 | 説明 |
|---|---|---|
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | 安全制限を適用する前の速度指令 |

#### パブリッシュするトピック

| トピック名 | メッセージ型 | 説明 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 安全制限を適用した後の速度指令 |
| `/guard_status` | `std_msgs/msg/String` | ガード状態（`IDLE`, `PASS`, `LIMITED`, `TIMEOUT`, `ESTOP`） |
| `/estop_active` | `std_msgs/msg/Bool` | 非常停止中なら `true`、通常状態なら `false` |

#### 提供するサービス

| サービス名 | サービス型 | 説明 |
|---|---|---|
| `/estop` | `std_srvs/srv/SetBool` | `data: true` で非常停止を有効化、`data: false` で解除 |
| `/reset_guard` | `std_srvs/srv/Trigger` | タイムアウト状態などを `IDLE` にリセット（非常停止中は拒否） |

#### パラメータ

| パラメータ名 | 型 | デフォルト値 | 説明 |
|---|---|---|---|
| `publish_rate` | `double` | `20.0` | `/cmd_vel` などの配信周期 [Hz] |
| `max_linear_vel` | `double` | `0.5` | 最大並進速度 [m/s] |
| `max_lateral_vel` | `double` | `0.0` | 最大横方向速度 [m/s]（オムニ・メカナム時に設定） |
| `max_angular_vel` | `double` | `1.5` | 最大角速度 [rad/s] |
| `max_linear_accel` | `double` | `1.0` | 最大並進加速度 [m/s^2] |
| `max_lateral_accel` | `double` | `1.0` | 最大横方向加速度 [m/s^2] |
| `max_angular_accel` | `double` | `3.0` | 最大角加速度 [rad/s^2] |
| `watchdog_timeout` | `double` | `0.5` | 入力途絶とみなすタイムアウト時間 [s] |

### 2. ノード: `status_monitor`

`/guard_status` と `/estop_active` を購読し、状態遷移や `ESTOP` / `TIMEOUT` の安全アラートをログ出力する監視ノードです。

#### サブスクライブするトピック

| トピック名 | メッセージ型 | 説明 |
|---|---|---|
| `/guard_status` | `std_msgs/msg/String` | ガード状態の遷移を監視 |
| `/estop_active` | `std_msgs/msg/Bool` | 非常停止状態の遷移を監視 |

## 使い方

### 1. ノードの起動

`ros2 run` でデフォルト設定のまま起動する場合:

```bash
$ ros2 run cmd_vel_guard guard_node
```

パラメータファイル（`config/default_params.yaml`）を指定して起動する場合:

```bash
$ ros2 run cmd_vel_guard guard_node --ros-args --params-file config/default_params.yaml
```

`ros2 launch` でパラメータを指定して起動する場合:

```bash
$ ros2 launch cmd_vel_guard guard.launch.py max_linear_vel:=0.3 max_angular_vel:=1.0 watchdog_timeout:=1.0
```

状態監視ノードを別ターミナルで起動する場合:

```bash
$ ros2 run cmd_vel_guard status_monitor
```

### 2. 動作確認（別ターミナル）

安全制限後の速度指令や状態を確認します。

```bash
$ ros2 topic echo /cmd_vel
$ ros2 topic echo /guard_status
$ ros2 topic echo /estop_active
```

上限を超える速度指令を送信すると、設定した上限値までクランプされ、加減速制限付きで出力されます。送信を止めると `watchdog_timeout` 経過後に自動で `0.0` に停止（`TIMEOUT`）します。

```bash
$ ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 1.5}, angular: {z: 2.0}}"
```

非常停止を有効化・解除します（解除時は急発進を防ぐため、新しい指令が来るまで `IDLE` で停止を維持します）。

```bash
$ ros2 service call /estop std_srvs/srv/SetBool "{data: true}"
$ ros2 service call /estop std_srvs/srv/SetBool "{data: false}"
```

タイムアウト状態などを `IDLE` にリセットします。

```bash
$ ros2 service call /reset_guard std_srvs/srv/Trigger "{}"
```

## テスト

ワークスペースのトップディレクトリで次を実行します。

```bash
$ colcon test --packages-select cmd_vel_guard --event-handlers console_direct+
$ colcon test-result --verbose
```

## 作者

Yusuke Kimura

## ライセンス

MIT License

Copyright (c) 2026 Yusuke Kimura
