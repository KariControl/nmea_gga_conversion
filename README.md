# pure_nmea_gga_conversion

`src73.zip` の `pure_gnss_conversion` と同じ役割を、`nmea_msgs/msg/Sentence` に入った
GGA 文から行うための ROS 2 パッケージです。

今回の版では、座標系を次の形で設定できます。

```yaml
projector_type: "TransverseMercator"
vertical_datum: "WGS84"
map_origin:
  latitude: 35.681236
  longitude: 139.767125
scale_factor: 0.9996
```

この形式そのもののサンプルは `config/map_projector_info.yaml` に入れています。
実際にノードへ渡す ROS 2 パラメータファイル `param/param.yaml` では、
ROS 2 の parameter 名に合わせて

```yaml
"map_origin.latitude": 35.681236
"map_origin.longitude": 139.767125
```

のような dotted key で書いています。

## 主な出力

- `global_pose` (`geometry_msgs/PoseStamped`)
- `global_pose_with_covariance` (`geometry_msgs/PoseWithCovarianceStamped`)
- `gnss_odometry` (`nav_msgs/Odometry`)
- `gnss_fusion_input` (`pure_gnss_msgs/GnssFusionInput`)
- `gnss_confidence` (`std_msgs/Float32`)

## 想定している接続先

このパッケージは `src73.zip` の

- `pure_lidar_gyro_odometer`
- `pure_gnss_map_odom_fusion`
- `pure_odometry_bringup`

に合わせています。

そのため、`pure_gnss_conversion` の代わりにこのパッケージを入れて、
`pure_gnss_map_odom_fusion` へ `gnss_fusion_input` を流せます。

## 入力

- `primary_gga` (`nmea_msgs/msg/Sentence`)
- `secondary_gga` (`nmea_msgs/msg/Sentence`) ・・・ dual antenna のときだけ
- `fix_velocity` (`geometry_msgs/msg/TwistWithCovarianceStamped`) ・・・ Doppler はオプション

`primary_gga` / `secondary_gga` は、生の NMEA sentence topic でもかまいません。
このノード側で GGA 以外は無視します。

## 座標系

### 推奨設定

`param/param.yaml` は次の前提に合わせてあります。

- `projector_type: "TransverseMercator"`
- `vertical_datum: "WGS84"`
- `map_origin.latitude / longitude`
- `scale_factor: 0.9996`

### 高さの扱い

- `vertical_datum = WGS84` を前提に、既定では `GGA altitude(MSL) + geoid separation` を使って楕円体高へ直します。
- `map_origin.altitude` は使いません。Z は楕円体高そのものを出します。

## 信頼度

### 1. FIX quality スコア
GGA の `fix quality` を `fix_confidence_table` でスコア化します。

既定値:

- 0 invalid: `0.0`
- 1 GPS: `0.35`
- 2 DGPS: `0.55`
- 3 PPS: `0.65`
- 4 RTK fixed: `1.0`
- 5 RTK float: `0.8`
- 6 estimated: `0.25`
- 7 manual: `0.1`
- 8 simulation: `0.05`

### 2. HDOP スコア
`hdop_good_threshold` 以下なら満点、
それを超えると `hdop_confidence_exponent` で減衰します。

### 3. 最終 confidence
`confidence = fix_score * hdop_score`

この値を `gnss_confidence` として publish します。

## covariance の考え方

confidence をそのまま covariance に変換するのではなく、
`fix_sigma_xy_table_m` と HDOP から横方向 1sigma を作っています。

既定値では RTK fixed をかなり強く、single point を弱くしてありますが、
これは現場ごとの受信機とアンテナ設置で必ず再調整してください。

## single antenna

single antenna のときは、

- Doppler heading があればそれを使う
- ない場合は `previous_heading` または `initial_heading_deg` を使う
- その場合 yaw covariance は大きくして、下流に「yaw は信用しない」ことを伝える

という動作です。

`apply_lever_arm_without_heading=false` の既定値では、
heading がないときはアンテナ位置をそのまま base_link 位置として出します。

## dual antenna

`use_secondary_gga=true` にすると、`primary_gga` と `secondary_gga` を同期して
2 本のアンテナ位置から 2D 剛体変換を解きます。

つまり、TF かパラメータで与えた

- `primary_antenna_position_base`
- `secondary_antenna_position_base`

と、観測された 2 つの GNSS 位置の対応から

- `base_link` の XY
- yaw

を直接作ります。

### TF を使う場合
`use_tf_for_antenna_geometry=true` なら

- `base_link -> gnss_primary_antenna`
- `base_link -> gnss_secondary_antenna`

の平行移動を読みます。

### TF を使わない場合
次を直接書けます。

```yaml
primary_antenna_position_base: [1.2, 0.3, 1.8]
secondary_antenna_position_base: [-1.0, 0.3, 1.8]
```

## Doppler

`use_doppler_heading=true` のときだけ `fix_velocity` を使います。

前提は `src73.zip` の `pure_gnss_conversion` と同じで、

- `linear.x = East velocity`
- `linear.y = North velocity`

です。

速度が遅い、speed sigma が大きい、heading sigma が大きい場合は
heading 無効として扱います。

## launch

### ノード単体
```bash
ros2 launch pure_nmea_gga_conversion conversion_run.py \
  primary_gga_topic:=/nmea_sentence \
  use_secondary_gga:=false \
  use_doppler_heading:=true
```

### dual antenna
```bash
ros2 launch pure_nmea_gga_conversion conversion_run.py \
  primary_gga_topic:=/nmea_primary \
  secondary_gga_topic:=/nmea_secondary \
  use_secondary_gga:=true \
  use_doppler_heading:=false
```

### src73 構成込みでまとめて起動
```bash
ros2 launch pure_nmea_gga_conversion odometry_standalone_with_nmea.launch.py \
  gnss_primary_gga_topic:=/nmea_sentence \
  use_doppler_heading:=true
```

## legacy projection mode

既存の `p0 / gnss0 / a / F / m0` 方式を残したい場合は、

```yaml
use_legacy_projection_params: true
```

にすると旧形式へ戻せます。

## 注意点

- dual antenna は、2 本のアンテナ baseline が短いと yaw covariance が大きくなります。
- single antenna かつ Doppler なしでは、XY は使えても yaw はほぼ信用しない設定になります。
- build 環境がこの実行環境には無かったため、`colcon build` は未実行です。コードは `src73.zip` の構成に合わせて作っています。
