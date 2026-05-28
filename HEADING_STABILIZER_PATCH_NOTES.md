# Heading Stabilizer MPC Patch

이 패치는 기존 `mpc_node.cpp`의 MPPI 구조에 FTG 계열의 안정적인 final heading blending 아이디어를 이식한 버전입니다.

## 변경 파일

- `mpc/include/mpc/heading_stabilizer.hpp` 신규 추가
- `mpc/src/mpc_node.cpp` 수정
- `mpc/CMakeLists.txt` 수정

## 핵심 구조

기존:

```text
waypoint yaw → MPPI yaw cost → steering
```

수정 후:

```text
waypoint yaw
  + LiDAR 기반 local free-space heading candidate
  → HeadingStabilizer
  → stable final heading
  → MPPI yaw target에 horizon 가중 주입
  → steering
```

## HeadingStabilizer 핵심

FTG에서 쓰던 아이디어와 같은 계열입니다.

```text
local heading weight ≈ alpha / d_min
```

단, 각도 wrap 문제를 피하기 위해 단순 산술 평균 대신 sin/cos vector blending을 사용합니다.
그 뒤 low-pass filter, rate limit, deadband를 거쳐 heading target이 좌우로 흔들리지 않게 합니다.

## 주요 파라미터

`mpc/src/mpc_node.cpp`의 `Config` 안에 있습니다.

```cpp
HEADING_GAP_ALPHA
HEADING_MIN_DIST
HEADING_INFLUENCE_DIST
HEADING_LPF_ALPHA
HEADING_RATE_LIMIT
HEADING_DEADBAND
HEADING_MAX_REL
STABLE_YAW_MIX_NEAR
STABLE_YAW_MIX_FAR
LOCAL_HEADING_PATH_BIAS
```

## 같이 수정한 버그

1. `pub_cand()`에서 `K < 60`일 때 `idx.begin()+60` 때문에 segfault 나는 문제 수정
2. `load_wps()`의 arc length 계산 오타 수정
   - 기존: `ys[i] - xs[i-1]`
   - 수정: `ys[i] - ys[i-1]`
3. speed cost를 `MAX_V` 기준이 아니라 waypoint curvature 기반 `ref(V,t+1)` 기준으로 변경

## 실행

```bash
cd ~/workspace/modo/f1_tenth_mdkim/mpc_battle
rm -rf build install log
colcon build --cmake-args -DOsqpEigen_DIR=/usr/local/lib/cmake/OsqpEigen
source install/setup.bash
ros2 run mpc mpc_node
```

## 로그 확인

실행 로그에 아래 항목이 추가됩니다.

```text
Head(path/local/stable)=.../.../...°
```

- `path`: waypoint 기준 상대 heading
- `local`: LiDAR free-space 기반 local heading candidate
- `stable`: 최종 안정화 heading target

처음 튜닝은 `HEADING_LPF_ALPHA`, `HEADING_RATE_LIMIT`, `STABLE_YAW_MIX_NEAR`, `STABLE_YAW_MIX_FAR`부터 보면 됩니다.
