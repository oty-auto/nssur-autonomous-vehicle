# NSSUR Autonomous Vehicle Control

I led Team NSSUR's electrical and software group for a 2026 student autonomous vehicle. My work included integrating camera, LiDAR, GNSS and IMU inputs in ROS 2 with Python, connecting the controller to STM32F439 C firmware for steering, braking and drive control over 500 kbit/s CAN, and designing, fabricating and checking the controller interface PCB.

## K-City vehicle pretest

This 39-second video shows two excerpts from a 2026 pretest on our student-built vehicle. It shows the vehicle taking a curve and then approaching a stop before a right turn. The control program stopped after it did not receive a reply to the brake-release command. The vehicle ran the original ROS 2 Python and STM32 C stack.

https://github.com/user-attachments/assets/eecc3dba-df3a-4435-a824-8655d72d0076

**한국어 요약** · K-City 실차 사전 시험의 곡선 주행과 우회전 전 정지 구간입니다. 정지 후 브레이크 복귀 명령에 대한 응답이 없어 해당 회차는 그 지점에서 끝났습니다.

## C++17 ROS 2 intersection follower

The post-project C++17 port preserves the archived follower's path input, timing checks and steering outputs. GitHub Actions built the node on Ubuntu with ROS 2 Humble, then ran the original Python and C++ nodes side by side. All seven output topics matched across 16 ROS message scenarios under the archived vehicle profile and a separate guide-correction profile. The scenarios include curved paths, path expiry, duplicate timestamps and invalid frames.

- [C++ node and instructions](cpp_ros2/README.md)
- [ROS 2 integration test](cpp_ros2/check_ros_topics.py)
- [Ubuntu build and integration-test run](https://github.com/oty-auto/nssur-autonomous-vehicle/actions/runs/46911367768)

## Start with one engineering case

**A valid path could disappear from the supervisor under a 150 ms follower delay.** I reproduced the dependency on update timing, changed path-history retention and result matching, and checked the result in offline regressions. The case shows the original failure condition, the implementation details and the validation scope.

- [Read the case and the event timeline](path-update-delay.md)
- [Run the Python reproduction](path_update_replay.py) with synthetic timestamps and no vehicle dependencies
- [Download the full source snapshot](nssur-autonomous-vehicle-source.zip)

**한국어 요약** · 10 Hz 경로 갱신과 150 ms 추종 지연이 겹칠 때 경로 상실을 재현했습니다. 결과의 원본 시각에 맞춰 경로 정보를 연결하고, 기존 유효시간과 최대 보관 개수를 유지한 뒤 재생·회귀시험을 확인했습니다.

## C++17 steering calculation and verification

A standalone C++17 program covers forward lookahead target selection and interpolation, curve preview and gain scheduling, lateral target offset, terminal target selection, directional gains and angle limiting.

- [C++17 source](pure_pursuit.cpp)
- [Python/C++ comparison runner](check_cpp_pure_pursuit.py)

Run with Python 3 and a C++17 compiler:

```sh
python3 check_cpp_pure_pursuit.py
```

The comparison loads the original Python calculation from the source archive in this repository. The 1,020 synthetic cases include straight and curved paths, gain and angle limits, and invalid inputs. All 821 valid and 199 invalid cases matched the reference, including validity, target coordinates and steering output. Floating-point comparisons use an absolute and relative tolerance of 1e-9.

The documented vehicle tests used the ROS 2 Python and STM32 C stack. The standalone calculation program prints offline outputs.

**한국어 요약** · 교차로 조향 계산을 C++17로 이식했습니다. 목표점·조향 명령·유효성 판정을 기존 Python 구현과 합성 입력 1,020개로 비교했습니다. 기존 Python/C 실차 시험과는 별도 검증입니다.

## Verified on the project

| Work | Evidence |
| --- | --- |
| Path-update timing | Recorded-data replay, offline regressions and an independently runnable timing example |
| Initial steering direction | Checked the steering command in replay and observed wheel motion on the vehicle |
| Sensor and control integration | K-City pretests covered straight driving, intersection turns, a restart after a three-second stop, and a signalized intersection |

At the official event, the vehicle passed inspection after wiring repairs and did not qualify after the separate braking test.

## Source archive

The archive preserves the ROS 2 workspace, configuration, test sources, GNSS/IMU simulation, traffic-arrow evaluation and two STM32F439 firmware projects. The archived ROS 2 runtime uses local hardware, original configuration and external model assets. The standalone reproduction above runs independently of that setup.
