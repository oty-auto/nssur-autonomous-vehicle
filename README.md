# NSSUR Autonomous Vehicle Control

I implemented a **C++17 ROS 2 intersection path follower** and tested it on a student-built autonomous vehicle. As Team NSSUR’s electrical and software lead, I also integrated camera, LiDAR, GNSS and IMU inputs, and connected steering, braking and drive control to STM32F439 C firmware over 500 kbit/s CAN. I also built the vehicle’s [actuator interface PCB](actuator-interface-pcb/README.md).

## C++17 ROS 2 intersection follower

The C++ node checks path timestamps and validity, computes steering targets, and publishes steering commands and diagnostics.

GitHub Actions built the node on Ubuntu with ROS 2 Humble. In a separate integration test, all seven output topics matched the earlier implementation across 16 scenarios under the archived vehicle profile and a guide-correction profile. The scenarios include curved paths, path expiry, duplicate timestamps and invalid frames.

- [C++ node and build instructions](cpp_ros2/README.md)
- [ROS 2 integration test](cpp_ros2/check_ros_topics.py)
- [Ubuntu build and integration-test run](https://github.com/oty-auto/nssur-autonomous-vehicle/actions/runs/46911367768)

**한국어 요약** · 교차로 경로 추종 노드를 C++17로 구현해 실차에서 시험했습니다. 별도로 Ubuntu에서 ROS 2 통합시험 16개를 수행해 기존 구현과 출력 토픽 7개의 결과가 일치함을 확인했습니다.

## K-City vehicle pretest

This 39-second video shows two excerpts from a 2026 pretest on our student-built vehicle. It shows the vehicle taking a curve and then approaching a stop before a right turn. The control program stopped after it did not receive a reply to the brake-release command. The car in the video used the actuator interface PCB I built for the competition.

https://github.com/user-attachments/assets/eecc3dba-df3a-4435-a824-8655d72d0076

**한국어 요약** · K-City 실차 사전 시험의 곡선 주행과 우회전 전 정지 구간입니다. 정지 후 브레이크 복귀 명령에 대한 응답이 없어 해당 회차는 그 지점에서 끝났습니다.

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

**한국어 요약** · 교차로 조향 계산을 C++17로 이식했습니다. 목표점·조향 명령·유효성 판정을 기존 Python 구현과 합성 입력 1,020개로 비교했습니다.

## Verified on the project

| Work | Evidence |
| --- | --- |
| Path-update timing | Recorded-data replay, offline regressions and an independently runnable timing example |
| Initial steering direction | Checked the steering command in replay and observed wheel motion on the vehicle |
| Sensor and control integration | K-City pretests covered straight driving, intersection turns, a restart after a three-second stop, and a signalized intersection |

At the official event, the vehicle passed inspection after wiring repairs and did not qualify after the separate braking test.

## Wheel-speed feedback

I added a Hall-effect wheel-speed sensor to measure low-speed motion and detect standstill. The previous year’s vehicle had no wheel-speed sensor. During vehicle testing, the sensor bracket could not maintain a steady gap between the sensor and the toothed target, and pulses sometimes stopped arriving for extended periods. Filtering could not distinguish those gaps from a real stop. The vehicle repeatedly stopped during testing, so I excluded wheel-speed feedback from the final driving controller.

The [source archive](nssur-autonomous-vehicle-source.zip) contains `config/autonomy_supervisor.yaml`, where `use_wheel_speed_for_control` is set to `false` by default. The wheel-speed bridge still publishes the sensor reading and its validity.

**한국어 요약** · 저속 주행과 정지 여부를 판단하기 위해 전년도에 없던 홀 효과 휠속도 센서를 추가했습니다. 실차에서 브래킷 고정이 불안정해 톱니 검출 펄스가 장시간 끊겼습니다. 필터링을 적용해도 실제 정지와 신호 누락을 구별할 수 없어 주행 중 정지가 반복됐고, 최종 주행 제어에서 휠속도 피드백을 제외했습니다.

## Actuator interface PCB

While preparing for the competition, I designed and built the [four-layer actuator interface PCB](actuator-interface-pcb/README.md) to match the vehicle’s steering and brake harnesses. I installed it on the car and checked steering and braking with that board during the K-City pretest shown above. The design page includes the schematic, top-layer routing, 3D model, and CAD checks.

**한국어 요약** · 대회를 준비하며 기존 조향·제동 하네스에 맞춰 인터페이스 PCB를 직접 설계·제작하고 차량에 장착했습니다. 위 K-City 사전 주행에서도 이 보드로 조향과 제동을 확인했습니다. [회로도·배선도·3D 모델 보기](actuator-interface-pcb/README.md)

## Source archive

The archive preserves the ROS 2 workspace, configuration, test sources, GNSS/IMU simulation, traffic-arrow evaluation and two STM32F439 firmware projects. The archived ROS 2 runtime uses local hardware, original configuration and external model assets. The standalone reproduction above runs independently of that setup.
