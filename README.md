# NSSUR Autonomous Vehicle Control

I led Team NSSUR's electrical and software group for a 2026 student autonomous vehicle. My work included integrating camera, LiDAR, GNSS and IMU inputs in ROS 2, connecting the controller to STM32F439 steering, braking and drive control over 500 kbit/s CAN, and designing, fabricating and checking the controller interface PCB.

## Start with one engineering case

**A valid path could disappear from the supervisor under a 150 ms follower delay.** I reproduced the dependency on update timing, changed path-history retention and result matching, and checked the result in offline regressions. The case shows the original failure condition, the implementation details and the validation scope.

- [Read the case and the event timeline](path-update-delay.md)
- [Run the Python reproduction](path_update_replay.py) with synthetic timestamps and no vehicle dependencies
- [Download the full source snapshot](nssur-autonomous-vehicle-source.zip)

**한국어 요약** · 10 Hz 경로 갱신과 150 ms 추종 지연이 겹칠 때 경로 상실을 재현했습니다. 결과의 원본 시각에 맞춰 경로 정보를 연결하고, 기존 유효시간과 최대 보관 개수를 유지한 뒤 재생·회귀시험을 확인했습니다.

## Verified on the project

| Work | Evidence |
| --- | --- |
| Path-update timing | Recorded-data replay, offline regressions and an independently runnable timing example |
| Initial steering direction | Checked the steering command in replay and observed wheel motion on the vehicle |
| Sensor and control integration | K-City pretests covered straight driving, intersection turns, a restart after a three-second stop, and a signalized intersection |

A separate filmed run ended after the vehicle did not receive a brake-release response. At the official event, the vehicle passed inspection after wiring repairs and did not qualify after the separate braking test.

## Source archive

The archive preserves the ROS 2 workspace, configuration, test sources, GNSS/IMU simulation, traffic-arrow evaluation and two STM32F439 firmware projects. The archived ROS 2 runtime uses local hardware, original configuration and external model assets. The standalone reproduction above runs independently of that setup.
