# TEAM NSSUR Actuator Interface PCB

While preparing for the competition, I designed and built this STM32F439ZIT6 actuator interface PCB and installed it on the vehicle. The four-layer board brings the vehicle’s steering and brake driver interfaces, CAN, speed sensor inputs, and the Kelly throttle and emergency-stop connections onto a board approximately 103 × 69 mm.

**I used that same PCB for steering and braking during the [K-City pretest shown in the video](../README.md#k-city-vehicle-pretest).**

![EasyEDA 3D model with the steering and brake connectors along the front edge and screw terminals around the board](3d-assembly.png)

## Design decisions

- Matched the connector pin assignments to the existing two 14-pin steering and brake harnesses, including command and feedback signals.
- Placed the harness connectors and field-wiring screw terminals on the board edges so wiring can be attached from the perimeter.
- Used an SN65HVD230 CAN transceiver and a 3.3 V regulator supplied by USB 5 V. Routed the Kelly throttle command from the STM32 DAC and brought out speed sensor inputs on a separate terminal.

The sensor terminal made wheel-speed measurements available to the controller. The [wheel-speed feedback notes](../README.md#wheel-speed-feedback) explain why the final driving controller ran with that feedback disabled.

## Layout and schematic

The top-layer view shows copper traces in red, with the connector footprints and silkscreen labels.

![Top copper, silkscreen and board outline of the actuator interface PCB](top-layer.png)

The schematic shows the MCU pin assignments, power and CAN blocks, and the steering, brake, Kelly, emergency-stop and speed sensor interfaces. Select the image to inspect the labels at full size.

[![Schematic of the STM32F439 actuator interface and its vehicle connectors](schematic.png)](schematic.png)

## CAD verification

I checked the schematic connections, verified the new screw terminal pads against the drill output, and completed EasyEDA design-rule checking with zero reported errors.

**한국어 요약** · 대회를 준비하며 전장 제어 PCB를 직접 설계·제작해 차량에 장착했습니다. K-City 사전 주행 영상에서도 이 보드를 사용해 조향과 제동을 확인했습니다. 회로도·상위 배선도·3D 모델에는 기존 하네스에 맞춘 핀 배정과 커넥터 배치를 정리했습니다.
