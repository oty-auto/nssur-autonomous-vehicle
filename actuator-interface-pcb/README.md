# TEAM NSSUR Actuator Interface PCB

I designed the schematic and four-layer layout of this STM32F439ZIT6 board in EasyEDA. It brings the vehicle’s steering and brake driver interfaces, CAN, speed sensor inputs, and the Kelly throttle and emergency-stop connections onto a board approximately 103 × 69 mm.

**I tested this PCB revision on the vehicle and confirmed steering and braking during a test drive.**

![EasyEDA 3D model with the steering and brake connectors along the front edge and screw terminals around the board](3d-assembly.png)

## Design decisions

- Matched the connector pin assignments to the existing two 14-pin steering and brake harnesses, including command and feedback signals.
- Placed the harness connectors and field-wiring screw terminals on the board edges so wiring can be attached from the perimeter.
- Used an SN65HVD230 CAN transceiver and a 3.3 V regulator supplied by USB 5 V. Routed the Kelly throttle command from the STM32 DAC and brought out speed sensor inputs on a separate terminal.

## Layout and schematic

The top-layer view shows copper traces in red, with the connector footprints and silkscreen labels.

![Top copper, silkscreen and board outline of the actuator interface PCB](top-layer.png)

The schematic shows the MCU pin assignments, power and CAN blocks, and the steering, brake, Kelly, emergency-stop and speed sensor interfaces. Select the image to inspect the labels at full size.

[![Schematic of the STM32F439 actuator interface and its vehicle connectors](schematic.png)](schematic.png)

## CAD verification

I checked the schematic connections, verified the new screw terminal pads against the drill output, and completed EasyEDA design-rule checking with zero reported errors.

**한국어 요약** · 대회 차량의 조향·제동 14핀 하네스에 맞춰 STM32 기반 4층 PCB를 설계했습니다. 회로도, 상위 배선과 3D 모델을 통해 핀 배정과 커넥터 배치를 확인할 수 있습니다. 이번 4층 개정판을 차량에 장착해 주행했고, 주행 중 조향과 제동이 모두 동작하는 것을 확인했습니다.
