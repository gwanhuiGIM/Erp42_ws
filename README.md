# ERP42 자율주행 워크스페이스

2025 대학생 창작모빌리티 경진대회 출품용 ERP42(Wego Robotics 4륜 전기차) 자율주행 스택이다. GPS·IMU·엔코더로 위치를 추정하고, 미리 기록한 GPS waypoint 경로를 추종하도록 ERP42에 조향·속도 명령을 보낸다. ROS 2 Humble 기반이며, 노드 대부분은 Python(rclpy)으로 작성했다.

> 출처: 팀 MTP(충남대) 팀 프로젝트(실개발 2~3인)의 대회 코드. 대회 뒤 이 저장소에서 바뀐 것은 README 정리와 `src/` 배선 버그 일부 수정이다(내용은 [`src/README.md`](src/README.md)).

> 🎬 **대표 영상** — 우리 팀 대회 주행 영상은 없어 다음 자료로 대신한다: [대회 진행 방식 참고 영상](https://www.youtube.com/watch?v=YCeGdbSMRuc)(본선 출전 팀 주행, 우리 팀 아님) · [waypoint 추종·LiDAR 회피 테스트 영상](assets/erp42_test_waypoint_lidar_avoid.mp4)(팀 내부, 71초). 사진과 함께 만든 과정·팀에서 일한 방식은 🖼️ [프로젝트 소개 페이지](https://gwanhuigim.github.io/erp42.html)에 있다.

> **핵심 설계**(노드 역할 분리는 팀 공동, Controller 구현은 본인): 주행 명령을 내는 노드(경로추종·차선)는 시리얼에 직접 쓰지 않는다. 각자 `/erp42_ctrl_cmd/<출처>`로 발행하고, [`erp42_controller.py`](src/erp_driver/scripts/erp42_controller.py) 한 곳이 최근 0.2초 안에 들어온 유효 명령 하나를 골라 `/erp42_ctrl_cmd`로 넘긴다. 유효 명령이 없으면 Controller가 brake=155 정지 명령을 낸다. 명령 출처가 바뀌어도 시리얼 노드는 수정 없이 그대로 쓸 수 있게 나뉘어 있다. 이 Controller는 launch에 배선되지 않은 프로토타입이라 [실행](#실행)에서 `python3`로 따로 띄운다(과거 팀 정리본 `erp42_main/`에는 없다).

## 본인 담당

실개발 2~3인(전체 4인) 팀 MTP에서 팀장을 맡았다.

- **팀장** — 개발 일정을 세워 팀에 공유하고, 팀원이 함께 쓰는 실습 환경을 꾸렸으며, 인수인계 문서를 남겼다.
- **waypoint 경로추종** — 팀원들과 Pure Pursuit·Stanley를 함께 공부한 뒤, 차량에서 3 m 이상 떨어진 첫 waypoint를 목표로 골라 heading 오차에 비례해 조향하고, 곡선에서 조향이 튀는 것을 줄이려고 새 조향값을 직전 값과 0.65:0.35로 섞는다. 마지막 waypoint 1.5 m 안에 들어오면 정지 명령을 낸다. → [`erp42_pathtracking.py`](src/erp_driver/scripts/erp42_pathtracking.py)
- **명령 중재 노드(프로토타입)** — 경로추종·차선 노드가 출처별 토픽으로 낸 명령 중 0.2 s 안에 들어온 유효 명령 하나를 골라 시리얼 노드로 넘기고, 유효 명령이 없으면 정지(brake 155) 명령을 낸다. launch에 배선되지 않은 소스 수준 프로토타입이며, 설계에 있던 카메라(신호·표지판) 우선순위 단계는 구현되지 않았다. → [`erp42_controller.py`](src/erp_driver/scripts/erp42_controller.py)
- **실차 연결·설정** — 각 노드를 차량에서 띄워 ROS 2로 연결하고, 카메라 장치·해상도, IMU 포트, RTK 보정 접속, 속도·제동 값을 실차에 맞춰 조정했다. 전륜 정렬(얼라인먼트)이 틀어져 직진 명령에도 차가 한쪽으로 휘던 문제도 직접 조정했다. → [`erp42_base.launch.py`](src/erp_driver/launch/erp42_base.launch.py), [`ebimu_publisher.py`](src/ebimu_pkg/ebimu_pkg/ebimu_publisher.py)
- **팀원들과 함께** — 센서 연결·첫 구동 점검, GPS·IMU·엔코더 EKF 측위, 실차 테스트 주행·튜닝과 rosbag 기록·분석. → [`erp42_ebimu_ekf_globalposition.py`](src/erp_driver/scripts/erp42_ebimu_ekf_globalposition.py)

## 목차

_주제별 바로가기입니다. 본문 배치 순서와 다를 수 있습니다._

- **개요·구조**: [본인 담당](#본인-담당) · [환경 · 장비](#환경--장비) · [저장소 구성](#저장소-구성) · [핵심 기능](#핵심-기능) · [차량 · 테스트 기록](#차량--테스트-기록) · [시스템 구조](#시스템-구조)
- **돌려 보기**: [설치](#설치) · [실행](#실행)
- **검증·한계·참고**: [한계 · 미완성](#한계--미완성) · [더 읽을 문서](#더-읽을-문서) · [검증](#검증) · [License](#license)

## 환경 · 장비

- Ubuntu 22.04 + ROS 2 Humble, Python 3. GPU는 YOLO(실험 경로)에만 필요.
- 장비(코드 기본값 기준, 실제 장치 번호는 연결 순서에 따라 바뀜):

| 장비 | 드라이버 | 설정 |
|---|---|---|
| ERP42 | [`erp42_serial.py`](src/erp_driver/scripts/erp42_serial.py) | `port` 파라미터 — [`erp42_base.launch.py`](src/erp_driver/launch/erp42_base.launch.py)로 띄우면 `/dev/ttyUSB0`(코드 기본값 `/dev/ttyUSB1`은 launch 없이 실행할 때만). 실제 장치명에 맞게 launch를 고친다. 115200 |
| u-blox GPS + NTRIP RTK | `ublox_gps`, `ntrip_client` | NTRIP 계정은 환경변수 `NTRIP_USERNAME`/`NTRIP_PASSWORD`(`.env.example`) |
| EBIMU | [`ebimu_pkg/ebimu_publisher.py`](src/ebimu_pkg/ebimu_pkg/ebimu_publisher.py) | 포트를 실행 시 `input()` 프롬프트로 입력 |
| 카메라(실험) | `usb_cam` | `params_1~4.yaml` |
| Velodyne VLP-16(실험) | `velodyne` | — |

## 저장소 구성

```
colcon_ws/
├── src/            # 공개 기준 ws — 아래 흐름은 모두 여기 기준 (상세: src/README.md)
│   ├── erp_driver/      # ★ 시리얼 드라이버 + 측위·경로·Controller 스크립트(scripts/)
│   ├── erp_interfaces/  # ErpCmdMsg, ErpStatusMsg, SetOrigin.srv
│   ├── ebimu_pkg/       # EBIMU → /ebimu_data
│   ├── waypoint/        # waypoint xls 2개
│   └── …                # 센서 드라이버·LiDAR 실험
├── third_party/    # 현재 흐름에 연결되지 않은 upstream 사본(NDT/GICP localization, robot_localization, pcl_ros)
├── erp42_main/     # 팀 협업 이력 참고용 정리본(과거 시점). 공개 기준 아님
├── scripts/        # 루트에 남은 단독 실험 스크립트(EKF·신호등)
└── .env.example    # NTRIP 인증정보 템플릿
# ★ = 아래 "핵심 코드 바로가기" 파일이 있는 곳
```

<details>
<summary>핵심 코드 바로가기</summary>

| 파일 | 하는 일 | 설명 위치 |
|---|---|---|
| ⭐ **[`scripts/erp42_controller.py`](src/erp_driver/scripts/erp42_controller.py)** | lane·path 명령 중 0.2 s 안의 유효 명령 하나를 골라 `/erp42_ctrl_cmd`로 넘기고, 없으면 정지 명령 | [시스템 구조](#시스템-구조) |
| **[`scripts/erp42_pathtracking.py`](src/erp_driver/scripts/erp42_pathtracking.py)** | `/odom_ekf`와 waypoint 경로로 lookahead 지점을 골라 조향·속도 명령 계산 | [시스템 구조](#시스템-구조) |
| **[`scripts/erp42_ebimu_ekf_globalposition.py`](src/erp_driver/scripts/erp42_ebimu_ekf_globalposition.py)** | 엔코더·조향 예측 + GPS 갱신 선형 EKF로 `/odom_ekf` 발행 | [시스템 구조](#시스템-구조) |
| **[`scripts/erp42_pubwaypointscnuservice_pymap3d.py`](src/erp_driver/scripts/erp42_pubwaypointscnuservice_pymap3d.py)** | waypoint xls 위경도를 원점 기준 ENU `nav_msgs/Path`로 변환 | [시스템 구조](#시스템-구조) |
| **[`scripts/erp42_serial.py`](src/erp_driver/scripts/erp42_serial.py)** | 명령을 ERP42 패킷으로 40 Hz 송신, 차량 상태를 `/erp42_status`로 발행 | [시스템 구조](#시스템-구조) |

</details>

<details>
<summary>저장소에 없는 것 · erp42_main과의 차이</summary>

저장소에 없는 것: YOLO 가중치(`src/Yolo_pt/*.pt`, 파일당 131 MB라 gitignore — 필요하면 따로 받아야 함), `.env`(직접 만듦), 주행 rosbag.

`erp42_main/`과의 차이(협업 이력 참고): `erp42_main`에는 Controller가 없어서 pathtracking이 `/erp42_ctrl_cmd`로 바로 발행하고(brake=1, `max_linear_speed` 사용), LiDAR·localization 실험 스택이 없다. 자세한 내용은 [`erp42_main/README.md`](erp42_main/README.md).

</details>

## 핵심 기능

| 기능 | 노드 → 출력 | 하는 일 |
|---|---|---|
| GPS·IMU·엔코더 측위 | [`erp42_ebimu_ekf_globalposition.py`](src/erp_driver/scripts/erp42_ebimu_ekf_globalposition.py) → `/odom_ekf` | 엔코더·조향으로 예측하고 GPS로 갱신하는 EKF. 원점 기준 ENU 좌표로 20 Hz 발행 |
| GPS waypoint 경로 | [`erp42_pubwaypointscnuservice_pymap3d.py`](src/erp_driver/scripts/erp42_pubwaypointscnuservice_pymap3d.py) → `/waypoints_path1` | xls의 위경도(`Longitude`, `Latitude` 열)를 `/set_origin`으로 정한 원점 기준 ENU `nav_msgs/Path`로 변환 |
| 경로 추종 | [`erp42_pathtracking.py`](src/erp_driver/scripts/erp42_pathtracking.py) → `/erp42_ctrl_cmd/path` | lookahead 3 m 지점을 목표로 조향을 계산하고, 마지막 waypoint 1.5 m 안에 들어오면 정지 명령 |
| 명령 중재 · 정지 fallback | `erp42_controller.py` → `/erp42_ctrl_cmd` | lane·path 명령 중 0.2 s 안의 유효 명령 하나를 채택, 없으면 정지 명령 |
| ERP42 구동 | `erp42_serial.py` ↔ ERP42 | 명령을 ERP42 패킷으로 40 Hz 송신하고 차량 상태를 `/erp42_status`로 발행 |
| 차선 인식(실험) | [`erp42_lanedetect.py`](src/erp_driver/scripts/erp42_lanedetect.py), [`erp42_lanedetect_yolo.py`](src/erp_driver/scripts/erp42_lanedetect_yolo.py) → `/erp42_ctrl_cmd/lane` | 카메라 영상에서 차선을 찾아 조향 명령을 Controller에 전달 |

## 차량 · 테스트 기록

![센서와 알루미늄 프레임을 얹은 ERP42 차량](assets/erp42_platform.jpg)

![라바콘이 놓인 아스팔트 코스를 달리는 06번 ERP42 차량 — 대회 실기 주행](assets/erp42_competition_run.jpg)

![ERP42 프레임에 장착한 u-blox GPS 모듈과 안테나](assets/erp42_gps_mount.jpg)

> 🎬 **대회 진행 방식 참고 영상**: [YouTube](https://www.youtube.com/watch?v=YCeGdbSMRuc) — 우리 팀 시연 영상이 아니다. 예선(트랙 주행·highway 예선 코스 주행)을 통과한 상위 팀만 참가하는 본선의 출전 팀 주행 영상으로, 대회가 어떤 방식으로 진행되는지 보여 주는 참고 자료다.

**개발 중 알고리즘 테스트 기록** — 대회 주행 영상이 없어 대신 붙이는 팀 내부 테스트 자료다.

| 차선 감지 알고리즘 구현용 데이터 수집 (25.07) | 예선 미션 대비 LiDAR 장애물 트랙 주행 시뮬레이션 (25.07) |
|:--:|:--:|
| <img src="assets/erp42_test_lane_data_collection.jpg" width="300" alt="교내 도로에서 차선 감지용 영상 데이터를 수집하는 ERP42"> | <img src="assets/erp42_test_lidar_obstacle_track.jpg" width="300" alt="실내 라바콘 장애물 트랙 앞의 ERP42"> |

🎞️ [waypoint 추종 및 LiDAR 회피 테스트 영상 (25.04, 71초)](assets/erp42_test_waypoint_lidar_avoid.mp4)

📄 **참고 문서** (팀 MTP가 대회 제출용으로 함께 작성, 개인정보 처리본): [연구계획서](assets/erp42_research_plan.pdf) · [기술보고서](assets/erp42_tech_report.pdf)

## 시스템 구조

<details open>
<summary>노드 구성도</summary>

칸은 하는 일, 화살표는 주고받는 내용입니다. 노드·토픽 이름과 코드 위치는 그림 아래 표에 있습니다. 차량 통신 칸 두 개는 같은 노드(`erp42_serial`)의 수신 쪽과 송신 쪽입니다. 명령 선택 칸(`erp42_controller`)은 launch에 연결되지 않은 프로토타입입니다.

![시스템 구조](assets/chart_system_overview.png)

<details>
<summary>Mermaid 원본</summary>

```mermaid
flowchart TB
    subgraph LOC["위치 추정"]
        direction LR
        GPS["GPS (RTK)"] -->|"위경도"| EKF
        IMU["IMU"] -->|"자세"| EKF
        SER_IN["차량 통신 (수신)"] -->|"엔코더 · 조향각"| EKF["위치 추정 EKF<br/>원점 기준 x · y · heading"]
    end
    subgraph TRACK["경로 추종"]
        direction LR
        XLS["waypoint 파일 (위경도)"] --> WP["경로 변환<br/>위경도 → 원점 기준 x · y"] -->|"경로"| PT["경로 추종<br/>lookahead 지점 → 조향 · 속도"]
    end
    subgraph LANE["(실험) 차선 인식"]
        direction LR
        CAMERA["카메라"] --> LD["차선 인식 → 조향"]
    end
    subgraph ACT["명령 선택 · 구동"]
        direction LR
        CTRL["명령 선택<br/>유효한 명령 하나, 없으면 정지"] -->|"최종 명령"| SER_OUT["차량 통신 (송신)"] --> ERP["ERP42 차량"]
    end
    LOC -->|"현재 위치 · heading<br/>EKF → 경로 추종"| TRACK
    TRACK -->|"경로 추종 명령 (brake=2)<br/>경로 추종 → 명령 선택"| ACT
    LANE -->|"차선 명령 (brake=3)<br/>차선 인식 → 명령 선택"| ACT
```

</details>

| 칸 | 코드 | 주고받는 토픽 |
|---|---|---|
| GPS | `ublox_gps` (외부 패키지) | 발행 `/ublox_gps_node/fix` |
| IMU | [`ebimu_pkg/ebimu_publisher.py`](src/ebimu_pkg/ebimu_pkg/ebimu_publisher.py) | 발행 `/ebimu_data` |
| 위치 추정 EKF | [`erp42_ebimu_ekf_globalposition.py`](src/erp_driver/scripts/erp42_ebimu_ekf_globalposition.py) | 구독 `/ublox_gps_node/fix` `/ebimu_data` `/erp42_status` · 발행 `/odom_ekf` |
| 경로 변환 | [`erp42_pubwaypointscnuservice_pymap3d.py`](src/erp_driver/scripts/erp42_pubwaypointscnuservice_pymap3d.py), waypoint 파일 `src/waypoint/waypoints_real_*.xls` | 발행 `/waypoints_path1` |
| 경로 추종 | [`erp42_pathtracking.py`](src/erp_driver/scripts/erp42_pathtracking.py) | 구독 `/odom_ekf` `/waypoints_path1` `/erp42_ctrl_cmd/lidar`(발행 노드는 `archive/`에만 있음) · 발행 `/erp42_ctrl_cmd/path` |
| 차선 인식 | [`erp42_lanedetect.py`](src/erp_driver/scripts/erp42_lanedetect.py), [`erp42_lanedetect_yolo.py`](src/erp_driver/scripts/erp42_lanedetect_yolo.py) | 구독 카메라 영상 · 발행 `/erp42_ctrl_cmd/lane` |
| 명령 선택 | [`erp42_controller.py`](src/erp_driver/scripts/erp42_controller.py) | 구독 `/erp42_ctrl_cmd/path` `/erp42_ctrl_cmd/lane` · 발행 `/erp42_ctrl_cmd` |
| 차량 통신 (수신 · 송신) | [`erp42_serial.py`](src/erp_driver/scripts/erp42_serial.py) | 구독 `/erp42_ctrl_cmd` · 발행 `/erp42_status` |

</details>

<details>
<summary>노드별 동작 · 패키지 분류</summary>

현재 쓰는 경로는 `src/erp_driver/scripts/`에서 날짜 prefix가 없는 파일들이다. 차선 인식은 실험 단계 모듈이고, LiDAR 장애물 회피는 `archive/`에 실험 이력으로 남아 있다(연결 상태는 아래 "한계 · 미완성").

- **측위** — `erp42_ebimu_ekf_globalposition.py`: 상태 `[x, y, θ]` 3개짜리 선형 EKF를 NumPy로 직접 구현했다(UKF 같은 sigma-point 방식은 쓰지 않는다). 엔코더 속도와 조향(`/erp42_status`)으로 예측하고, GPS 위치(pymap3d `geodetic2enu`, x·y만)로 갱신한다. 발행하는 heading은 EKF의 θ가 아니라 EBIMU yaw(−90° 보정 + offset)로 바꿔 넣는다. 결과는 `/odom_ekf`(frame `map`→`base_link`)로 20 Hz 발행. 차량 상수(`wheel_base` 1.040, `wheel_radius` 0.265, `encoder_ticks_per_rev` 100)와 노이즈는 `declare_parameter`로 노출돼 있다.
- **경로** — `erp42_pubwaypointscnuservice_pymap3d.py`: xls → `/waypoints_path1`. `erp42_pathtracking.py`: 가장 가까운 waypoint에서 lookahead 지점을 고르고, heading 오차로 조향을 계산한다(최대 28°). 속도는 `speed=15`이고, `brake=2`를 붙여 `/erp42_ctrl_cmd/path`로 발행한다.
- **중재** — `erp42_controller.py`(20 Hz): ① lane 명령(brake==3, 0.2 s 이내) ② path 명령(brake==2, 0.2 s 이내) ③ 둘 다 아니면 정지(speed 0, brake 155). `brake` 값이 출처 표시 역할을 겸하므로 새 출처를 붙일 때도 이 값을 지켜야 Controller가 받아들인다.
- **구동** — `erp42_serial.py`: `/erp42_ctrl_cmd`를 ERP42 패킷(`STX` … `\r\n`)으로 40 Hz 송신하고, 18바이트 응답을 `/erp42_status`(speed·steer·brake·encoder)로 발행한다.
- **차선(실험)** — `erp42_lanedetect.py`(HSV/gradient + LDA, `/usb_cam_0/image_raw` 구독), `erp42_lanedetect_yolo.py`(`/yolo/detections` 구독, `yolo_ros` 필요).

| 구분 | 파일·패키지 |
|---|---|
| 현재 경로 | `erp42_ebimu_ekf_globalposition.py`, `erp42_pubwaypointscnuservice_pymap3d.py`, `erp42_pathtracking.py`, `erp42_controller.py`, `erp42_serial.py`, `ebimu_pkg` |
| 실험(lane) | `erp42_lanedetect.py`, `erp42_lanedetect_yolo.py`, `yolo_ros` |
| 실험·이력 | `scripts/archive/` 15개(LiDAR 회피·EKF·차선 이전 버전), [`erp42_pathtracking_lidar_integrated.py`](src/erp_driver/scripts/erp42_pathtracking_lidar_integrated.py), `pcl_clustering_py`·`cluster_bev`(포인트클라우드 클러스터링), [`lanedetect.py`](src/erp_driver/scripts/lanedetect.py)·[`claude_lanedetect.py`](src/erp_driver/scripts/claude_lanedetect.py)·`test*.py`(ROS 노드 아닌 영상 실험) |
| upstream 사본(센서·추론) | `velodyne`, `ublox`, `ntrip_client`, `usb_cam`, `vectornav`, `yolo_ros` |
| 미배선 upstream(`third_party/`) | `hdl_localization`, `hdl_global_localization`, `ndt_omp`, `fast_gicp`, `pcl_ros`, `robot_localization` — `src/`의 어떤 launch·코드도 참조하지 않아 `src/` 밖으로 옮겼다. `--base-paths src` 빌드에서 빠진다. 용량 때문에 샘플·테스트 데이터(`data/`, `test/*.bag`, `doc/*.pdf`)는 저장소에서 뺐다 |

</details>

## 한계 · 미완성

1. **원점 서비스 중복**: `/set_origin` 서버가 EKF·waypoint 두 노드에 같은 이름으로 있어, 한 번 호출로 양쪽 설정 완료를 확인할 수 없다(같은 이름 서버가 둘이면 요청이 어느 쪽으로 갈지 정해져 있지 않음).
2. **그대로 안 도는 설정**: waypoint xls 경로가 작성자 PC 절대경로로 하드코딩돼 있다(`erp42_pubwaypointscnuservice_pymap3d.py:86`). 실행 전에 고쳐야 한다.
3. **차선 경로 미연결**: lane 노드는 `/usb_cam_0/image_raw`를 구독하는데 `usb_cam` launch는 `camera1/image_raw`로 remap해 카메라 토픽이 맞지 않는다. 대회 주행 사용 여부는 작성자 기억 기준(확인 자료 없음) path 추종만 쓴 것으로 추정하며, lane 최종 채택 여부는 미확인이다(07-04 실도로 동시 구동 테스트 기록은 있음).
4. **LiDAR 회피 미연결**: 클러스터링 패키지는 결과만 발행하고, pathtracking의 LiDAR 분기(`/erp42_ctrl_cmd/lidar`에서 brake==2 수신 시 waypoint index 갱신)는 현재 경로에 발행자가 없어 동작하지 않는다(`archive/`에만 있음).

<details><summary>세부 사항(코드 위생)</summary>

- pathtracking 속도는 `speed=15`로 고정이다. `max_linear_speed=50`은 선언만 있고 쓰이지 않는다.
- 파라미터가 하드코딩된 곳(pathtracking 상수, EBIMU 포트 입력)이 남아 있다. QoS도 기본 depth 값을 쓴다.
- Controller의 brake==2 판정은 `/erp42_ctrl_cmd/path` 토픽에만 적용된다. 위 4번의 `/erp42_ctrl_cmd/lidar`(pathtracking이 구독)와는 별개 토픽이다.
</details>

## 더 읽을 문서

| 문서 | 내용 | 지위 |
|---|---|---|
| [연구계획서(PDF, 10쪽)](assets/erp42_research_plan.pdf) · [기술보고서(PDF, 22쪽)](assets/erp42_tech_report.pdf) | 세부 기술 문서 | 참고 |
| [`src/README.md`](src/README.md) | 패키지별 역할, 대회 뒤 수정 내역, 빌드 기록 | 정본 |
| [`erp42_main/README.md`](erp42_main/README.md) | 과거 팀 정리본의 구성과 차이 | 참고 이력 |

## 설치

```bash
source /opt/ros/humble/setup.bash
# Python 의존(실행 PC에서 공급자 확인 필요): pyserial, numpy(<2.0), pymap3d, pandas+xlrd(.xls), tf_transformations, opencv(apt python3-opencv), scikit-learn
colcon build --symlink-install --base-paths src --packages-select erp_interfaces erp_driver ebimu_pkg
```
- `--base-paths src`: 루트에 `erp42_main/src`도 있어서, 경로를 주지 않으면 같은 이름의 패키지가 두 번 잡힌다.
- `src` 전체 빌드(2026-10-06): `--cmake-args -DBUILD_TESTING=OFF`를 주면 21개 중 19개가 통과한다. `velodyne_driver`는 `libpcap-dev`(`pcap.h`)가 없어 실패하고, 이에 의존하는 `velodyne`은 처리되지 않는다. `BUILD_TESTING`을 켜면 `ament_lint_auto` 미설치로 `velodyne_msgs` 등이 실패한다.
- numpy 2.x는 Humble cv_bridge와 맞지 않는다. opencv는 pip가 아니라 apt로 설치한다.

## 실행

<details>
<summary>실행 순서 · 정지 절차</summary>

아래 순서는 코드의 토픽·서비스 연결에서 정리한 것이다(대회 당시 실행 절차 기록은 아님).

```bash
# 터미널마다: source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch erp_driver erp42_base.launch.py                  # ERP42 시리얼 (/erp42_status 발행 시작)
ros2 launch ublox_gps ublox_gps_node-launch.py               # GPS → /ublox_gps_node/fix
set -a; source .env; set +a; ros2 launch ntrip_client ntrip_client_launch.py   # RTK 보정
ros2 run ebimu_pkg ebimu_publisher                           # 프롬프트에 포트 입력(예: USB2)
python3 src/erp_driver/scripts/erp42_ebimu_ekf_globalposition.py   # → /odom_ekf
python3 src/erp_driver/scripts/erp42_pubwaypointscnuservice_pymap3d.py  # xls 경로는 파일 안 excel_path를 고쳐서 지정
# 원점 지정 — EKF·waypoint 두 노드 로그에 원점 설정 메시지가 모두 찍히는지 볼 것(위 "한계" 1번)
ros2 service call /set_origin erp_interfaces/srv/SetOrigin "{longitude: <lon>, latitude: <lat>}"
python3 src/erp_driver/scripts/erp42_pathtracking.py         # → /erp42_ctrl_cmd/path
python3 src/erp_driver/scripts/erp42_controller.py           # → /erp42_ctrl_cmd (이때부터 차량에 명령이 나감)
```
- `erp_driver`는 시리얼 스크립트 3개만 설치한다(`CMakeLists.txt:15`). 그래서 측위·경로·Controller는 `ros2 run`이 아니라 `python3 <경로>`로 실행한다.

**정지 절차** — `erp42_serial.py`는 마지막으로 받은 `/erp42_ctrl_cmd`를 새 명령이 올 때까지 40 Hz로 계속 보낸다(시리얼 쪽 timeout 없음). 그래서 반드시 명령 발행원부터 끈다.
1. 모든 명령 발행원(`erp42_pathtracking`, 띄웠다면 lane 노드도)을 종료 → Controller가 0.2 s 뒤 정지 명령(brake 155)으로 전환
2. `ros2 topic echo /erp42_status`에서 speed 0, brake 155 확인
3. Controller 종료 → 4. 시리얼 종료

**Controller를 먼저 끄면 시리얼이 직전 주행 명령을 계속 보낸다.** 비상 시에는 차체 비상정지/수동 전환을 쓴다.

</details>

## 검증

- 빌드: 2026-10-06 `third_party/` 이동 후 `--base-paths src --cmake-args -DBUILD_TESTING=OFF`로 src 패키지 21개 중 19개 PASS, `velodyne_driver` FAIL(`libpcap-dev` 미설치), `velodyne` 미처리(위 "설치" 절). 노드 실행은 하지 않았다.
- 자동 로직 테스트는 없다(`test/`는 린트뿐).
- 실기 성능 검증은 하지 않았다(대회 뒤 수정분 포함). 대회 주행 성능 수치도 이 저장소에 남아 있지 않다.

## License

루트 LICENSE는 없다. 각 패키지의 `package.xml` license 항목과 upstream 패키지의 `LICENSE`를 따른다. 팀 코드는 `erp_driver`·`erp_interfaces`·`cluster_bev`가 Apache-2.0으로 선언돼 있고, `ebimu_pkg`·`pcl_clustering_py`는 license가 지정돼 있지 않다.
