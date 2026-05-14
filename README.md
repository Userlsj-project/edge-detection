# Edge Detection with USB Camera via USBIPD + ROS2

Windows에 연결된 USB 카메라를 **usbipd**로 Ubuntu에 공유하고,  
ROS2 + OpenCV로 **5종 Edge Detection** 알고리즘을 실시간 비교하는 시스템입니다.

---

## 시스템 구성

```mermaid
flowchart LR
    A["Windows\nUSB Camera"] -->|"usbipd-win\nTCP 3240"| B["Ubuntu WSL2\n/dev/video0"]
    B -->|"V4L2 + OpenCV"| C["multi_edge_node\n(ROS2)"]
    C -->|"edge/sobel"| T["ROS2 Topics"]
    C -->|"edge/canny"| T
    C -->|"edge/laplacian"| T
    C -->|"edge/scharr"| T
    C -->|"edge/prewitt"| T
    C -->|"cv2.imshow"| D["2×3 Grid 화면"]
```

---

## 동작 순서

```mermaid
sequenceDiagram
    participant W as Windows
    participant U as Ubuntu
    participant N as multi_edge_node
    participant D as Display

    W->>U: usbipd bind & attach
    U->>N: /dev/video0 인식
    loop 30 fps
        N->>N: frame capture (V4L2 / MJPG)
        N->>N: Grayscale 변환
        N->>N: Sobel / Canny / Laplacian / Scharr / Prewitt
        N->>D: cv2.imshow (2×3 그리드)
        N->>U: edge 5종 토픽 publish
    end
    Note over D: q 키 입력 시 종료
```

---

## Edge Detection 파이프라인

```mermaid
flowchart TD
    F["Camera Frame (BGR)"] --> G["Grayscale 변환"]
    G --> S["Sobel\nSobel() x/y 합산\n→ 두꺼운 edge"]
    G --> C["Canny\nSobel + NMS + 이중 임계값\n→ 얇고 명확한 edge"]
    G --> LB["GaussianBlur (5×5)"]
    LB --> L["Laplacian of Gaussian\nLaplacian() 2차 미분\n→ 경계 양쪽 후광"]
    G --> SC["Scharr\nScharr() x/y 합산\n→ 대각선 edge에 강함"]
    G --> P["Prewitt\nfilter2D + 직접 설계 커널\n→ 균등 가중치"]
```

---

## 알고리즘 비교

| 알고리즘 | 원리 | 노이즈 강도 | 선 굵기 | OpenCV 함수 |
|---|---|---|---|---|
| Sobel | 1차 미분 | 보통 | 두꺼움 | `cv2.Sobel` |
| Canny | 멀티스테이지 | 강함 | 얇음 | `cv2.Canny` |
| Laplacian (LoG) | 2차 미분 | 약함 | 보통 | `cv2.Laplacian` |
| Scharr | 1차 미분 | 강함 | 두꺼움 | `cv2.Scharr` |
| Prewitt | 1차 미분 | 보통 | 두꺼움 | `cv2.filter2D` (직접 구현) |

---

## 환경

| 항목 | 버전 |
|---|---|
| OS | Ubuntu 24.04 (WSL2) |
| ROS2 | Jazzy |
| Python | 3.x |
| OpenCV | 4.x |
| usbipd-win | Windows 측 설치 |

---

## 설치 및 실행

### 1. usbipd 설정 (Windows PowerShell — 관리자 권한)

```powershell
usbipd list                          # BUSID 확인
usbipd bind --busid <BUSID>
usbipd attach --wsl --busid <BUSID>
```

### 2. Ubuntu에서 카메라 인식 확인

```bash
ls /dev/video*
```

### 3. 빌드

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --packages-select shkim_opencv
source install/setup.bash
```

### 4. 실행

```bash
ros2 launch shkim_opencv multi_edge.launch.py
```

### 5. 런타임 파라미터 변경 (실행 중 즉시 적용)

```bash
# 다른 터미널에서 실행
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 param set /multi_edge_node canny_threshold1 30.0
ros2 param set /multi_edge_node canny_threshold2 80.0
```

### 6. 종료

화면 창에서 **`q`** 키

---

## 화면 레이아웃

```
┌─ Raw ────────┬─ Sobel ──────┬─ Canny ───────┐
│  컬러 원본   │  두꺼운 edge  │  얇은 edge     │
├─ Lapla(LoG) ─┼─ Scharr ─────┼─ Prewitt ─────┤
│  2차 미분    │  대각선 강함  │  균등 가중치   │
└──────────────┴──────────────┴───────────────┘
```

각 패널 좌상단에 **알고리즘명 + 실시간 FPS** 표시

---

## 파라미터

| 파라미터 | 기본값 | 설명 |
|---|---|---|
| `device_index` | 0 | 카메라 장치 번호 |
| `frame_rate` | 30.0 | 캡처 FPS |
| `sobel_ksize` | 3 | Sobel 커널 크기 (1/3/5/7) |
| `canny_threshold1` | 50.0 | Canny 하한 임계값 |
| `canny_threshold2` | 150.0 | Canny 상한 임계값 |
| `laplacian_ksize` | 3 | Laplacian 커널 크기 |

---

## 파일 구조

```
ros2_ws/
└── src/shkim_opencv/
    ├── shkim_opencv/
    │   ├── sobel_edge_node.py      # 단일 Sobel edge detection 노드
    │   ├── multi_edge_node.py      # 5종 edge detection 통합 노드 (메인)
    │   ├── multi_edge_publisher.py # edge 5종 publisher 노드
    │   └── edge_viewer.py          # 6토픽 subscriber + 그리드 뷰어 노드
    └── launch/
        ├── sobel_edge.launch.py
        └── multi_edge.launch.py    # 메인 실행 파일
```
