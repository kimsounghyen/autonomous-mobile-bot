# YDLIDAR X4 PRO 메모

- 라이다 키트에 든 USB 어댑터 보드(CP2102, 30×35 mm, 구멍 25×17 mm)로 연결합니다. USB_DATA와 USB_PWR를 모두 젯슨 USB-A에 꽂습니다.
- 확인된 설정: 128000 baud, 단방향(single channel) 켬, 샘플 5K, intensity 끔.
- 윈도우 확인 기록(2026-12-14): `EaiLidarTest` 뷰어에서 데이터가 나왔습니다. DTR을 켜야 했고, USB 전원에서 회전이 3.9 Hz였습니다. 목표는 10 Hz이므로 젯슨에서 다시 재야 합니다.
- 윈도우에서 YDLidar-SDK를 직접 빌드할 때는 `fix_win_serial_write.py`로 `win_serial.cpp`를 고친 뒤 빌드합니다. CMake는 3.31.6을 썼습니다. 젯슨(리눅스)에는 필요 없습니다.
- ROS 2 설정 파일은 PR #5의 `ros2_ws/src/av_bringup/config/ydlidar_x4pro.yaml`입니다. `support_motor_dtr: false`는 USB-TTL 모듈을 쓸 때 기준이라, 키트 어댑터로 안 돌면 `true`로 바꿔 시험합니다.
