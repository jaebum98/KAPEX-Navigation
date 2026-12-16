# 단일 추적된 장애물의 상태 정보
uint32 id # 고유 추적 ID
geometry_msgs/Pose pose     # 추정된 위치 및 방향 (Kalman Filter 출력)
geometry_msgs/Twist velocity  # 추정된 선속도 및 각속도 (Kalman Filter 출력)