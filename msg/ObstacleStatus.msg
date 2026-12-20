# Nearest obstacle seen by the LiDAR (published by safety_monitor)
uint8 CLEAR=0
uint8 WARNING=1
uint8 DANGER=2

Header header
float32 distance   # metres to nearest valid LiDAR return
float32 angle      # radians, in base_scan frame, 0 = straight ahead, CCW positive
uint8 level        # CLEAR / WARNING / DANGER
