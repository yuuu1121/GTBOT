# 카메라 프레임마다 "가장 밝은 곳" 요약. 마커 발광이 그 프레임에 찍혔는지 판단/캘리브레이션용.

builtin_interfaces/Time stamp       # 이 프레임의 노출 시각 (ExposureSchedule 과 같은 기준)
uint64 frame_index                  # ExposureSchedule.frame_index 와 같은 번호 체계
uint8 peak                          # 그레이 최대 화소값 (0~255)
uint32 bright_count                 # bright_threshold 이상인 화소 수
int32 x                             # 최대 화소 위치
int32 y
