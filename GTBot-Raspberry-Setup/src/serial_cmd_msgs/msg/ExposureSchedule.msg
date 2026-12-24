# 카메라 노드가 발행하는 "노출(셔터) 시각표". 최근 프레임들의 V4L2 커널 타임스탬프를 직선 피팅해
# k 번째 프레임의 노출 시각 = frame_time + (k - frame_index) * period 로 외삽할 수 있게 한다.
# 매번 새 실측으로 다시 피팅하므로 오차가 누적되지 않는다. 시각은 모두 시스템 wall-clock(epoch).

builtin_interfaces/Time stamp       # 이 메시지를 만든 시각
uint64 frame_index                  # 기준 프레임 번호 (가장 최근 프레임). 드롭된 프레임도 번호는 건너뛰어 센다
builtin_interfaces/Time frame_time  # 기준 프레임의 노출 시각 (피팅값, shutter_offset 적용 후)
float64 period                      # 프레임 주기(초, 피팅값). 30fps 설정이라도 실측은 33.16ms 식으로 다르다
float64 shutter_offset_ms           # V4L2 타임스탬프 -> 실제 셔터 순간 보정값(ms). 카메라 노드 파라미터
float64 residual_ms                 # 피팅 잔차 표준편차(ms). 지터 지표
uint32 fit_count                    # 피팅에 쓴 프레임 수
bool valid                          # false 면 아직 표본이 모자라거나 타임스탬프가 튀어 다시 모으는 중
