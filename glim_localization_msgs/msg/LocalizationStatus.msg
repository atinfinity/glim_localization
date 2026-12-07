# Status of the localization, published at the LiDAR rate on ~/status.
# Follows the core struct glim_localization::LocalizationStatus. The stamp is carried in header.

# Stamp is the estimated frame time; frame_id is the map frame.
# A status emitted when a reset is applied carries stamp = the reset's min_stamp, which may be 0
# and is not a frame time. Consumers must not treat it as a pose time.
# A status emitted while waiting for the first pose (first_pose_wait_drops above 0) carries the stamp
# of the dropped frame and is not a pose time either.
std_msgs/Header header

# State machine (glim_localization::LocalizationState).
# Estimation has started or was reset; not yet tracking.
uint8 INITIALIZING=0
# Enough consecutive good frames by inlier ratio: the scan overlaps the map. Not a proof that the pose is right (#203).
uint8 TRACKING=1
# Enough consecutive bad frames; the pose is still published but is suspect.
uint8 DEGRADED=2
# Tracking is lost; left only by an external initialize.
uint8 LOST=3
uint8 state

# Number of pose resets applied so far (external pose or self-reset). Use it to tell runs apart.
# The pose given by the configuration at startup is not counted.
int32 reset_count

# Number of compiled map tiles used by the current frame.
int32 num_tiles

# Number of map factors in the current optimization.
int32 num_map_factors

# Fraction of points that fall in the finest voxels of the used tiles, in [0, 1].
float64 inlier_ratio

# Finest-level error per inlier point. Reported only; no threshold is applied.
float64 residual

# Wall-clock time spent estimating this frame [s]. 0 until the core fills it.
float64 processing_time

# Cause of the most recent reset. RESET_NONE while reset_count is 0 (and until the core fills it).
uint8 RESET_NONE=0
# A pose was given from outside (/initialpose, ~/initialize, ~/relocalize).
uint8 RESET_EXTERNAL=1
# The node reset itself after an IMU gap.
uint8 RESET_IMU_GAP=2
uint8 last_reset_reason

# Result of the search around the most recent pose given from outside (init_yaw_search in the odometry config).
# Cleared by every reset; stays NONE when the search is disabled or the reset is not searched (relocalize, IMU gap).
uint8 INIT_SEARCH_NONE=0
# Every candidate was scored, the best reached the minimum inlier ratio, and it beat the runner-up by more than
# the minimum score gap; the estimation started from its registered pose.
uint8 INIT_SEARCH_ACCEPTED=1
# The time budget ran out before every candidate was scored (init_search_candidates < init_search_candidates_total),
# the best is below the minimum inlier ratio, the runner-up is within the minimum score gap (ambiguous), or a better
# match lies beyond the maximum translation (out of range).
# The state is LOST until a new pose is given.
uint8 INIT_SEARCH_REJECTED=2
uint8 init_search

# Why the search rejected the given pose; NONE unless init_search is INIT_SEARCH_REJECTED.
uint8 INIT_SEARCH_REASON_NONE=0
# The time budget ran out before every candidate was scored.
uint8 INIT_SEARCH_REASON_TRUNCATED=1
# The best candidate is below the minimum inlier ratio.
uint8 INIT_SEARCH_REASON_LOW_SCORE=2
# The runner-up is within the minimum score gap of the best.
uint8 INIT_SEARCH_REASON_AMBIGUOUS=3
# There was no candidate to score.
uint8 INIT_SEARCH_REASON_NO_CANDIDATE=4
# A registered pose further from the given pose than init_yaw_search_max_translation reaches the minimum inlier ratio
# and scores at least as high as the best within it: the given pose is further off than stated.
uint8 INIT_SEARCH_REASON_OUT_OF_RANGE=5
uint8 init_search_reason

# Number of candidates scored before the time budget ran out.
int32 init_search_candidates

# Number of candidates generated. A search with init_search_candidates below it was cut short and is rejected.
int32 init_search_candidates_total

# Inlier ratio of the best candidate after registration, in [0, 1], also when rejected. For OUT_OF_RANGE, that of the
# match beyond the maximum translation, which scores at least as high as the best within it.
float64 init_search_score

# Yaw of the best candidate's registered pose relative to the given pose [rad], in [-pi, pi] (for OUT_OF_RANGE, of the
# match beyond the maximum translation).
float64 init_search_yaw_offset

# Inlier ratio of the best candidate more than two search steps (at most 90 deg) away in yaw from the best, in [0, 1];
# 0 if none. For OUT_OF_RANGE, that of the best candidate within the maximum translation instead.
float64 init_search_runner_up_score

# Its yaw relative to the given pose [rad], in [-pi, pi].
float64 init_search_runner_up_yaw_offset

# Wall-clock time of the search [s].
float64 init_search_time

# Wheel odometry (wheel_odom_enabled in the odometry config), counted per frame since the last reset.
# All 0 while it is disabled.
# Frames that got a wheel relative pose factor.
int32 wheel_factors
# Frames whose wheel motion the consistency gate rejected (slip, a stuck wheel).
int32 wheel_gated
# Of wheel_factors, those added without the gate after a streak of gated frames.
int32 wheel_readmitted
# Frames whose interval the wheel samples did not cover.
int32 wheel_missing

# Frames dropped so far in the current wait for a first pose, because the IMU data has a gap in their scan. Such a
# frame gets one status, with its stamp and the numbers of the frame at 0; the state is the one before it. 0 in every
# other status, and it starts again after a reset and after the first pose.
int32 first_pose_wait_drops

# Age of the frame's estimate when it was handed to the publisher [s]: the node clock (sim time under use_sim_time)
# when the frame paired with this status is handed to the publisher, whatever the publisher sends in that state (in
# LOST at most odom->base), minus the node clock at the receipt of the frame's point cloud. It includes the wait in the
# input queue, which processing_time does not, and not the transport and driver latency before the receipt. It does not
# depend on header.stamp. NaN for a status without a paired frame (reset, dropped while waiting for the first pose,
# unpaired), without a receipt of the frame, while a sim clock reads 0, and when the result would be negative (the
# clock stepped back); always NaN in R1.
float64 pose_age

# Frames the input queue dropped so far because max_queued_frames was reached (R2 node only; 0 when it is 0, and in
# R1). Counted since the node was activated. A dropped frame gets no status of its own, so the count shows in the next
# status: the poses are thinned by this many frames, which is the price of the bound on the latency.
int32 input_backlog_drops

# Frames not published because the IMU data had no gyro sample near their stamp (a gap in the IMU data, or the frame
# was handled more than 30 s behind the newest IMU sample), counted since the publisher was attached (R2: since the
# node was activated). Such a frame gets no pose and no status of its own, so the count shows in the next status of
# any kind.
int32 frames_without_gyro
