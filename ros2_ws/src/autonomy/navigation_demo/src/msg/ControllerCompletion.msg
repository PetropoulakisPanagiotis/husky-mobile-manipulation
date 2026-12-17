# Controller completion feedback correlated to the exact manager session and
# GlobalPlan sample. session_id=0/plan_id=0 are reserved for no active plan.
uint64 session_id
uint64 plan_id
bool goal_reached

# Final estimated pose error at the successful controller decision.
# final_error_valid=false for non-success events; numeric fields are NaN then.
# The XY error is a nonnegative Euclidean distance in the active plan frame.
# Yaw error is signed, normalized to [-pi, pi), in radians (goal - robot).
# Do not treat this estimate as independent ground-truth accuracy.
bool final_error_valid
float64 xy_error_m
float64 yaw_error_rad
