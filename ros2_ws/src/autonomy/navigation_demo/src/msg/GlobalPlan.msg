# Atomic execution plan. session_id + plan_id + path are intentionally carried
# in the same DDS sample so a controller can never pair geometry with the wrong
# manager process or plan generation.
uint64 session_id
uint64 plan_id
nav_msgs/Path path
