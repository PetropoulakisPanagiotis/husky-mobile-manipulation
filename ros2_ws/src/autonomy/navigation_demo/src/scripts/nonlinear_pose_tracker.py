#!/usr/bin/env python3
"""Run nonlinear pose tracking through the common Navigation Controller."""
from functools import partial

from adaptive_pure_pursuit import AdaptivePurePursuitNode, main as run_controller
from nonlinear_pose_tracker_core import (
    NonlinearPoseTrackingConfig, NonlinearPoseTrackingCore,
)


class NonlinearPoseTrackerNode(AdaptivePurePursuitNode):
    # Same ROS interface, safety filters, grid checks and RViz panel
    # as original APP, so exactly one should be launched at a time.
    CONFIG_CLASS = NonlinearPoseTrackingConfig
    CORE_CLASS = NonlinearPoseTrackingCore
    BACKEND_ID = "nonlinear_pose"


main = partial(run_controller, node_class=NonlinearPoseTrackerNode)

if __name__ == '__main__':
    main()
