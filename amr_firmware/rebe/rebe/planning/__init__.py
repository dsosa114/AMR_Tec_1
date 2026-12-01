"""Module 4 — Path planning: quintic lane changes, 5-candidate lattice, collision, behavior/safety FSM."""
from .behavior import BehaviorFSM, BehaviorOutput, State
from .collision import CollisionResult, Footprint, check_corridor, check_objects
from .lattice import Candidate, LatticePlanner, Plan, WorldView
from .turn import (CornerContext, CornerDetector, CornerEstimate, TurnCandidate, TurnDesigner,
                   TurnRoutine)
from .quintic import QuinticProfile, min_lane_change_length, trajectory_curvature

__all__ = [
    "BehaviorFSM", "BehaviorOutput", "State", "Footprint", "CollisionResult", "check_objects",
    "check_corridor", "Candidate", "LatticePlanner", "Plan", "WorldView", "QuinticProfile",
    "min_lane_change_length", "trajectory_curvature", "CornerContext", "CornerDetector",
    "CornerEstimate", "TurnCandidate", "TurnDesigner", "TurnRoutine",
]
