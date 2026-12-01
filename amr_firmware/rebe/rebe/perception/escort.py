"""
Escort (person walking beside the vehicle).

The AMR has a physical emergency button on each side, so during tests a person walks
next to the car. The LiDAR sees that person continuously; treated as a static obstacle
it would block every path and leave the car stopped forever, since it cannot drive
around someone who walks with it. This module separates such detections:

    escort band (body frame, each allowed side):
        -l_rear - behind  <=  x  <=  l_front + ahead
        w/2 + gap_min     <= |y| <=  w/2 + gap_max
        not a cone, LiDAR extent <= max_extent

  * escort  -> not mapped, no STOP; gives a lateral CONSTRAINT: no lane change that
               moves the body toward that side by more than (gap - lane_change_margin)
  * an escort that is too close for the current maneuver (inner side of a turn with
    gap < turn_inner_min_gap, outer side with gap < turn_outer_min_gap) or on a side
    that is not allowed -> TRANSIENT obstacle for this planning tick only (normal
    collision logic: the car stops), still not mapped (no ghosts of a walking person)
  * anything outside the band (e.g. the person steps in front) -> normal object
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..config import EscortParams, VehicleParams
from .types import CONE, FusedObject


@dataclass
class EscortObservation:
    side: str                 # "left" | "right"
    x: float                  # body frame [m]
    y: float
    gap: float                # free distance between the body side and the person [m]
    t: float


@dataclass
class EscortStatus:
    present: dict = field(default_factory=lambda: {"left": False, "right": False})
    gap: dict = field(default_factory=lambda: {"left": np.inf, "right": np.inf})
    last_seen: dict = field(default_factory=lambda: {"left": -np.inf, "right": -np.inf})


class EscortFilter:
    def __init__(self, params: EscortParams, vehicle: VehicleParams):
        self.p = params
        self.veh = vehicle
        self.status = EscortStatus()
        self.last: list[EscortObservation] = []
        # body-frame track of the escort on each side: (x, y, t)
        self.track: dict = {"left": None, "right": None}
        self.track_gate = 0.7          # [m] a detection this close to the track is the escort

    def in_band(self, x: float, y: float):
        """Returns the side ('left'/'right') if body point (x, y) is in an escort band."""
        p, v = self.p, self.veh
        if not (-v.l_rear - p.behind <= x <= v.l_front + p.ahead):
            return None
        g = abs(y) - 0.5 * v.width
        if p.gap_min <= g <= p.gap_max:
            return "left" if y > 0 else "right"
        return None

    def split(self, objects: list[FusedObject], t: float, turn_direction: int = 0, is_known=None):
        """
        objects: fused detections in the body frame.
        turn_direction: +1 / -1 while a turn routine runs (left / right), else 0.
        Returns (others, escorts, transient) where ``others`` go to the static map,
        ``escorts`` are allowed escort observations and ``transient`` are escort-band
        detections that must be treated as obstacles right now.
        is_known(o) -> True if the detection matches an object already in the static map
        (a box we are driving past stays fixed on the ground; the escort moves with us).
        """
        p = self.p
        if not p.enabled:
            return list(objects), [], []
        others, escorts, transient = [], [], []
        inner = {1: "left", -1: "right"}.get(turn_direction)
        for o in objects:
            side = None
            if o.kind != CONE and 2.0 * o.radius <= p.max_extent:
                side = self.in_band(o.x, o.y)
                if side is not None:
                    # the escort keeps its place relative to the car; a static object we
                    # drive past is already in the map and slides backwards in the body frame
                    tr = self.track[side]
                    near_track = (tr is not None and t - tr[2] <= p.hold_time and
                                  np.hypot(o.x - tr[0], o.y - tr[1]) < self.track_gate)
                    if not near_track and is_known is not None and is_known(o):
                        side = None
            if side is None:
                others.append(o)
                continue
            gap = abs(o.y) - 0.5 * self.veh.width - o.radius
            obs = EscortObservation(side, o.x, o.y, gap, t)
            allowed = side in p.sides
            if turn_direction:
                need = p.turn_inner_min_gap if side == inner else p.turn_outer_min_gap
                allowed = allowed and gap >= need
            (escorts if allowed else transient).append(obs)
        self._update_status(escorts, t)
        self.last = escorts
        return others, escorts, transient

    def _update_status(self, escorts, t):
        st = self.status
        for side in ("left", "right"):
            mine = [e for e in escorts if e.side == side]
            if mine:
                tr = self.track[side]
                ref = (tr[0], tr[1]) if tr is not None else (0.5 * self.veh.l_front, 0.0)
                e = min(mine, key=lambda e: np.hypot(e.x - ref[0], e.y - ref[1]))
                if tr is None or t - tr[2] > self.p.hold_time:
                    self.track[side] = (e.x, e.y, t)
                else:                                   # light smoothing
                    self.track[side] = (0.7 * tr[0] + 0.3 * e.x, 0.7 * tr[1] + 0.3 * e.y, t)
                st.last_seen[side] = t
                st.gap[side] = min(e.gap for e in mine)
            if t - st.last_seen[side] > self.p.hold_time:
                st.gap[side] = np.inf
            st.present[side] = t - st.last_seen[side] <= self.p.hold_time

    def constraints(self) -> dict:
        """{'left': max lateral shift toward the left, 'right': ... } (inf = unconstrained)."""
        out = {}
        for side in ("left", "right"):
            g = self.status.gap[side] if self.status.present[side] else np.inf
            out[side] = max(g - self.p.lane_change_margin, self.p.shift_tolerance)
        return out

    def any_present(self) -> bool:
        return self.status.present["left"] or self.status.present["right"]
