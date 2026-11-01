# Copyright (c) 2026 cgw1968acc
# Developed under the direction of cgw1968acc with AI assistance (Claude, Anthropic).
# Design, specifications, road testing and tuning by cgw1968acc.
# Consultant: rav4kumar (Kumar).
# Part of a sunnypilot-based project, distributed under the sunnypilot license (see LICENSE.md and NOTICE).
"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections import deque

import numpy as np

from openpilot.common.realtime import DT_CTRL

# Stop-gap close. Owner 2026-10-14 evening (route 0000015c, true GPS time 19:35:40): the stop behind a stopped lead
# ended 5.5 m out (radar dRel; the plan itself aimed at ~5.4 m), and most stops that evening ended 4.3-6.4 m out.
# Owner: "I do not want the car to stop and then creep forward a second time. The system should predict that it will
# stop beyond 3.5 m, not let the car stop completely, and keep creeping" up to 3-3.5 m; "keep the speed steady, do not
# over-release so it goes fast-slow-fast"; and (owner's end-force rule) all force modulation happens above 2 km/h, below
# it only a linear taper to -0.30 at 0 km/h (end_force_limit.py, the last stage, does that for every stop).
# That is step 5 of the owner's braking principle (released too little, would stop too far -> release more).
# So: below V_MAX, behind a stopped lead, once the predicted stop gap is beyond GAP_TRIGGER even with the WEAKER of
# the request and the delivered decel (capped at B_PRED_MAX: the end of a stop is lighter than its middle), the request
# becomes the constant decel that ends at the target point, recomputed every frame from the filtered speed and radar
# distance: b = v^2 / 2(d - GAP_TARGET - TAPER_ROLL). It is self-correcting without any integrator - if the car slows
# too much b falls and it rolls on (never stops short, never a second launch), if it rolls too fast b rises - so the
# speed only falls, steadily, to the target. The request for b includes what the hybrid's creep torque eats at low
# speed (CREEP_*), corrected by a proportional decel feedback. The change into it and every change after is rate limited (FIRM_RATE / RELEASE_RATE, linear, no
# bite). It hands back to the plain request (at RETURN_RATE) when the lead moves, the radar lead drops or jumps, the plan
# stops braking, or the stop can no longer be made lightly (b > B_MAX and firmer than the plan). Only actuators.accel is
# shaped (same rule as stop_gap_hold).
# tncr (Corolla Cross) 2026-10-15. Route 00000069 00:40:20.7 (stopped lead, plan a steady -1.05 at 10 km/h, 8.9 m):
# it predicted 4.1 m and eased the request -1.06 -> -0.58 in 0.4 s; the Cross brake fell 1120 -> 280 N, decel
# -1.1 -> -0.3, then it handed back and the stop finished firmer (2280 N, -1.37 at 5 km/h), ending 2.9 m. Owner: "around
# 10-5 km/h the brake feels slightly released - I want a linear deceleration there". Route 0000006a 00:48:24 (11 km/h,
# plan a steady -0.46..-0.54): the request pumped -0.28 <-> -0.46 every ~0.5 s and the brake 120 <-> 600 N - the decel
# feedback K_A against the Cross brake lag (the car followed each swing: -0.28 -> ~120 N, -0.46 -> ~600 N).
# Owner 2026-10-15 chose the fixed version (option B) on tncr: (1) the decel feedback may only firm up, and only when the
# stop would end too close; when it would end too far the present force is HELD (owner: hold it longer, neither release
# nor keep adding brake) and only eased - slowly - while holding would still end clearly too far; (2) it eases at most
# RELEASE_RATE 0.3 m/s^3 (was 1.0), a slow straight line; (3) above V_FLOOR it never asks for less than B_FLOOR of decel unless the plan itself is lighter
# (no coasting). Below V_FLOOR the end-force line (end_force_limit) takes it to -0.35.
# tnpb3 (Altis) 2026-10-17: the same pumping on route 00000160 05:52:09 (35 km/h to a stationary lead, stopped 3.03 m,
# owner bookmark 1 'at the end it still lets go a little'): at 12 -> 10.7 km/h the f908530 law predicted a stop beyond
# 4 m and eased -0.89 -> -0.46 (brake 720 -> 0 N, decel -0.9 -> -0.17), firmed back to -0.80 within 0.5 s, the two-sided
# decel feedback eased 1600 -> 1080 N from 5.4 to 2.6 km/h and then firmed again -0.56 -> -0.66 at 2.6 -> 2.1 km/h
# just before the end line. So the Altis takes the tncr law as well, with its own end (-0.30) and one addition: the
# HANDOVER_V blend below (the Cross relies on its end-force ceiling table there, which the Altis does not have).
ENABLED = True
B_FLOOR = 0.25             # m/s^2: above V_FLOOR never ask for less decel than this, unless the plan itself is lighter
                           # (tncr: no coasting). 0.3 (mapped with the creep offset) -> 0.25 plain 2026-10-31: the mid phase
                           # picks one decel that ends at the target and the end keeps it; >= 0.25 keeps the time below
                           # 3 km/h at ~3 s (owner: far stops 3-3.5 m, crawl <= 3 s, never slow down and speed up again)
V_FLOOR = 2.0 / 3.6        # m/s
V_MAX = 18.0 / 3.6         # m/s: tncr 12 -> 30 -> 18 km/h. 30 (owner 10-15: ease above 20 km/h) backfired on route 0000006b
                           # (2026-10-15 true 09:09:10 / 09:15:17, from 50 km/h, owner 1 bookmark each): taking over at 30 km/h with
                           # 37 m left, the constant-decel prediction saw the stop 13 m short and eased -1.36 -> -0.95 below a plan
                           # that would have eased by itself; the car slid (-0.6..-0.75), then firmed to -1.5 at 7-2 km/h (aEgo
                           # -1.6..-1.7) and stopped 2.8-2.9 m out. The 3-bookmark stops that day all began it at <= 17.5 km/h.
LEAD_V_MAX = 1.0           # m/s: lead treated as stopping (0.5 -> 1.0 2026-10-31, with LEAD_B below: route 178 09:02 and
                           # 173 10:33 - the lead crept to its stop and the law only took over at 2.5-4.8 km/h, too late
                           # to choose the mid-phase force)
LEAD_B = 1.0               # m/s^2: a slowly moving lead is taken where it will stop: dRel + vLead^2 / 2 LEAD_B
GAP_TRIGGER = 3.5          # m (radar dRel): predicted stop beyond this -> close the gap (tncr 4.0 -> 3.5, owner 10-15:
                           # ideal 3-3.5 m, beyond 3.5 ease slowly / creep-adjust)
GAP_TARGET = 3.1           # m: aim of the final stop (owner: 3-3.5 m; the sim ends ~0.2 m beyond it)
TAPER_ROLL = 0.25          # m: the 2 -> 0 km/h taper to -0.30 (end_force_limit) rolls a little further: aim short of it
B_MIN = 0.3                # m/s^2: floor of the decel used in the prediction
B_PRED_MAX = 0.9           # m/s^2: and its cap (route 00000159 09:14:41: -1.14 at 12 km/h and 9.3 m predicted 4.4 m,
                           # the stop ended 2.8 m)
HARD_ACCEL = -2.0          # m/s^2: never during a hard brake (route 00000159 08:58:18, -3.5 at 6.7 km/h)
BRAKING_T = 0.5            # s: braking (request < 0) for this long before it may act (not right after engaging)
B_MAX = 0.8                # m/s^2: firmest decel it asks for by itself (at <= 12 km/h; see B_HI_V)
# tncr 10-15: to ease ABOVE 20 km/h (owner) the prediction cap and the firmest own decel rise with speed - route
# 00000069 at 20 km/h / 21.5 m had the plan at -1.31 (the plan alone would end ~8 m out) and needed ~0.96: with 0.9 / 0.8
# it never acted there and only eased at 10 km/h
B_HI_V = [12.0 / 3.6, 20.0 / 3.6]  # m/s
B_PRED_MAX_V = [0.9, 1.5]  # m/s^2: prediction cap by speed
B_MAX_V = [0.8, 1.5]       # m/s^2: firmest own decel by speed
ROOM_MIN = 0.1             # m
K_A = 1.0                  # (m/s^2)/(m/s^2): decel feedback - tncr: FIRMER ONLY (two-sided it pumped against the Cross
                           # brake lag; one-sided it still makes up for creep torque the mapping underestimates)
ROOM_END = 0.4             # m: this close to the target point ...
V_END = 0.7 / 3.6          # m/s: ... or this slow, the request is at least END_ACCEL - the owner's end of a stop
END_ACCEL = -0.30          # m/s^2: the Altis end of a stop (owner 2026-10-14 rule; Cross -0.34 on tncr)
D_FILTER_T = 0.3           # s: radar distance filter
V_FILTER_T = 0.3           # s: speed filter
# request for a decel at low speed: the request is taken as the decel. The creep offset this law used to add (0.27 at
# 3 km/h, gain 1.2) is already added by the Toyota carcontroller (brake_onset LOW_EXTRA 0.15-0.25 at 4-8 km/h); measured
# on routes 173-178 the car then delivers the request within -0.07..+0.08 below 5 km/h, so adding it here as well
# braked the end of every far stop to -0.45..-0.6 where -0.2..-0.3 was needed (2026-10-31).
HOLD_BAND = 0.15           # m: tncr - the present force is held while the stop ends within GAP_TARGET + TAPER_ROLL and
                           # this much beyond it (3.35-3.5 m; owner 10-15: beyond 3.5 m ease slowly / creep-adjust)
RELEASE_RATE = 0.6         # m/s^3: lighter (0.3 -> 0.6 2026-10-31: at 0.3 the ease took ~2 s and the car was below 3 km/h
                           # before it could roll on - long crawl). (owner: linear release; tncr 1.0 -> 0.3, no release feel at 10-5 km/h). Owner 10-15
                           # "very slow easing is fine, but do it above 20 km/h, not at the end": done by starting at
                           # V_MAX 30 km/h; a slower rate below 10 km/h (0.15/0.2) only ended late triggers farther (sim)
FIRM_RATE = 1.0            # m/s^3: firmer (no bite)
RETURN_RATE = 1.5          # m/s^3: back to a LIGHTER plain request after a hand-back
# back to a FIRMER plain request: faster the firmer the plan (tncr 10-15, owner asked for a sudden-brake check). Sim: B
# eased from 28 km/h, then a car cuts in 8 m ahead at 8 km/h and brakes -6: returning at 1.5 m/s^3 ended 1.88 m from it
# with a -3.34 peak, plan alone 2.71 m / -2.21; 5 m/s^3 gave 2.67 m / -2.72. A mild re-firm (plan ~-1) stays gentle.
RETURN_FIRM_A = [-2.5, -1.0]   # m/s^2: plan request
RETURN_FIRM_RATE = [5.0, 2.0]  # m/s^3
# ... but never a bite, even in an emergency (owner 10-15, supreme principle: "even when the lead brakes hard, the first
# brake must be light, then build linearly as needed"): the firming starts at RETURN_FIRM_START and the rate itself grows
# linearly to the value above over RETURN_FIRM_RAMP_T
RETURN_FIRM_START = 1.0        # m/s^3
RETURN_FIRM_RAMP_T = 0.3       # s
# Altis hand-over (tnpb3 2026-10-17): from HANDOVER_V[1] down to HANDOVER_V[0] the shaped request blends linearly back
# into the plain request (the stopping controller's end curve, -0.65 at 5 km/h -> -0.30 at 0) whenever that is lighter.
# Without it the firmer-only law holds its own b_max (-0.84, ~1500 N) down to 2 km/h and the whole release to -0.30
# falls into the last 0.6 s (open-loop replay of 00000160 05:52:09: -0.84 at 2.1 km/h). Same shape as stop_gap_hold's
# END_BP blend (owner-accepted). Replay with it: -0.82 at 4.7 km/h -> -0.70 at 2.6 -> -0.61 at 2.1 -> the end line.
# It only applies while stopping on the plain request would still end at HANDOVER_GAP_MIN or beyond (a very light
# plain request such as the creep-follow -0.24 would otherwise roll the car into the lead).
HANDOVER_V = [2.0 / 3.6, 7.0 / 3.6]  # m/s
HANDOVER_W = [0.0, 1.0]              # weight of the law's own output
HANDOVER_GAP_MIN = GAP_TARGET - TAPER_ROLL  # m: the plain request must still end at least here (what the law itself
                                            # delivers: it aims GAP_TARGET + TAPER_ROLL and the taper rolls ~0.25 m); near the
                                            # end a -0.30 request hardly decelerates the crawling hybrid, so GAP_TARGET itself
                                            # would make the guard fire on every normal end (replay of 00000160 05:52:08.3)
HANDOVER_RATE = 2.0        # m/s^3: the hand-over blend may get lighter this fast (it used to step ~0.1 in one frame when the
                           # guard released it, 2026-10-31 sim of 00000174 11:44)
# Altis creep-speed stops (tnpb3 2026-11-01, route 0000017a 14:05:19 / 14:05:51, owner bookmark 1: engaged at ~6 km/h
# 8.4-9.8 m behind a stopped lead, request -0.25, stopped 5.9 m out). Below ~6-7 km/h the hybrid does not grade a light
# brake: a request lighter than ~-0.18 keeps creeping (aEgo -0.02..+0.1), anything firmer cuts creep and adds friction
# so the car decelerates ~0.4-0.6 (-0.20 -> -0.39..-0.42, -0.25 -> -0.43..-0.51, -0.30 -> -0.40..-0.57 at 1-5 km/h,
# routes 176-17a). The stop distance is then set by WHEN the brake comes on, not by how much is asked, and a decel
# that would end too far can no longer be eased (easing lets the creep torque push the car on again: 14:20:15, -0.28
# at 1 km/h -> +0.35, rolled 3.0 -> 2.5 m). So on a creep-speed stop (taken over below LOW_V without having come down
# from a higher speed) the law, below WAIT_V, waits at the firmest request that only holds the speed (aEgo feedback;
# that request is learned: still speeding up -> a little firmer, the brake coming on -> step back) until braking now -
# at the decel this car really delivers to a light brake there (b_low, learned from the stops before) after LOW_LAT_T
# - ends at the target; then it brakes and stays braked (>= B_FLOOR) to the stop, firming beyond the light brake only
# when the raw speed and distance need clearly more (COMMIT_MARGIN). Speed only falls; one decel. A stop braked down
# from a higher speed keeps its one smooth decel (closed-loop sim of 173 10:33: waiting there released -0.63 -> 0 at
# 3.8 km/h). Closed-loop sim with the creep cut modelled: 14:05:19 5.9 -> 3.14-3.29 m, 14:05:51 5.9 -> 3.15-3.62 m,
# 173 10:40 4.4 -> 3.3 m, crawl below 3 km/h 1.0-1.3 s; all other stops of routes 172-17a unchanged.
LOW_V = 7.0 / 3.6           # m/s: creep-speed stop when it takes over below this ...
LOW_RECENT_V = 9.0 / 3.6    # m/s: ... and the speed stayed below this over the last LOW_RECENT_T (queue creeping)
LOW_RECENT_T = 3.0          # s
WAIT_V = 6.0 / 3.6          # m/s: wait only below this (where a light brake surely cuts creep)
B_LOW0 = 0.65               # m/s^2: delivered decel of a light brake below LOW_V before one is measured (a little firm on
                            # purpose: braking later can still be firmed, braking too early cannot be eased)
B_LOW_LIM = [0.3, 0.8]      # m/s^2
B_LOW_T = 1.5               # s: learning filter
LOW_LAT_T = 0.5             # s: request -> delivered decel (delay + Toyota onset + creep cut)
CREEP_AIM = 3.30            # m: brake point aim (3.25 ended 14:05:19 at 2.85 m, 3.35 ended 173 10:40 at 3.56 m in the sim)
COMMIT_MARGIN = 0.1         # m/s^2: firm beyond the light brake only when this much more decel is needed
WAIT_REQ = [-0.18, 0.0]     # m/s^2: wait request range (start of the learned firmest wait request, lightest)
WAIT_MIN_LIM = [-0.26, -0.10]
WAIT_MIN_RATE = 0.3         # m/s^3: how fast the firmest wait request is searched
WAIT_UP_A = 0.02            # m/s^2: still speeding up at the limit -> search firmer
WAIT_LATCH_A = -0.08        # m/s^2: decelerating at the limit -> the brake came on: step back WAIT_BACK, stop searching
WAIT_BACK = 0.03            # m/s^2
WAIT_A = -0.03              # m/s^2: aEgo aimed at while waiting (keep the speed, never speed up)
WAIT_K = 2.0                # 1/s: wait request change per (m/s^2) of aEgo error
JUMP_D = 1.0               # m: a dRel step this large in one frame = a different / flickering lead
LEAD_LOST_T = 0.3          # s


def decel_request(b: float, v_ego: float) -> float:
  return -b


def decel_from_request(req: float, v_ego: float) -> float:
  return -req




class StopGapClose:
  def __init__(self):
    self.b_low = B_LOW0             # learned over the drive
    self.wait_min = WAIT_REQ[0]     # learned over the drive
    self.v_hist = deque(maxlen=int(LOW_RECENT_T / DT_CTRL))
    self.reset()

  def reset(self):
    self.active = False
    self.out = None          # shaped output while active / returning
    self.b_max = B_MAX
    self.return_t = 0.0      # time spent firming back toward the plan
    self.hand = None         # Altis hand-over output while blending (None = the law's own output)
    self.braking_t = 0.0
    self.lost_t = 0.0
    self.last_d = None
    self.v_f = None
    self.d_f = None
    self.a_f = None
    self.creep_stop = False  # creep-speed stop (see LOW_V)
    self.waiting = False
    self.committed = False   # creep-speed stop: braked, and stays braked to the stop
    self.wait_req = 0.0
    self.wait_frozen = False
    self.learn_t = 0.0

  def _hand_over(self, accel: float, v_ego: float) -> float:
    """Altis hand-over (HANDOVER_V): the shaped output blends into a LIGHTER plain request from 7 to 2 km/h, but only
    while stopping on that plain request would still end at HANDOVER_GAP_MIN or beyond (owner: released too much / too
    close -> hold at once); when it would not, the output goes back toward the law's own value at FIRM_RATE, no step"""
    prev = self.hand
    self.hand = None
    if accel <= self.out:
      return self.out
    b_plain = decel_from_request(accel, v_ego)
    if b_plain <= 0.0 or self.d_f - self.v_f ** 2 / (2.0 * b_plain) < HANDOVER_GAP_MIN:
      if prev is None or prev <= self.out:
        return self.out
      self.hand = max(self.out, prev - FIRM_RATE * DT_CTRL)
      return self.hand
    w = float(np.interp(v_ego, HANDOVER_V, HANDOVER_W))
    self.hand = w * self.out + (1.0 - w) * accel
    if prev is not None:  # coming back from the guard: no step lighter
      self.hand = min(self.hand, prev + HANDOVER_RATE * DT_CTRL)
    elif self.hand > self.out:
      self.hand = min(self.hand, self.out + HANDOVER_RATE * DT_CTRL)
    return self.hand

  def _wait(self) -> float:
    """creep-speed stop, before the brake point: the firmest request that only holds the speed (see LOW_V)"""
    if not self.waiting:
      self.waiting = True
      self.wait_req = float(np.clip(self.out, self.wait_min, WAIT_REQ[1]))
    at_limit = self.wait_req <= self.wait_min + 0.005
    if at_limit and not self.wait_frozen:
      if self.a_f > WAIT_UP_A:     # still speeding up: a little firmer is allowed
        self.wait_min = max(self.wait_min - WAIT_MIN_RATE * DT_CTRL, WAIT_MIN_LIM[0])
      elif self.a_f < WAIT_LATCH_A:  # the brake came on: step back, stop searching for this stop
        self.wait_min = min(self.wait_min + WAIT_BACK, WAIT_MIN_LIM[1])
        self.wait_frozen = True
    self.wait_req = float(np.clip(self.wait_req - WAIT_K * (self.a_f - WAIT_A) * DT_CTRL, self.wait_min, WAIT_REQ[1]))
    self.out = float(np.clip(self.wait_req, self.out - FIRM_RATE * DT_CTRL, self.out + RELEASE_RATE * DT_CTRL))
    return self.out

  def _learn_b_low(self, v_ego: float, a_ego: float):
    """the decel this car delivers to a light brake at creep speed, for the next creep-speed stop"""
    if 1.5 / 3.6 < v_ego < 6.0 / 3.6 and -0.4 < self.out < -0.18:
      self.learn_t += DT_CTRL
      if self.learn_t > 0.6:
        self.b_low = float(np.clip(self.b_low + (-a_ego - self.b_low) * DT_CTRL / B_LOW_T, B_LOW_LIM[0], B_LOW_LIM[1]))

  def _hand_back(self):
    self.active, self.v_f, self.d_f, self.a_f = False, None, None, None
    self.creep_stop = self.waiting = self.committed = False
    self.return_t = 0.0

  def update(self, accel: float, v_ego: float, a_ego: float, standstill: bool, lead, long_active: bool) -> float:
    self.v_hist.append(v_ego)  # also while not engaged: the owner often creeps up by hand and engages
    if not ENABLED or not long_active or standstill:
      self.reset()
      return accel

    self.braking_t = self.braking_t + DT_CTRL if accel < 0.0 else 0.0
    present = bool(lead.present)
    self.lost_t = 0.0 if present else self.lost_t + DT_CTRL
    d = lead.dRel + max(lead.vLead, 0.0) ** 2 / (2.0 * LEAD_B) if present else None
    jumped = d is not None and self.last_d is not None and abs(d - self.last_d) > JUMP_D
    if d is not None:
      self.last_d = d

    if self.active:
      if self.lost_t > LEAD_LOST_T or jumped or (present and lead.vLead >= LEAD_V_MAX) or accel >= 0.0:
        self._hand_back()
    else:
      creep = v_ego < LOW_V and max(self.v_hist) < LOW_RECENT_V
      if present and lead.vLead < LEAD_V_MAX and not jumped and v_ego <= V_MAX and accel > HARD_ACCEL and \
         (self.braking_t >= BRAKING_T or (creep and accel < 0.0)):
        b = float(np.clip(min(-accel, -a_ego), B_MIN, np.interp(v_ego, B_HI_V, B_PRED_MAX_V)))
        lat = 0.0
        if creep:  # the light brake will deliver b_low, after LOW_LAT_T
          b, lat = max(b, self.b_low), v_ego * LOW_LAT_T
        if d - v_ego ** 2 / (2.0 * b) - lat > GAP_TRIGGER:
          self.active = True
          self.creep_stop = creep
          # re-taking over while still returning to the plain request: carry on from where the output is, no step
          self.out = accel if self.out is None else self.out
          # the firmest own decel is fixed at the speed it took over: dropping it with the speed would hand a stop it eased
          # at 25 km/h back to a firmer plan at 11 km/h (open-loop replay of route 00000069)
          self.b_max = float(np.interp(v_ego, B_HI_V, B_MAX_V))

    if self.active:
      self.v_f = v_ego if self.v_f is None else self.v_f + (v_ego - self.v_f) * DT_CTRL / V_FILTER_T
      self.d_f = self.last_d if self.d_f is None else self.d_f + (self.last_d - self.d_f) * DT_CTRL / D_FILTER_T
      b = self.v_f ** 2 / (2.0 * max(self.d_f - GAP_TARGET - TAPER_ROLL, ROOM_MIN))
      self.a_f = a_ego if self.a_f is None else self.a_f + (a_ego - self.a_f) * DT_CTRL / V_FILTER_T
      # tncr, owner 2026-10-15: "when the gap is too large, do not release and do not keep adding brake - HOLD the
      # current force longer; only adding brake can itself end the stop too far". Three zones by where the car would
      # stop with the decel the present command asks for (b_out, the inverse of decel_request - not the measured decel,
      # which lags and would make easing feed on itself): b is the decel that ends at GAP_TARGET (+ the taper roll),
      # b_far the one that ends HOLD_BAND beyond that.
      b_out = decel_from_request(self.out, v_ego)
      b_far = self.v_f ** 2 / (2.0 * max(self.d_f - GAP_TARGET - TAPER_ROLL - HOLD_BAND, ROOM_MIN))
      # firm toward b; decelerating less than b firms more (proportional decel feedback, firmer only - two-sided it
      # pumped against the Cross brake lag)
      firm = decel_request(b, v_ego) + K_A * min(-b - self.a_f, 0.0)
      if b_out < b:
        target = firm                               # would end too close: firm up
      elif b_out <= b_far:
        target = min(self.out, firm)                # ends within 3.35-3.8 m: hold the present force (firmer only if the
                                                    # car is not decelerating as asked)
      else:
        target = max(decel_request(b_far, v_ego), self.out - RELEASE_RATE * DT_CTRL)  # clearly too far even holding:
                                                    # ease slowly, only down to the edge of the hold band
      if self.creep_stop and not self.committed and v_ego < WAIT_V:
        # the delay includes the ramp from the present wait request to the light brake (FIRM_RATE)
        lat_t = LOW_LAT_T + max(self.out + B_FLOOR, 0.0) / FIRM_RATE
        if self.last_d - v_ego ** 2 / (2.0 * self.b_low) - v_ego * lat_t > CREEP_AIM:
          return self._wait()
        self.committed, self.waiting = True, False
      if self.committed:
        self._learn_b_low(v_ego, a_ego)
        # a light brake already delivers b_low here: ask beyond it only when clearly needed (raw speed and distance - the
        # filters lag while the brake comes on and over-firmed it in the sim; no decel feedback: the creep cut lags)
        b_raw = v_ego ** 2 / (2.0 * max(self.last_d - CREEP_AIM, ROOM_MIN))
        b_ask = B_FLOOR if b_raw <= self.b_low + COMMIT_MARGIN else b_raw - (self.b_low - B_FLOOR)
        target = decel_request(max(b_ask, B_FLOOR), v_ego)  # braked to the stop, never released into creep
      b_max = self.b_max
      if b > b_max and accel < target:  # can no longer be done lightly and the plan brakes firmer: it takes over
        self._hand_back()
      else:
        target = min(max(target, decel_request(b_max, v_ego)), 0.0)
        if self.d_f - GAP_TARGET < ROOM_END or self.v_f < V_END:  # the stop itself: at least the owner's end -0.35
          target = min(target, END_ACCEL)
        if v_ego > V_FLOOR:  # tncr: never a coast above 2 km/h
          target = min(target, max(accel, decel_request(B_FLOOR, v_ego)))
        self.out = float(np.clip(target, self.out - FIRM_RATE * DT_CTRL, self.out + RELEASE_RATE * DT_CTRL))
        return self.out if self.committed else self._hand_over(accel, v_ego)

    if self.out is not None:            # returning to the plain request after a hand-back
      self.return_t = self.return_t + DT_CTRL if accel < self.out else 0.0
      firm_rate = float(np.interp(accel, RETURN_FIRM_A, RETURN_FIRM_RATE))
      firm_rate = RETURN_FIRM_START + (firm_rate - RETURN_FIRM_START) * min(self.return_t / RETURN_FIRM_RAMP_T, 1.0)
      self.out = float(np.clip(accel, self.out - firm_rate * DT_CTRL, self.out + RETURN_RATE * DT_CTRL))
      if abs(self.out - accel) < 1e-3:
        self.out = None
        return accel
      return self.out
    return accel
