"""Advisory hybrid localization selection, independent of motor/camera ownership.

Inputs must be observed by the existing sensor owners. The camera scene is
semantic evidence, not localization or permission to move. No side effects.
"""
from types import SimpleNamespace

from rtk_mission import fix_check
from robot_navigation import checked_map, checked_pose, number


def _scene(evidence, now, stopped_since, max_age):
    if not isinstance(evidence, dict):
        return "unknown"
    ts = evidence.get("capture_timestamp")
    ident = evidence.get("capture_id")
    if (not isinstance(ident, str) or not ident or
            not number(ts) or not number(stopped_since) or
            not stopped_since <= ts <= now or now - ts > max_age):
        return "unknown"
    label = evidence.get("scene")
    return label if label in ("indoor", "outdoor", "transition") else "unknown"


class LocalizationSelector:
    """Require stable fresh source evidence while stopped before recommending
    a change. A recommendation never starts/resumes a mission or releases HOLD.
    Caller must provide verified monotonic standstill and actual capture time.
    """
    def __init__(self, heading_qualities, *, scene_max_age_s=90):
        if (not isinstance(heading_qualities, (tuple, list)) or not heading_qualities
                or not all(type(q) is int and 1 <= q <= 99 for q in heading_qualities)):
            raise ValueError("review receiver heading quality codes")
        if not number(scene_max_age_s) or not 10 <= scene_max_age_s <= 120:
            raise ValueError("invalid scene age")
        self.heading_policy = SimpleNamespace(heading_qualities=tuple(heading_qualities),
                                              heading_offset_deg=0)
        self.scene_max_age_s = scene_max_age_s
        self.reset()

    def reset(self):
        self.key = None
        self.latest = None
        self.epochs = set()
        self.first = None
        self.last_time = None

    def observe(self, *, now, gnss, pose=None, grid=None, map_config=None,
                scene=None, current_mode="hold", stationary_confirmed=False,
                stopped_since=None, goal_frame="gps", goal_map_id=None):
        if not number(now):
            raise ValueError("finite observation time required")
        if current_mode not in ("rtk", "rtabmap", "hold"):
            raise ValueError("unknown current mode")
        if goal_frame not in ("gps", "map"):
            raise ValueError("unknown goal coordinate frame")
        gps_good, map_good = False, False
        gps_reason, map_reason = None, None
        try:
            fix_check(gnss, self.heading_policy, now)
            gps_good = True
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            gps_reason = str(exc)
        try:
            # GPS/VO localization, though valid in its own frame, is not RTAB.
            if not isinstance(pose, dict) or not (
                pose.get("source") in ("rtabmap", "rtabmap_rgbd")
                or pose.get("native_session")
            ) or pose.get("source") == "gnss_vo":
                raise ValueError("RTAB-Map pose not available")
            checked_map(grid, now)
            checked_pose(pose, grid, map_config, now)
            map_good = True
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            map_reason = str(exc)

        # Source availability is distinct from compatibility with the saved task.
        map_goal_ready = (map_good and goal_frame == "map" and
                          isinstance(goal_map_id, str) and goal_map_id == grid["map_id"])
        rtk_goal_ready = gps_good and goal_frame == "gps"
        stopped = (stationary_confirmed is True and number(stopped_since)
                   and stopped_since <= now)
        label = _scene(scene, now, stopped_since, self.scene_max_age_s) if stopped else "unknown"
        result = dict(scene=label, rtk_valid=gps_good, rtk_reason=gps_reason,
                      rtabmap_valid=map_good, rtabmap_reason=map_reason,
                      rtk_goal_compatible=rtk_goal_ready,
                      rtabmap_goal_compatible=map_goal_ready,
                      current_mode=current_mode, candidate="hold", recommended_mode="hold",
                      stable_samples=0, handoff_required=False, motion_authorized=False)

        def finish(reason):
            result["reason"] = reason
            return result

        if not stopped:
            self.reset()
            # Do not use an old camera description to change modes in motion.
            valid = rtk_goal_ready if current_mode == "rtk" else (
                map_goal_ready if current_mode == "rtabmap" else False)
            if valid:
                result["recommended_mode"] = current_mode
                return finish("retain_valid_source; stop_before_any_handoff")
            return finish("current_source_unavailable; request_stop_and_reassess")

        if label in ("transition", "unknown"):
            self.reset()
            return finish("scene_uncertain; obtain_fresh_stationary_capture")

        if label == "outdoor" and rtk_goal_ready:
            candidate = "rtk"
        elif map_goal_ready:
            candidate = "rtabmap"
        else:
            self.reset()
            if label == "indoor" and gps_good and goal_frame == "gps":
                return finish("indoor_scene; do_not_assume_good_GNSS_is_indoor_navigation")
            if map_good and not map_goal_ready:
                return finish("map_pose_available_but_goal_frame_not_aligned")
            return finish("no_compatible_verified_localization")

        result["candidate"] = candidate
        if candidate == current_mode:
            self.reset()
            result["recommended_mode"] = candidate
            return finish("retain_valid_source")
        # Separate source samples, not repeated readings of the same observation.
        if candidate == "rtk":
            epoch = (gnss["fix_epoch"], gnss["heading_epoch"])
            seq_ts = min(gnss["fix_ts"], gnss["heading_ts"])
            stream = None
        else:
            epoch = pose["timestamp"]
            seq_ts = epoch
            stream = (pose["map_id"], pose.get("native_session"), pose.get("camera_session"))
        key = (candidate, label, stream, stopped_since, scene["capture_id"],
               goal_frame, goal_map_id, current_mode)
        if (key != self.key or self.last_time is None or now < self.last_time
                or now - self.last_time > 2):
            self.reset()
            self.key = key
        self.last_time = now
        # Samples must have been captured after standstill; don't count buffered data.
        if seq_ts >= stopped_since and (self.latest is None or seq_ts > self.latest):
            distinct = (epoch not in self.epochs if candidate == "rtabmap" else
                        not any(epoch[0] == old[0] or epoch[1] == old[1] for old in self.epochs))
            if distinct:
                self.latest = seq_ts
                if self.first is None:
                    self.first = seq_ts
                # Keep a bounded window; old evidence cannot accumulate indefinitely.
                if seq_ts - self.first > 10:
                    self.epochs.clear()
                    self.first = seq_ts
                self.epochs.add(epoch)
        result["stable_samples"] = len(self.epochs)
        if len(self.epochs) >= 3 and self.latest - self.first >= 1:
            result.update(recommended_mode=candidate, handoff_required=True)
            return finish("stable_candidate; stopped_handoff_requires_local_controller_review")
        return finish("waiting_for_three_distinct_fresh_source_observations")
