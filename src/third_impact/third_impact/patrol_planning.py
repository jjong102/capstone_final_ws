"""Reachable patrol goals and cancellable, bounded Nav2 planning preflight."""
import json
import math
import time
import numpy as np
from scipy.ndimage import label
from nav2_msgs.action import ComputePathToPose
from action_msgs.msg import GoalStatus
from std_msgs.msg import String
from .core import relative, wrap
from .editor import yaw
from .patrol_control import patrol_path_heading, DEPARTURE_TURN_TOLERANCE


def costmap_component(msg, pose):
    """Known traversable cells only; 253/254 and unknown 255 are not targets."""
    info = msg.metadata
    cells = np.asarray(msg.data).reshape(info.size_y, info.size_x)
    origin = [info.origin.position.x, info.origin.position.y, yaw(info.origin.orientation)]
    p = relative(origin, pose)
    x, y = math.floor(p[0]/info.resolution), math.floor(p[1]/info.resolution)
    connected, _ = label(cells < 253)  # Four-connected, no diagonal corner cutting.
    if not (0 <= x < info.size_x and 0 <= y < info.size_y) or connected[y, x] == 0:
        return np.zeros(cells.shape, dtype=bool)
    return connected == connected[y, x]


class PatrolPlanning:
    def record_patrol_timing(self, stage, started, **details):
        publisher = getattr(self, 'patrol_timing_pub', None)
        if publisher is None:
            return
        now = time.monotonic()
        publisher.publish(String(data=json.dumps(dict(
            time=time.time(), stage=stage, elapsed_ms=(now-started)*1000.,
            map_revision=getattr(self, 'planning_map_revision', 0), **details))))

    def init_patrol_planning(self):
        self.patrol_costmap = None
        self.patrol_costmap_stamp = 0.
        self.patrol_plan_job = None
        self.patrol_rejected = []

    @staticmethod
    def points_in_frame(points, frame):
        delta = points - frame[:2]
        c, s = math.cos(frame[2]), math.sin(frame[2])
        return np.column_stack((c*delta[:, 0]+s*delta[:, 1], -s*delta[:, 0]+c*delta[:, 1]))

    def patrol_candidate_points(self, resolution, base, margin):
        boundary, exclusion = self.data['boundary'], self.data['rectangle']
        key = (tuple(base), resolution,
               tuple(boundary), tuple(exclusion), margin)
        cache = getattr(self, '_patrol_candidate_cache', None)
        if cache is not None and cache[0] is self.candidates and cache[1] == key:
            return cache[2]
        x, y = ((self.candidates[:, ::-1]+.5)*resolution).T
        c, s = math.cos(base[2]), math.sin(base[2])
        points = np.column_stack((base[0]+c*x-s*y, base[1]+s*x+c*y))
        local = PatrolPlanning.points_in_frame(points, boundary)
        inside = np.all(np.abs(local)+margin <= np.asarray(boundary[3:])/2., axis=1)
        local = PatrolPlanning.points_in_frame(points, exclusion)
        edge = np.maximum(np.abs(local)-np.asarray(exclusion[3:])/2., 0.)
        points = points[inside & (np.sum(edge**2, axis=1) > margin**2)]
        self._patrol_candidate_cache = self.candidates, key, points
        return points

    def on_patrol_costmap(self, msg):
        if msg.header.frame_id != 'map':
            return
        self.patrol_costmap = msg
        self.patrol_costmap_stamp = time.monotonic()
        if getattr(self, 'patrol_waiting_for_costmap', False):
            self.patrol_waiting_for_costmap = False
            self.next_attempt = min(self.next_attempt, self.patrol_costmap_stamp)
        revision = getattr(self, 'planning_map_revision', 0)
        if getattr(self, 'patrol_timing_pub', None) is not None and revision > getattr(self, '_costmap_logged_revision', 0):
            self._costmap_logged_revision = revision
            PatrolPlanning.record_patrol_timing(self, 'first_costmap_received', self.planning_map_published_at,
                costmap_stamp_ns=msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec)

    def reachable_patrol_target(self, target):
        msg = self.patrol_costmap
        pose = self.pose()
        if msg is None or pose is None or time.monotonic()-self.patrol_costmap_stamp > 2.:
            return False
        info = msg.metadata
        p = relative([info.origin.position.x, info.origin.position.y,
                      yaw(info.origin.orientation)], [*target[:2], 0.])
        x, y = math.floor(p[0]/info.resolution), math.floor(p[1]/info.resolution)
        if not (0 <= x < info.size_x and 0 <= y < info.size_y):
            return False
        return bool(costmap_component(msg, pose)[y, x])

    def reject_patrol_target(self, target, reason):
        now = time.monotonic()
        self.patrol_rejected = [(p, end) for p, end in self.patrol_rejected if end > now]
        self.patrol_rejected.append((list(target[:2]), now+30.))
        self.patrol_retry_target = None
        self.patrol_recovery = None
        self.next_attempt = now+.2
        self.state = 'PATROL_SEARCH'
        self.stop()
        self.event(reason + ' — 다른 도달 가능한 정찰 목표 탐색 중')

    def cancel_patrol_plan(self):
        job = getattr(self, 'patrol_plan_job', None)
        self.patrol_plan_job = None
        if job is not None and job['handle'] is not None:
            job['handle'].cancel_goal_async()

    def patrol_plan_waiting(self):
        job = self.patrol_plan_job
        if job is None:
            return False
        self.state = 'PATROL_SEARCH'
        if time.monotonic()-job['started'] > 5.:
            self.cancel_patrol_plan()
            self.next_attempt = time.monotonic()+self.p['retry_seconds']
            self.detail = '경로 검사 응답 시간 초과: 계획 서버 재확인 대기'
        return True

    def request_patrol_plan(self, target):
        started = time.monotonic()
        if self.patrol_plan_job is not None:
            return
        self.state = 'PATROL_SEARCH'
        reachable = self.reachable_patrol_target(target)
        PatrolPlanning.record_patrol_timing(self, 'plan_precheck', started, reachable=reachable, target=list(target))
        if not reachable:
            self.reject_patrol_target(target, '현재 비용 지도에서 목표가 이동 가능 영역과 연결되지 않음')
            return
        if not self.patrol_planner.server_is_ready():
            self.next_attempt = time.monotonic()+self.p['retry_seconds']
            self.detail = '정찰 경로 검사 서버 준비 대기'
            return
        job = dict(target=list(target), started=time.monotonic(), handle=None,
                   map_key=self.navigation_map_key)
        self.patrol_plan_job = job
        request = ComputePathToPose.Goal()
        request.goal = self.pose_message(target)
        request.planner_id = 'PatrolGrid'
        request.use_start = False
        self.detail = '정찰 후보까지 실제 경로 생성 가능 여부 확인 중'

        def accepted(future):
            try:
                handle = future.result()
                if self.patrol_plan_job is not job:
                    if handle.accepted:
                        handle.cancel_goal_async()
                    return
                PatrolPlanning.record_patrol_timing(self, 'planner_acceptance', job['started'],
                    accepted=handle.accepted, target=job['target'])
                if not handle.accepted:
                    self.patrol_plan_job = None
                    self.next_attempt = time.monotonic()+self.p['retry_seconds']
                    self.detail = '경로 검사 요청 거절: 계획 서버 재확인 대기'
                    return
                job['handle'] = handle
                handle.get_result_async().add_done_callback(finished)
            except Exception as exc:
                unavailable(exc)

        def unavailable(exc):
            if self.patrol_plan_job is job:
                self.patrol_plan_job = None
                self.next_attempt = time.monotonic()+self.p['retry_seconds']
                self.detail = '경로 검사 통신 실패: '+str(exc)

        def finished(future):
            if self.patrol_plan_job is not job:
                return
            try:
                result = future.result()
            except Exception as exc:
                unavailable(exc)
                return
            self.patrol_plan_job = None
            # Late results must never restart motion after manual/return/zone changes.
            if (self.intent != 'patrol' or self.manual or not self.healthy()
                    or self.navigation_map_key != job['map_key']
                    or self.nav_pending or self.nav_handle is not None):
                return
            path = result.result.path
            PatrolPlanning.record_patrol_timing(self, 'planner_result', job['started'],
                status=int(result.status), path_poses=len(path.poses), target=job['target'])
            valid = result.status == GoalStatus.STATUS_SUCCEEDED and path.header.frame_id == 'map' and len(path.poses) >= 2
            if valid:
                end = path.poses[-1].pose.position
                valid = math.hypot(end.x-target[0], end.y-target[1]) <= self.p['patrol_tolerance']
            if not valid:
                self.reject_patrol_target(target, '선택한 목표까지 유효한 경로 없음')
            elif not self.reachable_patrol_target(target):
                self.reject_patrol_target(target, '경로 검사 중 비용 지도 변경: 목표 재선택')
            else:
                if getattr(self, 'patrol_departure_alignment', False):
                    pose = self.pose()
                    if pose is None:
                        return
                    points = np.array([(p.pose.position.x, p.pose.position.y) for p in path.poses])
                    heading = patrol_path_heading(points, pose)
                    self.patrol_departure_alignment = False
                    if heading is not None and abs(wrap(heading-pose[2])) > DEPARTURE_TURN_TOLERANCE:
                        self.patrol_retry_target = list(target)
                        self.patrol_rear_turn = dict(phase='STOP', heading=heading, sign=None,
                            remaining=None, next_check=0., scan_key=None, departure=True)
                        self.stop()
                        self.detail = '제한 구역 이탈 후 첫 정찰 경로 방향 정렬 준비'
                        PatrolPlanning.record_patrol_timing(self, 'departure_heading_alignment', job['started'],
                            error_deg=math.degrees(wrap(heading-pose[2])), target=job['target'])
                        return
                self.send_nav(target, 'patrol')

        try:
            PatrolPlanning.record_patrol_timing(self, 'planner_request', job['started'], target=job['target'])
            self.patrol_planner.send_goal_async(request).add_done_callback(accepted)
        except Exception as exc:
            unavailable(exc)
