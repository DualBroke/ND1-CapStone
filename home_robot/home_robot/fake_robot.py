"""ROS 없이 planner와 LLM을 시험하는 가짜 로봇. navigate는 순간이동한다.

fail에 장소를 넣으면 그 장소로 가는 첫 번째 시도가 NAV_FAILED로 끝난다(길 막힘 흉내).
cut=n 이면 첫 번째 순찰(navigate_through)이 n번째 경유점까지만 가고 NAV_FAILED로 끝난다.
obstacle에 장소를 넣으면 그 장소로 가는 첫 시도가 OBSTACLE_STOP으로 끝난다.
"""


class FakeRobot:
    def __init__(self, x=-2.0, y=-0.5, answers=None, fail=(), cut=None, obstacle=()):
        self.xy = [x, y]
        self.state = {"level": "NORMAL", "reason": "", "latched": False}
        self.answers = list(answers or [])
        self.fail = list(fail)
        self.obstacle = list(obstacle)
        self.cut = cut
        self.trace = []

    def pose(self):
        return (self.xy[0], self.xy[1], 0.0)

    def safety(self):
        return dict(self.state)

    def last_event(self):
        return ""

    def _blocked(self, names, x, y):
        from . import skills
        for name in list(names):
            p = skills.target(name)
            if p and abs(p["x"] - x) < 1e-6 and abs(p["y"] - y) < 1e-6:
                names.remove(name)
                return True
        return False

    def navigate(self, x, y, yaw, timeout):
        self.trace.append((x, y))
        if self._blocked(self.fail, x, y):
            return "NAV_FAILED", "가짜 막힘"
        if self._blocked(self.obstacle, x, y):
            return "OBSTACLE_STOP", "가짜 장애물"
        if self.state["latched"]:
            return "E_STOP", self.state["reason"]
        self.xy = [x, y]
        return "SUCCEEDED", ""

    def navigate_through(self, points, timeout):
        trace = []
        for k, (x, y) in enumerate(points):
            if self.cut is not None and k >= self.cut:
                self.cut = None
                return "NAV_FAILED", "가짜 막힘", trace
            self.xy = [x, y]
            trace.append((x, y))
            self.trace.append((x, y))
        return "SUCCEEDED", "", trace

    def ask(self, question, timeout):
        print(f"  로봇> {question}")
        return self.answers.pop(0) if self.answers else None
