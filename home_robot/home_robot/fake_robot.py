"""ROS 없이 planner와 LLM을 시험하는 가짜 로봇. navigate는 순간이동한다.

fail에 장소를 넣으면 그 장소로 가는 첫 번째 시도가 NAV_FAILED로 끝난다(길 막힘 흉내).
"""


class FakeRobot:
    def __init__(self, x=-2.0, y=-0.5, answers=None, fail=()):
        self.xy = [x, y]
        self.state = {"level": "NORMAL", "reason": "", "latched": False}
        self.answers = list(answers or [])
        self.fail = list(fail)
        self.trace = []

    def pose(self):
        return (self.xy[0], self.xy[1], 0.0)

    def safety(self):
        return dict(self.state)

    def navigate(self, x, y, yaw, timeout):
        self.trace.append((x, y))
        from . import skills
        for name in list(self.fail):
            p = skills.target(name)
            if p and abs(p["x"] - x) < 1e-6 and abs(p["y"] - y) < 1e-6:
                self.fail.remove(name)
                return "NAV_FAILED", "가짜 막힘"
        if self.state["latched"]:
            return "E_STOP", self.state["reason"]
        self.xy = [x, y]
        return "SUCCEEDED", ""

    def ask(self, question, timeout):
        print(f"  로봇> {question}")
        return self.answers.pop(0) if self.answers else None
