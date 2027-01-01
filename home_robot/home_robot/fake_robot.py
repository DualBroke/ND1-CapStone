"""ROS 없이 planner와 LLM을 시험하는 가짜 로봇. navigate는 순간이동한다.

fail에 장소를 넣으면 그 장소로 가는 첫 번째 시도가 NAV_FAILED로 끝난다(길 막힘 흉내).
cut=n 이면 첫 번째 순찰(navigate_through)이 n번째 경유점까지만 가고 NAV_FAILED로 끝난다.
obstacle에 장소를 넣으면 그 장소로 가는 첫 시도가 OBSTACLE_STOP으로 끝난다.
hand=True면 몸에 팔이 있는 로봇. fire(fire_model.Fire)를 주면 시간이 갈 때마다 불이 자라고, heat는 그 불을 본다.
생활 도움 스킬용: person(t) -> 시각 t[초]에 사람이 서 있는 자리 (x, y) 또는 None, replies {시각: 대답}. 시각은 가짜로 흐른다.
"""

import math


class FakeRobot:
    def __init__(self, x=-2.0, y=-0.5, answers=None, fail=(), cut=None, obstacle=(), person=None, replies=None, arm=(), hand=False, fire=None):
        self.t, self.person, self.replies, self.told = 0.0, person or (lambda t: None), dict(replies or {}), []
        self.deck = ""                       # 사람형: 팔 옆 받침에 올린 물건
        self.tray, self.arm_codes = "", None if arm is None else list(arm)      # 팔이 차례로 돌려줄 코드, None이면 팔 없음
        self.hand, self.sim, self.field, self.map, self.sprayed, self.shown, self.route = hand, fire, None, None, False, {}, None
        self.things, self.stop_for_fire, self.works = [], False, True      # works: 소화기 밸브가 멀쩡한가
        self.down, self.bed = lambda t: None, False      # 쓰러진 사람이 아직 누워 있는가(시각), 침대에 누워 있는가
        if hand or fire:
            from . import fire_model, map_check, paths, rehearse
            self.map = map_check.MapCheck(paths.map_yaml("home"))
            self.field, self.watch = rehearse.Field(self.map, __import__("yaml").safe_load(open(paths.config_dir() / "house.yaml", encoding="utf-8"))["furniture"]), fire_model.Watch()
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
        if self.sim:
            self.pass_time(math.dist(self.xy, (x, y)) * 1.3 / 0.25 + 4)
        self.xy = [x, y]
        return "SUCCEEDED", ""

    # ---------- 사람형 로봇 (fire.py) ----------
    def pass_time(self, sec):
        """시간을 보내며 불을 키우고 온도를 읽는다"""
        while sec > 0:
            dt = min(0.2, sec)
            sec -= dt
            self.t += dt
            if self.sim:
                self.sim.step(dt, self.sprayed, 1.5, 0.0)
                if int(self.t) != int(self.t - dt):
                    self.temp = self.sim.read()
                    self.alarm = self.watch.add(self.t, self.temp)

    def temps(self):
        return dict(getattr(self, "temp", {}))

    def growth(self, room, site):
        return self.watch.growth(room, site)

    def thermal(self):
        from .fire_model import SITES
        s, f = self.sim, SITES.get(self.sim.site)
        if not f or not self.map.open_line(self.xy, f[1:3], 0.75):
            return 22.0, 0.0
        return (400.0 if s.q > 1 else 60 + 12 * s.steady if s.steady else 80.0), 0.0

    def spray(self, on):
        self.sprayed = on and self.works

    def valve(self):
        return {"open": self.sprayed, "left": 12.0} if self.works else None

    def turn(self, brief=False, search=False):
        self.pass_time(0.25 if brief else 1.5)

    def face(self, x, y):
        pass

    def wait_heat(self, sec):
        self.pass_time(0.2)

    def meet(self):
        pass

    def person_at(self, sure=False):
        return self.person(self.t)

    def fresh(self):
        return self.person(self.t) is not None

    def lying(self):
        return self.down(self.t)

    def in_bed(self):
        return self.bed

    def beside(self, x, y, yaw, timeout):
        return self.navigate(x, y, yaw, timeout)

    def saw(self, xy):
        pass

    def hazards(self):
        return self.things

    def imagine(self, to, person=False):
        from . import rehearse
        if self.field is None or math.dist(self.xy, to) < 1:
            return None
        plan = rehearse.trip(self.field, self.xy, to, self.things, person, seed=0)
        self.brain(rehearsal=plan)
        return plan

    def note(self, *a):
        pass

    def notice(self, text):
        print(f"  알림> {text}")

    def thought(self):
        return self.shown.get("rehearsal")

    def brain(self, **kw):
        self.shown.update(kw)

    def urgent(self):
        return self.stop_for_fire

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

    def arm_state(self):
        return None if self.arm_codes is None else {"tray": self.tray, "hand": self.hand, **({"deck": self.deck} if self.hand else {})}

    def arm(self, cmd, item, timeout):
        code = self.arm_codes.pop(0) if cmd == "load" and self.arm_codes else "OK"
        if self.sim:
            self.pass_time({"load": 12.0, "place": 6.0}.get(cmd, 1.5))
        if cmd == "take" and item and item == self.deck:
            self.deck = ""
            return "OK", ""
        if cmd == "stash":
            self.tray, self.deck = "", self.tray
        if cmd == "lift":
            self.tray, self.deck = self.deck, ""
        if code == "OK" and cmd in ("load", "take", "place", "drop"):
            self.tray = item if cmd == "load" else ""
        return code, ""

    # ---------- 생활 도움 ----------
    def now(self):
        return self.t

    def tell(self, text, volume=70, ask=False, wait=False):
        self.told.append((round(self.t, 1), volume, text))
        self.pass_time(3.0 if wait else 0.0)
        print(f"  말({volume})> {text}")

    def enough(self):
        pass

    def later(self, text):
        self.told.append((round(self.t, 1), 0, "나중에: " + text))

    def hear(self):
        for k in sorted(self.replies):
            if k <= self.t:
                return self.replies.pop(k)
        return None

    def new_scan(self):
        self.pass_time(0.2)
        return True

    wait_scan = new_scan

    def people(self, near=False):
        p = self.person(self.t)
        return [(*p, True)] if p else []

    def strange(self, near=False):
        return []

    def path(self, a, b):
        n = max(1, int(math.dist(a, b) / 0.05))
        return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]

    def clearance(self):
        return {"앞": 2.0, "오른쪽": 0.6, "뒤": 9.0, "왼쪽": 1.2}

    def escort(self, x, y, yaw, timeout, watch):
        while (w := watch()) == "WAIT":
            pass
        return self.navigate(x, y, yaw, timeout) if w == "GO" else ("PERSON_LOST", "")

    def follow(self, e):
        return "SUCCEEDED", ""
