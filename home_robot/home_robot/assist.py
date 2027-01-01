"""생활 도움 스킬(약과 물, 급할 때는 care.py): 알람과 깨우기, 일정 안내, 앞장서 안내, 따라다니기, 주변 설명.

skills.py와 같은 약속을 지킨다: 결과는 "성공: ..." 또는 "실패(코드): ...", 완료는 말이 아니라 센서로 판정한다.
  - 일어났는지: 침대 옆에 사람 다리가 새로 나타나 HOLD초 동안 서 있는가. "일어났어"라는 대답만으로는 끝내지 않는다.
  - 안내했는지: 로봇이 도착했고, 그때 사람도 가까이 있는가.
robot에 더 필요한 것: now, tell, hear, people, strange, wait_scan, escort, follow (agent_node.RosRobot, fake_robot.FakeRobot)
"""
import json
import math
import re
from datetime import timedelta

import yaml

from . import skills
from .demo_time import datetime
from .paths import config_dir, log_dir, robot_name
from .things import ga, name_at
from .person import Track, blobs, clock, meters
from .when import duration, spoken

ALARMS, DAILY = log_dir() / "alarms.json", log_dir() / "alarms_daily.json"      # 한 번만 울리는 알람, 되풀이하는 알람 [{"time", "days"}]
PACE = {"burger": 0.22, "human": 0.42, "go2": 0.30}      # 로봇이 낼 수 있는 속도 [m/s]. 사람형은 좁은 곳에서 늦추는 것까지 친 평균
EARLY = 10.0          # 알람보다 이만큼 먼저 침대 옆에 닿게 떠난다 [초]. 길에서 조금 늦어져도 시각을 지킨다
FAR = 600.0           # 알람이 이보다 멀면 걸리는 시간을 셈하지 않는다 [초]
ROUNDS, ROUND = 6, 12.0      # 깨우는 횟수, 한 번 말하고 지켜보는 시간 [초]
HOLD = 8.0            # 이만큼 계속 서 있어야 일어난 것으로 본다 [초]
STAY = 15.0           # 일정을 말한 뒤 다시 눕는지 지켜보는 시간 [초]
DAYS = "월화수목금토일"
stood = None          # 깨운 뒤 사람을 이어서 보는 Track
missed = []           # 로봇이 꺼져 있거나 바빠서 놓친 알람
bed = []              # 도착했을 때 있던 물건(침대 등)의 점


# ---------- 알람 ----------
def alarms():
    try:
        return sorted(datetime.fromisoformat(t) for t in json.loads(ALARMS.read_text(encoding="utf-8")))
    except (OSError, ValueError):
        return []


def save_alarms(ts):
    ALARMS.write_text(json.dumps([t.isoformat() for t in sorted(set(ts))]), encoding="utf-8")


def daily():
    try:
        return json.loads(DAILY.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []


def often(days):
    return {DAYS: "매일", DAYS[:5]: "평일마다", DAYS[5:]: "주말마다"}.get(days, f"{'·'.join(days)}요일마다")


def refill(after=None):
    """되풀이하는 알람마다 after 다음에 올 때를 알람 목록에 넣는다"""
    after, new = after or datetime.now(), []
    for d in daily():
        h, m = map(int, d["time"].split(":"))
        days = [after.replace(hour=h, minute=m, second=0, microsecond=0) + timedelta(days=k) for k in range(8)]
        new.append(next(t for t in days if t > after and DAYS[t.weekday()] in d["days"]))
    save_alarms(alarms() + new)


def set_alarm(at: str, every: str = "") -> str:
    """정한 시각에 깨우도록 알람을 맞춘다. every는 되풀이할 요일(월화수목금토일), 비우면 한 번만."""
    t = datetime.fromisoformat(at)
    if every:
        row = {"time": f"{t:%H:%M}", "days": every}
        DAILY.write_text(json.dumps([d for d in daily() if d != row] + [row], ensure_ascii=False), encoding="utf-8")
        refill()
        first = min(x for x in alarms() if f"{x:%H:%M}" == row["time"])
        return f"성공: {often(every)} {'오전' if t.hour < 12 else '오후'} {t.hour % 12 or 12}시{f' {t.minute}분' if t.minute else ''}에 깨워 드릴게요. 처음은 {spoken(first)}{'이에요' if first.minute else '예요'}."
    save_alarms(alarms() + [t])
    return f"성공: {spoken(t)}에 깨워 드릴게요."


def alarm_list():
    """맞춰 둔 알람을 읽는다"""
    ts, rep = alarms(), daily()
    if not ts:
        return "맞춰 둔 알람이 없어요."
    return f"알람은 {', '.join(spoken(t) for t in ts[:4])}에 맞춰져 있어요." + "".join(f" {often(d['days'])} 되풀이해요." for d in rep[:1])


def cancel_alarm() -> str:
    """맞춰 둔 알람을 모두 지운다. 되풀이하는 알람도 지운다."""
    n = len(alarms())
    DAILY.unlink(missing_ok=True)
    save_alarms([])
    return f"성공: 알람 {n}개를 지웠어요." if n else "성공: 맞춰 둔 알람이 없어요."


def alarm_text():
    """'내일 오전 7시'. 가장 가까운 알람"""
    return spoken(alarms()[0])


def trip(a, b):
    """a에서 b까지 가는 데 걸리는 시간 [초]. 모퉁이를 돌고 방향을 맞추느라 낼 수 있는 속도의 80%쯤으로 간다"""
    return skills.travel(a[:2], b[:2]) / (0.8 * PACE.get(robot_name(), 0.22)) + 6


def spot(place):
    p = skills.target(place)
    return p["x"], p["y"]


_lead = None          # (셈한 때의 자리, 시각, 걸리는 시간)


def lead():
    """알람보다 몇 초 먼저 떠나야 하는가: 지금 있는 곳에서 침실까지의 길로 셈한다. 1초마다 부르므로 자리가 그대로면 전에 셈한 값을 쓴다"""
    global _lead
    me, now = skills.robot.pose() if skills.robot else None, datetime.now()
    if me is None:
        return 120.0
    if _lead is None or math.dist(_lead[0], me[:2]) > 0.3 or abs((now - _lead[1]).total_seconds()) > 60:
        _lead = me[:2], now, trip(me, spot("bedroom")) + EARLY
    return _lead[2]


def soon(at=None):
    """곧 깨워야 해서 충전소에 다녀올 틈이 없는가"""
    ts, me = alarms() + ([datetime.fromisoformat(at)] if at else []), skills.robot.pose()
    if not ts or me is None or (left := (min(ts) - datetime.now()).total_seconds()) > FAR:
        return False
    return left < trip(me, spot("dock")) + trip(spot("dock"), spot("bedroom")) + EARLY + 20


def good_night(stay: str = "") -> str:
    """자러 가는 사람에게 깨울 시각을 확인해 주고 인사한다. 이 뒤로는 깨울 때까지 말하지 않는다."""
    wake = f"{alarm_text()}에 깨워 드릴게요. " if alarms() else "맞춰 둔 알람은 없어요. 깨울 시각을 말하면 그때 깨워 드릴게요. "
    if plan := coming(alarms()[0] if alarms() else datetime.now() + timedelta(hours=10)):      # 자는 동안 지나갈 일정
        wake += f"그 전에 {spoken(plan[0])}에 {plan[1]} 일정이 있어서 그때 말로 알려 드릴게요. "
    text = "안녕히 주무세요. " + wake + ("곧 깨워야 하니 여기서 기다릴게요." if stay else "저는 충전소에서 충전하고 있을게요.")
    skills.robot.tell(text, volume=50, wait=True)
    return "성공: " + text


def ready_alarms(now=None):
    """출발할 때가 된 알람들. 보기만 하고 꺼내지 않는다."""
    now = now or datetime.now()
    ts = [t for t in alarms() if (t - now).total_seconds() < FAR]
    return [t for t in ts if (t - now).total_seconds() <= lead()] if ts else []


def due(now=None):
    """출발할 때가 된 알람을 하나 꺼낸다. 10분 넘게 지난 것은 울리지 않고 missed에 적는다(로봇이 꺼져 있던 동안의 알람)."""
    now = now or datetime.now()
    ts, ready = alarms(), ready_alarms(now)
    if not ready:
        return None
    save_alarms([t for t in ts if t not in ready])
    refill(max([now, *ready]))
    missed[:] = [t for t in ready if now - t >= timedelta(minutes=10)]
    fresh = [t for t in ready if now - t < timedelta(minutes=10)]
    return fresh[-1] if fresh else None


# ---------- 일정 ----------
def events(day):
    """그날 일정 [(시각, 할 일), ...]. schedule_my.yaml이 있으면 그것을 쓴다(개인 일정, git에 올리지 않음)."""
    path = next(p for p in (config_dir() / "schedule_my.yaml", config_dir() / "schedule.yaml") if p.exists())
    rows = (yaml.safe_load(path.read_text(encoding="utf-8")) or {}).get("events") or []
    out = []
    for r in rows:
        if str(r.get("date", "")) == day.isoformat() or DAYS[day.weekday()] in str(r.get("days", "")):
            out.append((str(r.get("time", "")), r["what"]))
    return sorted(out)


def at_time(day, t):
    h, m = map(int, t.split(":"))
    return datetime(day.year, day.month, day.day, h, m)


def coming(until):
    """지금부터 until 전까지 시각이 정해진 첫 일정 (시각, 할 일) 또는 None"""
    now = datetime.now()
    rows = [(at_time(d, t), what) for d in (now.date(), until.date()) for t, what in events(d) if t]
    return min((r for r in rows if now < r[0] < until), default=None)


def time_for(what):
    """'아침 약 먹기' -> '아침 약 드실 시간이에요.'"""
    return re.sub(" ?먹기$", " 드실", what) + " 시간이에요."


def medicine_due(now, late):
    """앞으로 2시간 안이거나 지난 지 late분이 안 된 약 일정. 시각이 없는 약 일정은 언제나. 없으면 ''"""
    for t, what in events(now.date()):
        if re.search("약(?!속)", what) and (not t or -120 <= (now - at_time(now.date(), t)).total_seconds() / 60 <= late):
            return what
    return ""


def tell_schedule(day: str = "") -> str:
    """그날의 일정과 할 일을 말해 준다. day는 YYYY-MM-DD, 비우면 오늘."""
    d = datetime.fromisoformat(day).date() if day else datetime.now().date()
    ahead = (d - datetime.now().date()).days
    name = {0: "오늘은", 1: "내일은", 2: "모레는"}.get(ahead, "그날은")
    text = f"{name} {d.month}월 {d.day}일 {DAYS[d.weekday()]}요일이에요. "
    ev = events(d)
    def read(t, what):
        if not t:
            return f"시간이 정해지지 않은 일, {what}. "
        h, m = map(int, t.split(":"))
        return f"{'오전' if h < 12 else '오후'} {h % 12 or 12}시{f' {m}분' if m else ''}, {what}. "
    past = [e for e in ev if ahead == 0 and e[0] and e[0].zfill(5) < f"{datetime.now():%H:%M}"]
    left = [e for e in ev if e not in past]
    text += (f"{'남은 ' if past else ''}일정이 {len(left)}개 있어요. " + "".join(read(*e) for e in left) if left
             else "남은 일정이 없어요. " if past else "정해진 일정이 없어요.")
    if past:
        text += "이미 지난 일정은 " + "".join(read(*e) for e in past)
    if ahead == 0 and hasattr(skills.robot, "temps") and (temp := skills.robot.temps()):
        text = f"{text.strip()} 지금 집 안은 {sorted(temp.values())[len(temp) // 2]:.0f}도예요."
    skills.robot.tell(text.strip(), wait=True)
    return "성공: " + text.strip()


# ---------- 깨우기 ----------
def risen(now):
    """침대에 없던 사람 다리가 보이면 그 자리로 stood를 맞추고 True"""
    new = [p for p in skills.robot.people() if all(math.hypot(p[0] - x, p[1] - y) > 0.25 for x, y in bed)]
    if stood.xy is None:
        return stood.start([p for p in new if p[2]], skills.robot.pose()[:2], now, reach=3.0)
    return stood.update(new, now)


def held(sec):
    """sec초 동안 서 있었는가 (스캔의 70% 이상에서 보임)"""
    r, seen, n = skills.robot, 0, 0
    end = r.now() + sec
    while r.now() < end and r.wait_scan() and not skills.stopped():
        n += 1
        seen += risen(r.now())
    return n > 0 and seen / n >= 0.7


@skills.listening
def rouse(first):
    """깨우는 말을 하며 일어나기를 기다린다. 일어나면 ''  아니면 실패 문자열"""
    r, snoozed, answered = skills.robot, False, False
    k = 0
    while k < ROUNDS:
        now = datetime.now()
        clock_text = f"{'오전' if now.hour < 12 else '오후'} {now.hour % 12 or 12}시" + (f" {now.minute}분" if now.minute else "")
        r.tell([first, "일어나 주세요.", "아직 누워 계시네요. 일어나 주세요."][min(k, 2)] + f" 지금은 {clock_text}{'이에요' if now.minute else '예요'}.",
               volume=min(100, 40 + 15 * k), ask=True, wait=True)
        end = r.now() + ROUND
        while r.now() < end and r.wait_scan():
            if blocked := skills.stopped():
                return blocked
            if risen(r.now()):
                if held(HOLD):
                    return ""
                stood.xy = None                  # 잠깐 섰다가 다시 누웠다
                r.tell("다시 누우셨네요.", volume=70, wait=True)
                break
            if heard := r.hear():
                sec = duration(heard)
                if sec and not snoozed:          # "5분만 더": 한 번만 들어준다
                    snoozed, sec = True, min(sec, 600)
                    r.tell(f"{sec // 60}분 뒤에 다시 깨울게요. 한 번만이에요." if sec >= 60 else f"{sec}초 뒤에 다시 깨울게요.", wait=True)
                    end2 = r.now() + sec
                    while r.now() < end2 and r.wait_scan() and not skills.stopped():
                        if risen(r.now()):
                            break
                    k -= 1
                    break
                if not answered:
                    answered = True
                    r.tell("대답은 들었어요. 일어서시면 제가 알아볼게요.", wait=True)
        k += 1
    return (f"실패(NOT_AWAKE): {ROUNDS}번 깨웠지만 일어나지 않았어요"
            f"({'대답은 했어요' if answered else '대답도 없었어요'}). 다른 분께 알려 주세요.")


def wake_person(at: str = "") -> str:
    """침대 옆에서 at(시각)까지 기다렸다가 사람을 깨우고, 일어난 것을 LiDAR로 확인한다."""
    global stood, bed
    r = skills.robot
    if blocked := skills.stopped():
        return blocked
    stood, bed = Track(), []
    for _ in range(5):
        r.wait_scan()
        bed += [(x, y) for x, y in r.strange()][::2]
    t = datetime.fromisoformat(at) if at else datetime.now()
    good = " 좋은 아침이에요." if 4 <= t.hour < 12 else ""
    while datetime.now() < t and r.wait_scan():
        if blocked := skills.stopped():
            return blocked
        if risen(r.now()) and held(HOLD):
            r.tell("벌써 일어나셨네요." + good, wait=True)
            return "성공: 알람 시각 전에 이미 일어난 것을 확인했어요."
    if fail := rouse("일어나실 시간이에요."):
        if fail.startswith("실패(NOT_AWAKE)"):
            r.notice(f"[모의] 보호자 알림: {datetime.now():%H:%M}에 여섯 번 깨웠지만 일어나지 않으셨어요. 한번 살펴봐 주세요 (실제로 연락하지 않음)")
            r.tell("여섯 번 깨웠는데 일어나지 않으셨어요. 다른 분이 보시게 화면에 알림을 띄울게요.", volume=100)
        return fail
    r.tell("일어나셨네요." + good, wait=True)
    return "성공: 침대 옆에 일어선 것을 확인했어요."


@skills.listening
def call_from_here(why):
    """침실에 갈 수 없을 때: 제자리에서 큰 소리로 깨운다. 들은 대답 또는 ''"""
    r = skills.robot
    for _ in range(4):
        r.tell(f"일어나실 시간이에요. {why} 여기서 불러요. 들리면 대답해 주세요.", volume=100, ask=True, wait=True)
        end = r.now() + 10
        while r.now() < end and r.wait_scan():
            if heard := r.hear():
                r.tell("네, 들었어요. 천천히 일어나세요.", wait=True)
                return heard
    r.notice(f"[모의] 보호자 알림: {datetime.now():%H:%M} 알람에 침실로 가지 못했고, 불러도 대답이 없어요 (실제로 연락하지 않음)")
    return ""


def stay_up() -> str:
    """일정을 말한 뒤에도 다시 눕지 않았는지 지켜본다. 누웠으면 다시 깨운다."""
    r, again = skills.robot, 0
    while again < 3:
        at, end = stood.xy, r.now() + STAY
        while r.now() < end and r.wait_scan():
            if blocked := skills.stopped():
                return blocked
            risen(r.now())
            # 서 있던 자리 근처에서 사라졌고 4초 넘게 안 보이면 누운 것. 멀리서 사라졌으면 방을 나간 것이다
            if r.now() - stood.seen > 4.0 and math.dist(stood.xy, at) < 0.6:
                break
        else:
            return "성공: 다시 눕지 않은 것을 확인했어요" + (f"(다시 누워 {again}번 더 깨웠어요)." if again else ".")
        again += 1
        stood.xy = None
        if fail := rouse("다시 누우신 것 같아요. 일어나 주세요."):
            return fail
        r.tell("이제 정말 일어나셨네요.", wait=True)
    return "실패(NOT_AWAKE): 일어났다가 다시 눕기를 되풀이해요. 다른 분께 알려 주세요."


# ---------- 안내와 따라다니기 ----------
def corners(path, reach=0.4, turn=math.radians(50)):
    """길에서 꺾는 곳 [(x, y, '왼쪽'|'오른쪽'), ...]"""
    out, k = [], 0
    s = [0.0]
    for p, q in zip(path, path[1:]):
        s.append(s[-1] + math.dist(p, q))

    def at(d):
        i = next((i for i, v in enumerate(s) if v >= d), len(s) - 1)
        return path[i]
    d, best = reach, (0.0, None)
    while d < s[-1] - reach:
        a, b, c = at(d - reach), at(d), at(d + reach)
        w = math.atan2(c[1] - b[1], c[0] - b[0]) - math.atan2(b[1] - a[1], b[0] - a[0])
        w = math.atan2(math.sin(w), math.cos(w))
        if abs(w) > turn and abs(w) > abs(best[0]):
            best, k = (w, b), d
        elif best[1] and d - k > reach:
            out.append((*best[1], "왼쪽" if best[0] > 0 else "오른쪽"))
            best = (0.0, None)
        d += 0.05
    if best[1]:
        out.append((*best[1], "왼쪽" if best[0] > 0 else "오른쪽"))
    return out


class Escort:
    """안내하는 동안 뒤의 사람을 지켜본다. tick()은 GO(계속) / WAIT(기다림) / LOST(놓침)"""
    LAG, NEAR, BLIND, GIVE_UP = 1.7, 1.2, 1.5, 45.0

    def __init__(self, robot, path):
        self.r, self.track, self.corners = robot, Track(), corners(path)
        self.state, self.since, self.calls = "GO", 0.0, 0
        self.told, self.maybe, self.gaps, self.waits = [], None, [], 0
        self.beside, self.again, self.off = [], False, 0.0
        self.named = set()                           # 이미 알린 가구 이름

    def find(self, sec=20.0):
        end, asked = self.r.now() + sec, False
        while self.r.now() < end and self.r.wait_scan():
            if self.track.start(self.r.people(), self.r.pose()[:2], self.r.now()):
                return True
            if not asked and self.r.now() > end - sec + 4:
                asked = True
                self.r.tell("어디 계신지 안 보여요. 제 가까이에 서 주세요.")
        return False

    def tick(self):
        now, me = self.r.now(), self.r.pose()
        if not self.r.new_scan():
            return self.state
        self.track.update(self.r.people(near=True), now)
        d, unseen = math.dist(me[:2], self.track.xy), now - self.track.seen
        self.gaps.append(d)
        if unseen < 0.3 and hasattr(self.r, "saw"):
            self.r.saw(self.track.xy)
        front = getattr(self.r, "in_front", False)       # 길을 내주려고 앞으로 물러난 사람: 뒤처진 것이 아니다
        if front:
            self.off = max(self.off, d)
            if self.off > 1.4 and d < self.NEAR or d > 3.0:      # 물러났던 사람 곁까지 나왔거나, 두고 갈 만큼 멀어졌다: 다시 뒤따라오는 것으로 본다
                front, self.off = False, 0.0
                self.r.in_front = False
        if self.state == "GO" and (unseen > self.BLIND or d > self.LAG and not front):
            self.state, self.since, self.calls = "WAIT", now, 0
            self.waits += 1
            self.r.tell("기다릴게요. 천천히 오세요.")
        elif self.state != "GO":
            if unseen < 0.6 and (d < self.NEAR or front):
                self.state = "GO"
                self.r.tell("다시 갈게요.")
            elif getattr(self.r, "human", False) and now - self.since > 5 and self.track.start([p for p in self.r.people(near=True) if p[2]], me[:2], now, reach=1.5):
                pass                                 # 다른 물건을 사람으로 잘못 이어 갔을 수 있다: 바로 옆에 두 다리가 보이면 그 사람으로 고친다. 기본 로봇은 가구를 빼고 보지 않아서 의자 다리를 사람으로 잡으므로 쓰지 않는다
            elif now - self.since > self.GIVE_UP:
                self.state = "LOST"
            elif now - self.since > 10 * (self.calls + 1):
                self.calls += 1
                self.r.tell("저 여기 있어요. 소리 나는 쪽으로 오세요.")
        if self.state == "GO":
            if self.corners and math.dist(me[:2], self.corners[0][:2]) < 0.8:
                self.r.tell(f"곧 {self.corners.pop(0)[2]}으로 돌아요.")
            if (wet := skills.slippery_at(*me[:2], 0.6)) and wet not in self.named:
                self.named.add(wet)
                self.r.tell(f"{skills.ko(wet)} 바닥이 젖어서 미끄러워요. 천천히 오세요.", volume=85)
            self.warn(me)
            if self.again:                           # 새로 본 물건이 길 옆에 있다: 길을 다시 고른다
                self.again = False
                return "REDO"
        return self.state

    def above(self, me):
        """머리 센서가 본, LiDAR에는 안 보이는 물건. 길 옆이면 어디에 있는지 말하고 길을 다시 고르게 한다"""
        route = getattr(self.r, "route", None)
        for h in self.r.hazards():
            d, a = math.dist(me[:2], (h["x"], h["y"])), math.remainder(math.atan2(h["y"] - me[1], h["x"] - me[0]) - me[2], 2 * math.pi)
            if h["low"] < 0.5 or d > 2.6:
                continue
            if any(math.dist((h["x"], h["y"]), t) < 0.6 for t in self.told):
                if d < 0.9 + h["r"] and abs(a) < 2.0 and not any(math.dist((h["x"], h["y"]), t) < 0.6 for t in self.beside):
                    self.beside.append((h["x"], h["y"]))
                    self.r.tell(f"지금 {'왼쪽' if a > 0 else '오른쪽'} 옆으로 지나가요. 저를 따라 바짝 오세요.")
                continue
            if abs(a) > math.radians(60):
                continue
            aside = min((math.dist((h["x"], h["y"]), p) for p in route), default=9.0) if route is not None and len(route) else 0.0
            self.told.append((h["x"], h["y"]))
            part = "머리" if h["low"] > 1.35 else "가슴" if h["low"] > 1.0 else "허리"
            if aside < h["r"] + 0.75:
                self.again = aside < h["r"] + 0.45
                self.r.tell(f"{clock(a)} 방향 {meters(d)}, {part} 높이에 물건이 있어요. {'비켜 갈게요.' if self.again else '조심하세요.'}", volume=85)
                return

    def warn(self, me):
        """지도에 없는 물건이 앞쪽 1.3 m 안에 있으면 한 번 알린다. 두 번 이어서 보여야 말한다."""
        if hasattr(self.r, "hazards"):
            self.above(me)
        for x, y, _ in objects(self.r, me, 1.3):
            a = math.atan2(y - me[1], x - me[0]) - me[2]
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) > math.radians(75) or math.dist((x, y), self.track.xy) < 0.6 \
                    or any(math.dist((x, y), t) < 0.8 for t in self.told) or (what := name_at(x, y)) in self.named:
                continue
            if self.maybe and math.dist(self.maybe, (x, y)) < 0.3:
                self.told.append((x, y))
                if what:
                    self.named.add(what)             # 침대는 넓어서 지나는 동안 여러 번 다른 점으로 보인다. 한 번만 알린다
                self.r.tell(f"{clock(a)} 방향 {meters(math.dist(me[:2], (x, y)))}에 {ga(what or '물건')} 있어요.")
            self.maybe = (x, y)
            return
        self.maybe = None


def objects(r, me, reach):
    """지도에 없는 물건 [(x, y, 폭), ...] (점 하나짜리는 잡음으로 보고 뺀다)"""
    return [b for b in blobs(r.strange()) if b[2] > 0.03 and math.dist(me[:2], b[:2]) < reach]


@skills.listening
def guide_to(place: str, rush: str = "") -> str:
    """사람을 데리고 place까지 앞장서서 안내한다. 사람이 뒤처지면 기다린다. rush: 급하니 말을 줄이고 바로 떠난다(yes)"""
    if blocked := skills.stopped():
        return blocked
    p, r = skills.target(place + "_door") or skills.target(place), skills.robot
    if p is None:
        return f"실패(UNKNOWN_PLACE): {place}는 장소 목록에 없어요."
    me = r.pose()
    if me is None:
        return "실패(SENSOR_FAULT): 현재 위치를 몰라 출발하지 않았어요."
    path = r.path(me[:2], (p["x"], p["y"])) or [me[:2], (p["x"], p["y"])]
    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    e = Escort(r, path)
    if not e.find():
        return "실패(NO_PERSON): 안내할 사람이 보이지 않아요."
    if hasattr(r, "saw"):
        r.saw(e.track.xy)
    plan = r.imagine((p["x"], p["y"]), True) if hasattr(r, "imagine") else None
    took = f", {round(plan['ways'][plan['pick']]['sec'] / 10) * 10}초 정도 걸려요" if plan else "이에요"
    if plan and plan["ways"][plan["pick"]]["rate"] < 0.4 and not re.search("화재|불", str(getattr(r, "job", ""))):
        w = plan["ways"][plan["pick"]]
        r.tell(f"머릿속으로 {w['n']}번 가 보니 {w['ok']}번만 무사했어요. {w['why']}이 걱정돼요. 그래도 갈까요?", ask=True, wait=True)
        end, heard = r.now() + 20, None
        while r.now() < end and not heard and r.wait_scan():
            heard = r.hear()
        if not heard or not re.search("응|네|그래|가|어", heard) or re.search("아니|가지 ?마|안 ", heard):
            return f"실패(RISKY): 미리 해 보니 {skills.ko(place)}까지 {w['n']}번 중 {w['ok']}번만 무사해서 출발하지 않았어요."
    if not rush:
        r.tell(f"{skills.ko(place)}까지 안내할게요. {meters(round(length))}쯤{took}. 제 뒤를 따라오세요.", wait=True)
    limit = max(length, math.dist(me[:2], (p["x"], p["y"]))) / skills.SPEED + 20
    code, detail = r.escort(p["x"], p["y"], p.get("yaw", 0.0), limit, e.tick)
    me = r.pose()
    d = math.dist(me[:2], (p["x"], p["y"])) if me else float("inf")
    if code == "PERSON_LOST":
        return "실패(PERSON_LOST): 안내하던 사람을 놓쳤어요. 마지막으로 본 곳 근처에서 멈췄어요."
    if code not in ("SUCCEEDED", "TIMEOUT") or d > skills.ARRIVE:
        return skills.nav_failure(code if code != "SUCCEEDED" else "NAV_FAILED", detail, place, limit)
    if lost := skills.unsure():
        return lost
    end = r.now() + 20                                  # 사람이 다 올 때까지
    while r.now() < end and r.wait_scan():
        e.track.update(r.people(near=True), r.now())
        if r.now() - e.track.seen < 0.6 and math.dist(r.pose()[:2], e.track.xy) < 1.5:
            skills.visited.append(place)
            at_door = skills.target(place + "_door") is not None
            if not rush:
                r.tell(f"{skills.ko(place)}에 도착했어요." if not at_door else f"{skills.ko(place)} 문 앞이에요. 바닥이 젖어서 미끄러우니 천천히 들어가세요. 저는 여기서 기다릴게요.", volume=85 if at_door else 70, wait=True)
            return (f"성공: 사람과 함께 {skills.ko(place)}{' 앞' if at_door else ''}에 도착했어요(기다린 횟수 {e.waits}, "
                    f"사람과의 거리 평균 {sum(e.gaps) / max(1, len(e.gaps)):.1f} m, 최대 {max(e.gaps, default=0):.1f} m).")
    return f"실패(PERSON_LOST): 로봇은 {skills.ko(place)}에 도착했지만 사람이 따라오지 않았어요."


def follow_me() -> str:
    """사람을 따라다닌다. 새 명령을 들으면 끝낸다."""
    if blocked := skills.stopped():
        return blocked
    r, e = skills.robot, Escort(skills.robot, [])
    if not e.find():
        return "실패(NO_PERSON): 따라갈 사람이 보이지 않아요."
    r.tell("따라갈게요. 혼자 가시려면 됐어라고 말해 주세요.", wait=True)
    code, detail = r.follow(e)
    if code == "SUCCEEDED":
        return "성공: 따라다니기를 마쳤어요."
    if code == "PERSON_LOST":
        r.tell("어디 계신지 놓쳤어요. 여기서 기다릴게요.")
        return "실패(PERSON_LOST): 따라가던 사람을 놓쳤어요."
    return skills.nav_failure(code, detail, "사람", 0)


def look_around() -> str:
    """로봇 둘레에 무엇이 있는지 시계 방향으로 말해 준다."""
    r = skills.robot
    me = r.pose()
    if me is None or not r.wait_scan():
        return "실패(SENSOR_FAULT): 현재 위치나 LiDAR 값이 없어요."
    name, d = skills.nearest(me[0], me[1])
    text = [f"{skills.ko(name)}{'이에요' if d < 1.0 else ' 근처예요'}."]
    who = [p for p in r.people() if p[2]]
    for label, things in (("사람", [(x, y) for x, y, _ in who]),
                          ("물건", [(x, y) for x, y, _ in objects(r, me, 3.0)
                                  if all(math.dist((x, y), p[:2]) > 0.4 for p in who)][:4])):
        named = set()
        for x, y in sorted(things, key=lambda q: math.dist(me[:2], q)) if label == "물건" else things:
            what = name_at(x, y) if label == "물건" else ""
            if what in named:                       # 넓은 가구가 여러 덩어리로 보인 것
                continue
            named |= {what} - {""}
            text.append(f"{clock(math.atan2(y - me[1], x - me[0]) - me[2])} 방향 {meters(math.dist(me[:2], (x, y)))}에 {ga(what or label)} 있어요.")
    sides = r.clearance()                               # {"앞": 거리, ...} 벽까지 포함
    for h in (r.hazards() if hasattr(r, "hazards") else []):
        d = math.dist(me[:2], (h["x"], h["y"]))
        if h["low"] > 0.5 and d < 3.0:
            text.append(f"{clock(math.atan2(h['y'] - me[1], h['x'] - me[0]) - me[2])} 방향 {meters(d)}, "
                        f"{'머리' if h['low'] > 1.35 else '가슴' if h['low'] > 1.0 else '허리'} 높이에 걸리는 물건이 있어요.")
    text.append(", ".join(f"{k}{'는' if k == '뒤' else '은'} {'트여 있고' if v > 3.0 else f'{meters(v)}까지 비어 있고'}" for k, v in sides.items())[:-1] + "어요.")
    text = " ".join(text)
    r.tell(text, wait=True)
    return "성공: " + text
