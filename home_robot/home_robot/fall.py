"""말없이 쓰러진 사람을 알아채고 돕는다: 곁으로 가서 괜찮은지 묻고, 대답이 없으면 119에 신고한다(모의).

알아채기 (Watch): 머리의 깊이 센서가 본 점 가운데, 지도의 벽·가구와 침대가 아닌데 바닥에 낮고 길게 놓인 사람만 한 것.
  서 있는 사람과 달리 그 위로 높은 점이 없어야 하고, 3초 동안 그 자리에 있어야 한다. 머리 센서는 앞(좌우 48도)만 보므로,
  쉬는 동안 LiDAR에 낯선 것이 나타나면 그쪽으로 돌아본다.
한계: 로봇이 있는 방만 볼 수 있다(그래서 오래 못 보면 안부를 확인하러 돈다). 사람만 한 긴 물건을 바닥에 두면 사람인 줄 알고 묻는다.
      몸을 둥글게 웅크린 사람은 못 알아챌 수 있다. 119 신고는 화면에 내용을 띄우기만 한다. 실제로 전화를 걸지 않는다.
여기서는 LLM을 쓰지 않는다.
"""
import math
import re

import numpy as np
import yaml

from . import care, skills
from .agent import log
from .demo_time import datetime
from .paths import config_dir
from .when import spoken

LOW, HIGH, TALL = 0.10, 0.45, 0.50      # 누운 몸으로 볼 높이, 이보다 높은 점이 그 위에 있으면 누운 몸이 아니다: 서 있는 사람, 식탁(상판 0.6) [m]
OVER = 0.15                             # 바로 위로 치는 거리 [m]. 식탁 옆에 쓰러진 사람을 식탁으로 여기지 않게 좁게
LONG, WIDE = (0.80, 2.00), (0.13, 0.70)     # 누운 몸의 길이와 폭 [m]
HOLD, CELL = 3.0, 0.05                  # 이만큼 그대로 있어야 한다 [초], 점을 모으는 칸 [m]
QUIET = 300.0                           # 괜찮다고 한 뒤 그 자리를 다시 묻지 않는 시간 [초]
STAY = 300.0                            # 신고한 뒤 곁에서 기다리는 시간 [초]
HURT = r"못 ?(일어|움직)|수가? ?없|안 ?괜찮|괜찮지 ?않|안 ?(되겠|돼)|아파|아프|119|일일구|도와|살려|다쳤|응급|구급|신고해|어지러|숨"
NO_NEED = r"필요 ?없|(하지|부르지|걸지|오지) ?마"
FINE = r"괜찮|괜찬|누워 ?있|쉬고|쉬는|운동|스트레칭|일어날 ?수|일어날게|일어났|안 ?아파|안 ?다쳤|됐어|신고 ?하지 ?마|장난"


def conf():
    return yaml.safe_load((config_dir() / "house.yaml").read_text(encoding="utf-8"))


def shape(xy):
    """점들의 (가운데, 긴 쪽 방향, 길이, 폭)"""
    mid = xy.mean(0)
    _, axes = np.linalg.eigh(np.cov((xy - mid).T))
    u = axes[:, 1]
    along, across = (xy - mid) @ u, (xy - mid) @ axes[:, 0]
    return mid + u * (along.min() + along.max()) / 2, u, float(np.ptp(along)), float(np.ptp(across))


def groups(xy, link):
    """link 안에 있는 점끼리 묶는다: [번호들, ...]"""
    near = np.hypot(*(xy[:, None] - xy[None]).transpose(2, 0, 1)) < link
    left, out = np.ones(len(xy), bool), []
    while left.any():
        part = np.zeros(len(xy), bool)
        part[left.argmax()] = True
        while True:
            more = near[part].any(0) & left
            if (more == part).all():
                break
            part = more
        left &= ~part
        out.append(np.nonzero(part)[0])
    return out


def spread(pts):
    """LiDAR 점들이 띄엄띄엄이라도 0.6 m 넘게 늘어선 것: [(x, y, 길이), ...]. 발이나 머리를 이쪽으로 두고 누우면 작은 조각들로만 보인다"""
    pts = np.asarray(pts, float).reshape(-1, 2)
    parts = [pts[g] for g in groups(pts, 0.4)]
    return [(*map(float, (p.min(0) + p.max(0)) / 2), float(np.hypot(*np.ptp(p, axis=0)))) for p in parts if np.hypot(*np.ptp(p, axis=0)) > 0.6]


def along(body, xy):
    """점에서 누운 몸(가운데 선)까지의 거리"""
    u = np.array([math.cos(body["a"]), math.sin(body["a"])])
    d = np.atleast_2d(xy) - [body["x"], body["y"]]
    t = np.clip(d @ u, -body["long"] / 2, body["long"] / 2)
    return np.hypot(*(d - t[:, None] * u).T)


class Watch:
    """바닥에 누운 사람 찾기. 지도 좌표의 점을 계속 넣으면 HOLD초 이어진 것을 알려 준다"""

    def __init__(self, seer, beds):
        self.seer, self.beds = seer, beds       # beds: 누워 있어도 되는 곳과 늘 있는 가구 [(x0, x1, y0, y1), ...]
        self.frames, self.since, self.body = [], None, None     # body: 지금 보이는 누운 몸 {"x", "y", "a", "long", "t"}
        self.fresh = -1e9                       # 시계나 위치를 새로 잡은 때
        self.risen = -1e9                       # 그 몸 곁에서 서 있는 키를 마지막으로 본 때
        self.fine, self.looked = [], []         # 괜찮다고 한 자리, 돌아본 자리 [(x, y, 언제까지, 안 보인 횟수, 크기)]

    def add(self, now, pts, me):
        """pts (n, 3), me 로봇의 (x, y, 방향). 쓰러진 사람으로 정해지면 그 몸을 한 번 돌려준다"""
        if self.frames and (now < self.frames[-1][0] or math.dist(me[:2], self.frames[-1][3]) > 0.5):      # 시계나 위치를 새로 잡았다
            self.frames.clear()
            self.body, self.since, self.fresh = None, None, now
        d = np.hypot(pts[:, 0] - me[0], pts[:, 1] - me[1])
        pts = pts[(d > 0.45) & (d < 3.3) & (pts[:, 2] > LOW)]
        low = self.seer.off_wall(pts[pts[:, 2] < HIGH])
        if self.body:                           # LiDAR로 본 다리는 옆에서 겹쳐 하나로 보이기도 해서, 키만 한 높이의 점으로 본다
            up = self.seer.off_wall(pts[(pts[:, 2] > 1.1) & (pts[:, 2] < 1.95)])
            self.risen = now if (np.hypot(up[:, 0] - self.body["x"], up[:, 1] - self.body["y"]) < 1.6).sum() >= 5 else self.risen
        for x0, x1, y0, y1 in self.beds:
            low = low[~((low[:, 0] > x0 - 0.15) & (low[:, 0] < x1 + 0.15) & (low[:, 1] > y0 - 0.15) & (low[:, 1] < y1 + 0.15))]
        self.frames = [f for f in self.frames if now - f[0] < 1.0] + [(now, low[:, :2], self.seer.off_wall(pts[pts[:, 2] > TALL])[:, :2], me[:2])]
        if self.fine and now - max(self.fresh, self.body["t"] if self.body else -1e9) > 5.0:      # 괜찮다던 자리를 보는데 누운 사람이 없다: 일어나셨으니, 다시 쓰러지면 또 묻는다
            self.fine = [q for q in self.fine if now < q[2] and not self.sees({"x": q[0], "y": q[1]}, me)]
        found, old = self.find(now), self.body if self.body and now - self.body["t"] < 5.0 else None
        if old and (found is None or found["tall"] or along(old, (found["x"], found["y"]))[0] > 0.4):
            # 몸 전체를 본 뒤에는 일부만 보여도 그 몸이다: 지나가며 보면 금방 시야에서 벗어난다. 서 있는 키가 보이면 일어난 것이다
            part, high = (np.concatenate([f[k] for f in self.frames]) for k in (1, 2))
            if len(part) and len(np.unique(np.floor(part[along(old, part) < 0.35] / CELL), axis=0)) >= 6 and (not len(high) or (along(old, high) < OVER).sum() < 3):
                found = {**old, "t": now}
        if found is None or found["tall"]:      # 높은 것이 있다: 서 있는 사람, 식탁, 곁에 이미 와 있는 사람
            if old and self.since is not None and now - old["t"] < 1.0 and old["t"] - self.since > 1.0 and not self.sees(old, me) and not self.known(old, now):
                self.since = None
                return old                      # 확인하기 전에 시야에서 벗어났다: 지나치지 않고 가서 본다
            if not old or now - old["t"] > 1.0 or found:
                self.since = None
            return None
        if old and along(old, (found["x"], found["y"]))[0] <= 0.4:
            found = {**(found if found["long"] > 0.9 * old["long"] else old), "t": now}
        else:
            self.since = None
        self.body, self.since = found, now if self.since is None else self.since
        return found if now - self.since >= HOLD and not self.known(found, now) else None

    def known(self, body, now):
        """조금 전에 괜찮다고 한 자리인가"""
        return any(along(body, q[:2])[0] < 1.0 and now < q[2] for q in self.fine)

    def sees(self, body, pose):
        """머리 센서가 그 몸의 가운데를 볼 수 있는 쪽인가"""
        dx, dy = body["x"] - pose[0], body["y"] - pose[1]
        return 0.7 < math.hypot(dx, dy) < 2.8 and abs(math.remainder(math.atan2(dy, dx) - pose[2], 2 * math.pi)) < math.radians(40)

    def find(self, now):
        xy = np.concatenate([f[1] for f in self.frames])
        if len(xy) < 8:
            return None
        xy = (np.unique(np.floor(xy / CELL).astype(int), axis=0) + 0.5) * CELL
        high = np.concatenate([f[2] for f in self.frames])
        under = (np.hypot(*(xy[:, None] - high[None]).transpose(2, 0, 1)) < OVER).any(1) if len(high) else np.zeros(len(xy), bool)
        # 높은 것 아래의 점은 떼어 내고 찾는다(식탁 옆에 쓰러진 사람). 그래도 없으면 전체를 본다: 그때 나온 것은 누운 몸이 아니다(tall)
        return self.body_in(xy[~under], False, now) or (self.body_in(xy, True, now) if under.any() else None)

    def body_in(self, xy, tall, now):
        """점들 가운데 누운 몸만 한 덩어리. 여럿이면 점이 가장 많은 것"""
        best, most = None, 7
        for part in groups(xy, 0.32) if len(xy) < 900 else []:
            p = xy[part]
            if len(p) <= most:
                continue
            mid, u, long, wide = shape(p)
            # 벽이나 가구에 붙은 띠는 뺀다: 위치가 조금 어긋나 그 모서리가 보인 것이다
            if LONG[0] < long < LONG[1] and WIDE[0] < wide < WIDE[1] and long > 1.5 * wide and self.seer.open(p).mean() >= 0.5:
                best, most = {"tall": tall, "x": float(mid[0]), "y": float(mid[1]), "a": math.atan2(u[1], u[0]), "long": long, "wide": wide, "t": now}, len(p)
        return best

    def lying(self, now, pose):
        """그 몸이 아직 누워 있는가. 일어났다(False)고 하려면 누운 몸이 안 보이고 서 있는 키가 보여야 한다. 모르면 None"""
        if not self.body:
            return None
        if now - self.body["t"] < 4.0:
            return True
        dx, dy = self.body["x"] - pose[0], self.body["y"] - pose[1]
        seen = 0.7 < math.hypot(dx, dy) < 2.5 and abs(math.remainder(math.atan2(dy, dx) - pose[2], 2 * math.pi)) < math.radians(35)
        return False if seen and 0 <= now - self.risen < 2.0 else None

    def hush(self, now, sec=QUIET):
        """누워 계셔도 괜찮다고 하신 자리는 얼마 동안 다시 묻지 않는다. 일어나신 것을 봤으면 기억하지 않는다: 다시 쓰러지면 또 묻는다"""
        if self.body:
            self.fine = [q for q in self.fine if now < q[2] and along(self.body, q[:2])[0] > 1.0]
            if now - self.body["t"] < 15.0 and self.risen < self.body["t"] + 1.0:
                self.fine.append((self.body["x"], self.body["y"], now + sec))
        self.since = None

    def hint(self, blobs, me, now):
        """LiDAR에 보인 낯선 덩어리 가운데 아직 돌아보지 않은 것의 자리. 없으면 None"""
        for q in self.looked:                   # 그 자리에서 5번 이어서 안 보이면 잊는다
            q[3] = 0 if any(math.dist(q[:2], b[:2]) < 0.6 for b in blobs) or math.dist(me, q[:2]) > 2.8 else q[3] + 1
        self.looked = [q for q in self.looked if now < q[2] and q[3] < 5]
        for x, y, size in blobs:
            if not 0.28 < size < 2.0 or not 0.5 < math.dist(me, (x, y)) < 3.1 or any(x0 - 0.25 < x < x1 + 0.25 and y0 - 0.25 < y < y1 + 0.25 for x0, x1, y0, y1 in self.beds):
                continue
            if all(math.dist((x, y), q[:2]) > 0.5 or size > q[4] + 0.35 for q in self.looked):      # 본 자리라도 훨씬 길어졌으면 다시 본다: 서 있던 사람이 쓰러졌을 수 있다
                self.looked.append([x, y, now + QUIET, 0, size])
                return x, y
        return None


# ---------- 묻고 신고하기 ----------
def listen(question, sec, volume=100):
    """묻고 대답을 기다린다. 안전 정지 중이어도 말로는 돕는다. (들은 말 또는 '', 일어나셨나)"""
    r = skills.robot
    r.tell(question, volume=volume, ask=True, wait=True)
    end = r.now() + sec
    while r.now() < end and r.wait_scan() and not r.urgent():
        if heard := r.hear():
            return heard, False
        if r.lying() is False:
            return "", True
    return "", False


def state(heard):
    """대답 -> 'hurt' | 'fine' | '' (애매함)"""
    if re.search(NO_NEED, heard):
        return "fine"
    if re.search(HURT, re.sub(r"안 ?(아파|아프|다쳤)", "", heard)):
        return "hurt"
    return "fine" if re.search(FINE, heard) else "hurt" if "아니" in heard else ""


def where(x, y):
    """신고할 때 말할 자리"""
    return skills.ko(skills.nearest(x, y)[0])


def report(why, xy=None):
    """119 신고(모의): 어디서 무슨 일인지 화면에 띄우고 소리로 알린다. 전화는 걸지 않는다"""
    r, e = skills.robot, conf()["emergency"]
    at = xy or (r.person_at() or r.pose())[:2]
    text = f"{spoken(datetime.now())}, {e['address']}, 집 안 {where(*at)} 근처. {why} {e['person']}"
    r.notice(f"[모의] 119 신고: {text} (시연이라 실제로 걸지 않음)")
    log("emergency", text=text, x=round(at[0], 2), y=round(at[1], 2))
    r.tell("119 신고 화면을 띄웠어요. 시연용이라 전화가 실제로 걸리지는 않아요. 움직이지 말고 그대로 계세요. 제가 옆에 있을게요.", volume=100, wait=True)


def stay(sec=STAY):
    """도움이 올 때까지 곁에서 기다린다. 일어나셨거나 괜찮다고 하시면 True"""
    r = skills.robot
    end, again = r.now() + sec, r.now() + 60
    while r.now() < end and r.wait_scan() and not r.urgent():
        heard = r.hear() or ""
        if r.lying() is False or state(heard) == "fine":
            r.notice("[모의] 119와 보호자에게 다시 알림: " + (f"\"{heard}\"라고 하셨어요." if heard else "일어나셨어요.") + " 그래도 확인해 주세요.")
            r.tell("다행이에요. 그래도 꼭 확인을 받으세요. 천천히 움직이세요.", volume=85, wait=True)
            return True
        if heard and not state(heard):
            r.later(heard)
        elif heard or r.now() > again:
            again = r.now() + 60
            r.tell("저 옆에 있어요. 움직이지 말고 조금만 기다리세요.", volume=85, wait=True)
    return False


def spots(x, y, a, size):
    """누운 몸의 옆과 끝에서 몸을 바라보고 설 자리 [(x, y, 방향), ...]. 로봇에게서 가까운 것부터"""
    r, (c, s) = skills.robot, (math.cos(a), math.sin(a))
    out = [(x + c * t - s * n, y + s * t + c * n) for n in (0.95, -0.95) for t in (0.0, 0.35, -0.35)] + [(x + c * t, y + s * t) for t in (size / 2 + 0.8, -size / 2 - 0.8)]
    out = [q for q in out if r.field is None or float(r.field.clear(*q)) > 0.30]
    return [(*q, math.atan2(y - q[1], x - q[0])) for q in sorted(out, key=lambda q: math.dist(q, r.pose()[:2]))]


@skills.listening
def attend(x: float, y: float, a: float, long: float) -> str:
    """바닥에 쓰러진 사람을 보았을 때: 곁으로 가서 괜찮은지 묻고, 대답이 없거나 다쳤다고 하면 119에 신고한다(모의)."""
    r, place, said = skills.robot, where(x, y), ""
    r.notice(f"[모의] 보호자 알림: {place} 근처 바닥에 누워 계신 분을 봤어요. 확인하러 가요 (실제로 연락하지 않음)")
    r.tell("괜찮으세요? 제가 갈게요.", volume=100, wait=True)
    near = 0.85 < math.dist(r.pose()[:2], (x, y)) < 1.3      # 더 가까우면 머리 센서가 발밑의 몸을 못 봐서, 일어나셔도 모른다: 조금 떨어져 선다
    for to in ([] if near or skills.stopped() else spots(x, y, a, long))[:4]:
        code, _ = r.beside(*to, skills.travel(r.pose()[:2], to[:2]) / skills.SPEED + 15)
        near = code == "SUCCEEDED" or math.dist(r.pose()[:2], (x, y)) < 1.4
        if near or skills.stopped():
            break
    if r.urgent():
        return "실패(FIRE): 급한 일이 생겨서 하던 일을 멈췄어요."
    if not skills.stopped():
        r.face(x, y)
    hello = "쓰러지신 것 같아서 왔어요." if near else "저는 지금 멈춘 상태라 갈 수 없어요. 재개라고 말하면 갈게요." if skills.stopped() else "쓰러지신 것 같은데 가까이 갈 길이 없어요."
    for line, sec in ((hello + " 괜찮으시면 괜찮아, 도움이 필요하면 도와줘라고 말해 주세요.", 15.0), ("제 말 들리세요? 괜찮으세요?", 12.0),
                                     ("대답이 없으시면 10초 뒤에 119에 신고할게요. 괜찮으시면 괜찮아라고 말해 주세요.", 10.0)):
        heard, up = listen(line, sec)
        if r.urgent():
            return "실패(FIRE): 급한 일이 생겨서 하던 일을 멈췄어요."
        said = heard or said
        if up or state(heard) == "fine":
            r.notice("[알림] " + ("스스로 일어나셨어요." if up else f"\"{heard}\"라고 하셨어요.") + " 그래도 한번 확인해 주세요.")
            r.tell(("일어나셨네요. 어지러우면 바로 앉으세요. " if up else "네, 알겠어요. ") + "필요하면 바로 불러 주세요.", volume=85, wait=True)
            return f"성공: {place} 근처에 누워 계셔서 여쭸고, " + ("스스로 일어나신 것을 봤어요." if up else "괜찮다고 하셨어요.")
        if state(heard) == "hurt":
            break
    report(f"바닥에 쓰러진 사람이 있음. {'괜찮은지 묻자 ' + chr(34) + said + chr(34) + '라고 함.' if said else '세 번 불렀지만 대답이 없음.'}", (x, y))
    if stay():
        return f"성공: {place}에 쓰러지신 분을 보고 119에 알렸고(모의), 이제 괜찮으신 것을 확인했어요."
    if r.urgent():
        return "실패(FIRE): 급한 일이 생겨서 하던 일을 멈췄어요."
    return f"실패(NEED_HELP): {place}에 쓰러지신 분이 {'괜찮지 않다고 하셨어요' if said else '대답이 없어요'}. 119 신고 내용을 화면에 띄웠어요(모의). {'곁에서 기다리고 있어요.' if near else '곁까지 가지는 못했어요.'} 바로 확인해 주세요."


# ---------- 안부 확인 ----------
@skills.listening
def check_in(asked: str = "") -> str:
    """방마다 돌며 사람이 잘 있는지 확인한다. 침대에 누워 있으면 깨우지 않고 나온다. asked: 시켜서 하면 yes"""
    r, seen = skills.robot, []
    doors = ["living_room", "kitchen", "bedroom"] + (["bathroom_door"] if "bathroom_door" in skills.VIA else [])
    me = r.pose()[:2]
    for place in sorted(doors, key=lambda k: math.dist(me, (skills.target(k)["x"], skills.target(k)["y"]))):
        if (got := skills.go_to(place)).startswith("실패"):
            if skills.stopped():
                return got
            continue
        seen.append(skills.ko(place))
        if place == "bedroom" and r.in_bed():
            return "성공: 침실에 누워 계셔서 깨우지 않고 나왔어요."
        r.meet()
        if r.person_at(sure=True) and r.fresh():
            r.tell("잘 계셨어요? 필요한 것이 있으면 불러 주세요.", volume=60, wait=True)
            return f"성공: {skills.ko(place)}에서 잘 계신 것을 봤어요."
        if skills.stopped():
            return skills.stopped()
        heard, up = care.ask(f"{skills.ko(place)}에 왔어요. 여기 계세요?" if place != "bathroom_door" else "화장실에 계세요? 괜찮으세요?", 8, 90)
        if up:
            return up
        if heard:
            if state(heard) == "hurt":
                report(f"안부를 묻자 \"{heard}\"라고 함.")
                return f"실패(NEED_HELP): {skills.ko(place)}에서 \"{heard}\"라고 하셨어요. 119 신고 내용을 화면에 띄웠어요(모의). 바로 확인해 주세요."
            r.tell("네, 다행이에요. 필요한 것이 있으면 불러 주세요.", volume=70, wait=True)
            return f"성공: {skills.ko(place)}에서 대답을 들었어요."
    r.notice(f"[모의] 보호자 알림: {', '.join(seen) or '집 안'}을 돌아봤지만 아무도 안 보이고 대답도 없어요. 나가셨는지 확인해 주세요 (실제로 연락하지 않음)")
    return f"{'실패(NO_PERSON)' if asked else '성공'}: {', '.join(seen) or '집 안'}을 돌아봤지만 아무도 안 보이고 대답도 없었어요. 나가셨는지 확인해 주세요."
