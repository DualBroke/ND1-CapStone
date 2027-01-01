"""시연용 시계. 발표하는 때가 밤이어도 아침 장면을 보여 줄 수 있게, 로봇이 아는 시각만 옮긴다.

  export CAPSTONE_CLOCK=07:00     # 프로그램을 켠 때를 오늘 오전 7시로 친다. 없으면 실제 시각
일정, 알람, 인사말이 이 시각을 따른다. 기록 파일에 적는 시각은 실제 시각이다.
"""
import datetime as _dt
import os


def _shift(text):
    if not text:
        return _dt.timedelta()
    h, m = map(int, text.split(":"))
    now = _dt.datetime.now()
    return now.replace(hour=h, minute=m, second=0, microsecond=0) - now


SHIFT = _shift(os.environ.get("CAPSTONE_CLOCK", ""))


class datetime(_dt.datetime):
    @classmethod
    def now(cls, tz=None):
        return super().now(tz) + SHIFT
