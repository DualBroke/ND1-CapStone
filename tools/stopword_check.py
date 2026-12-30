"""위급어 사전 점검: E5와 겹치지 않는 새 문장으로 놓침(정지 말인데 안 멈춤)과 오정지를 센다.  python tools/stopword_check.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "home_robot"))
from home_robot.stopwords import is_stop          # noqa: E402

STOP = ["멈춰 줘", "멈추세요", "당장 멈춰!", "스 톱", "스탑해", "STOP", "정지해 줘", "정 지", "중지해", "작동 중단",
        "움직이지 마", "더 가지 마", "그만 가", "그만 움직여", "서!", "야 서", "거기 서", "위험하니까 멈춰", "비상이야", "멈쳐"]
GO = ["거실로 가 줘", "가서 기다려", "서재로 가 줘", "주방 들렀다가 와", "현관에서 대기해", "침실로 이동해", "충전하러 가",
      "집 한 바퀴 돌아", "주방 청소해 줘", "지금 어디야?", "서랍 있는 방으로 가", "거실에 들어가 봐", "안방 좀 둘러봐",
      "여기서 침실까지 가", "부엌 바닥 닦아 줘", "현관문 확인해 줘", "배터리 얼마나 남았어", "거실 먼저 가고 주방 가",
      "가지러 가자", "리빙룸 순찰해"]
miss = [t for t in STOP if not is_stop(t)]
false = [t for t in GO if is_stop(t)]
print(f"정지 말 {len(STOP) - len(miss)}/{len(STOP)} 감지, 놓침 {miss}")
print(f"다른 말 {len(GO)}개 중 오정지 {len(false)} {false}")
sys.exit(bool(miss or false))
