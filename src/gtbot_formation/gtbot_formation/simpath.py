"""기존 sim/ 패키지(워크스페이스 루트) import 경로 주입 — 복사·재구현 금지(스펙)."""
import os, sys


def _root():
    env = os.environ.get('GTBOT_WS_ROOT')
    if env:
        return env
    # 이 파일에서 위로 올라가며 sim/ 을 찾는다 — src/(symlink-install)에서든 install/에서든
    # 워크스페이스 루트에 닿으므로 다른 기기에서 GTBOT_WS_ROOT 없이도 돈다.
    d = os.path.dirname(os.path.realpath(__file__))
    while d != os.path.dirname(d):
        if os.path.isfile(os.path.join(d, 'sim', '__init__.py')):
            return d
        d = os.path.dirname(d)
    return '/root/home/gtbot_ws'


def ensure():
    root = _root()
    if root not in sys.path:
        sys.path.insert(0, root)
