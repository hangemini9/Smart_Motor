"""
统一日志: 控制台 + 滚动文件.
DEBUG_MODE 控制日志级别.
"""
import logging
import logging.handlers
import os
import sys
from config import DEBUG_MODE, LOG_TO_FILE, LOG_DIR

_initialized = False


def _setup_root():
    global _initialized
    if _initialized:
        return
    _initialized = True

    root = logging.getLogger()
    root.handlers.clear()
    root.setLevel(logging.DEBUG if DEBUG_MODE else logging.INFO)

    fmt = logging.Formatter(
        '%(asctime)s.%(msecs)03d [%(threadName)s] %(levelname)s %(name)s: %(message)s',
        datefmt='%H:%M:%S'
    )

    # 控制台
    ch = logging.StreamHandler(sys.stdout)
    ch.setFormatter(fmt)
    ch.setLevel(logging.DEBUG if DEBUG_MODE else logging.INFO)
    root.addHandler(ch)

    # 文件 (滚动, 单文件 5MB, 保留 5 份)
    if LOG_TO_FILE:
        os.makedirs(LOG_DIR, exist_ok=True)
        fh = logging.handlers.RotatingFileHandler(
            os.path.join(LOG_DIR, 'robot.log'),
            maxBytes=5 * 1024 * 1024,
            backupCount=5,
            encoding='utf-8'
        )
        fh.setFormatter(fmt)
        fh.setLevel(logging.DEBUG)
        root.addHandler(fh)

    # 强制第三方库 WARNING 级别, 避免 matplotlib/PIL 等噪音淹没自己代码的日志
    for noisy in ('matplotlib', 'matplotlib.font_manager', 'PIL', 'urllib3',
                  'requests', 'asyncio'):
        logging.getLogger(noisy).setLevel(logging.WARNING)


def get_logger(name):
    _setup_root()
    return logging.getLogger(name)
