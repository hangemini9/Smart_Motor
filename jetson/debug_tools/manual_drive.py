"""
键盘遥控调试 — 不跑算法, 手动开车测下位机协议.

用法:
    python -m debug_tools.manual_drive

需要先在单片机按 key1 进入 AUTO_F1 模式 (否则 V 指令会被拒绝).

按键:
    w / s : 前进 / 后退 (+/-50 mm/s)
    a / d : 左转 / 右转 (+/-200 mrad/s)
    space : 立即停车
    f     : 发 FN_DONE 退出当前功能
    p     : 打印当前位姿 / S 帧
    q     : 退出
"""
import os
import sys
import time

# 添加上级目录到 path (允许独立运行)
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from chassis_link import ChassisLink   # noqa
from logger import get_logger          # noqa

logger = get_logger("ManualDrive")


def get_char():
    """单字符读取 (Linux). Windows 上用 msvcrt."""
    if os.name == 'nt':
        import msvcrt
        if msvcrt.kbhit():
            return msvcrt.getch().decode('ascii', errors='ignore')
        return None
    else:
        import select, tty, termios
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            r, _, _ = select.select([sys.stdin], [], [], 0.05)
            if r:
                return sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return None


def main():
    link = ChassisLink()
    if not link.wait_ready():
        logger.warning("没收到 READY, 但继续尝试")

    v = 0
    w = 0
    logger.info("键盘遥控: w/s 进退, a/d 旋转, space 停, f FN_DONE, p 查询, q 退出")
    logger.info("⚠ 在 IDLE 模式下 V 指令会被拒绝. 请先在单片机按 key1.")

    try:
        while True:
            c = get_char()
            if c:
                if   c == 'w': v += 50
                elif c == 's': v -= 50
                elif c == 'a': w += 200
                elif c == 'd': w -= 200
                elif c == ' ': v = 0; w = 0
                elif c == 'f': link.function_done(); v = 0; w = 0
                elif c == 'p':
                    s = link.state
                    print(f"\n[S] ts={s.ts_ms} enc=({s.enc_l},{s.enc_r}) "
                          f"rpm=({s.rpm_l},{s.rpm_r}) mode={s.mode} estop={s.estop}")
                    print(f"   fwd={link.get_forward_mm():.0f}mm "
                          f"yaw={link.get_yaw_rad()*57.3:+.1f}°")
                elif c == 'q': break

                v = max(-300, min(300, v))
                w = max(-2000, min(2000, w))
                print(f"\rv={v:+4d} w={w:+5d}   ", end='', flush=True)

            link.set_velocity(v, w)
            time.sleep(0.05)
    finally:
        link.set_velocity(0, 0)
        time.sleep(0.05)
        link.stop()
        link.close()
        print("\n退出.")


if __name__ == '__main__':
    main()
