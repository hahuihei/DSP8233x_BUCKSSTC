# -*- coding: utf-8 -*-
"""
IT8511+ 随机负载噪声发生器（PC 串口控制 · CR 模式）

背景：IT8511+ 的 LIST / 动态(Tran) 功能只支持 CC 模式（手册 p22 / p34 / p14），
负载内部无法做"电阻随机跳变"。本脚本让负载工作在 CR 模式，由 PC 通过串口
按随机序列下发 RES 值，随机范围、每段持续时间、基载时长全部由参数控制。

接线：IT-E121(RS232) 或 IT-E122(USB) 通讯模块，默认 9600 8N1。
依赖：pip install pyserial

用法示例：
    python text.py --list-ports
    python text.py --port COM5                       # 4Ω 基载 1s，脉冲 6~10Ω 0.5s（均匀分布）
    python text.py --port COM5 --rmin 6 --rmax 10 --dwell 0.2 --base-hold 1.0
    python text.py --port COM5 --pattern gauss --sigma 1.5 --dwell 0.3
    python text.py --port COM5 --pattern choice --values 6,8,10 --dwell 0.5
    python text.py --port COM5 --pattern walk --walk-step 0.5 --dwell 0.1
    python text.py --dry-run                         # 无硬件，仅打印与记录
    python text.py --probe                           # 只测通讯：打印每条命令的原始回复

停止：Ctrl+C。脚本会先恢复基载电阻，再关闭负载输入(INP OFF)。

注意：
  * 9600bps 下一条命令约 10ms，两次 MEAS 查询约 50ms；dwell 建议 >= 0.1s，
    更短的脉宽无法保证，实际周期以日志里的实测值为准。
  * 每次 RES 变化后负载内部有建立时间，dwell 太短时电压/电流读数会滞后。
"""

import argparse
import csv
import random
import sys
import time
from dataclasses import dataclass

try:
    import serial
    from serial.tools import list_ports
except ImportError:                     # 允许 --help 在没装 pyserial 时也能用
    serial = None
    list_ports = None

MEAS_BUDGET_S = 0.06        # 预留给两次 MEAS 查询（9600bps 约 50ms）
CMD_SETTLE_S = 0.02         # 每条命令后的固定等待
MIN_DWELL_S = 0.02          # 低于此值串口根本跟不上


# ----------------------------------------------------------------------
# 参数
# ----------------------------------------------------------------------
@dataclass
class Config:
    port: str = "COM10"
    baud: int = 9600
    base_r: float = 10.0          # 基载电阻 Ω
    base_hold_s: float = 5.0     # 基载保持时间 s（<=0 表示不做基载段，连续随机）
    r_min: float = 10.0           # 随机范围下限 Ω
    r_max: float = 16.0          # 随机范围上限 Ω
    pattern: str = "uniform"     # uniform | gauss | choice | walk
    sigma: float = 2.0           # gauss 标准差 Ω
    mean: float = 0.0            # gauss 均值 Ω，0 表示取范围中点
    values: list = None          # choice 的候选值
    walk_step: float = 1.0       # walk 每步最大变化 Ω
    dwell_s: float = 0.5         # 每个随机值持续时间 s
    cycles: int = 0              # 循环次数，0 表示无限
    seed: int = None             # 随机种子，便于复现
    settle_s: float = 0.3        # 开输入后的稳定等待
    measure_every: int = 1       # 每 N 步测一次电压/电流，0 表示不测
    imax: float = 2.0            # 电流保护 A，0 表示关闭
    pmax: float = 0.0           # 功率保护 W，0 表示关闭
    vbus: float = 0.0            # 被测电源电压 V，仅用于启动前估算
    log_path: str = "load_noise_log.csv"
    dry_run: bool = False
    probe: bool = False
    quiet: bool = False


# ----------------------------------------------------------------------
# 负载命令封装
# ----------------------------------------------------------------------
class IT8511:
    def __init__(self, port, baud, dry_run=False):
        self.dry_run = dry_run
        self.bad_meas = 0
        self.term = "\n"
        self.ser = None
        if dry_run:
            return
        self.ser = serial.Serial(port, baud, bytesize=8, parity="N",
                                 stopbits=1, timeout=0.4)
        time.sleep(0.05)

    def cmd(self, text, wait=CMD_SETTLE_S):
        if self.dry_run:
            return
        self.ser.write((text + self.term).encode("ascii"))
        self.ser.flush()
        if wait:
            time.sleep(wait)

    def query(self, text, timeout=None):
        if self.dry_run:
            return ""
        self.ser.reset_input_buffer()
        self.ser.write((text + self.term).encode("ascii"))
        self.ser.flush()
        self.ser.timeout = 0.4 if timeout is None else timeout
        return self.ser.readline().decode("ascii", "ignore").strip()

    def set_mode_res(self):
        self.cmd("FUNC RES")

    def set_res(self, r):
        self.cmd("RES %.3f" % r)

    def input_on(self):
        self.cmd("INP ON", wait=0.05)

    def input_off(self):
        self.cmd("INP OFF", wait=0.05)

    def measure_vi(self):
        """返回 (电压V, 电流A)；无回复或无法解析时返回 (0,0) 并计数"""
        if self.dry_run:
            return 0.0, 0.0
        v_raw = self.query("MEAS:VOLT?")
        i_raw = self.query("MEAS:CURR?")
        try:
            return float(v_raw), float(i_raw)
        except ValueError:
            self.bad_meas += 1
            return 0.0, 0.0

    def probe(self):
        """逐条打印原始回复，用于排查通讯"""
        for c in ("*IDN?", "FUNC?", "MEAS:VOLT?", "MEAS:CURR?"):
            r = self.query(c, timeout=0.5)
            print("  %-12s -> %s" % (c, repr(r) if r else "<无回复>"))

    def close(self):
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None


# ----------------------------------------------------------------------
# 随机数发生器（在这里扩展新的噪声分布）
# ----------------------------------------------------------------------
class Noise:
    def __init__(self, cfg):
        self.cfg = cfg
        self.rng = random.Random(cfg.seed) if cfg.seed is not None else random.Random()
        self.walk_r = 0.5 * (cfg.r_min + cfg.r_max)

    def next(self):
        lo, hi = self.cfg.r_min, self.cfg.r_max
        p = self.cfg.pattern

        if p == "uniform":
            r = self.rng.uniform(lo, hi)

        elif p == "gauss":
            mu = self.cfg.mean if self.cfg.mean > 0 else 0.5 * (lo + hi)
            r = self.rng.gauss(mu, self.cfg.sigma)
            r = min(hi, max(lo, r))          # 截断到设定范围

        elif p == "choice":
            r = self.rng.choice(self.cfg.values)

        elif p == "walk":
            self.walk_r += self.rng.uniform(-self.cfg.walk_step, self.cfg.walk_step)
            self.walk_r = min(hi, max(lo, self.walk_r))
            r = self.walk_r

        else:
            r = lo

        return round(r, 3)


# ----------------------------------------------------------------------
# 工具
# ----------------------------------------------------------------------
def sleep_until(t):
    """睡到绝对时刻 t；最后 3ms 自旋，避开 Windows 定时器 15.6ms 粒度"""
    while True:
        dt = t - time.monotonic()
        if dt <= 0:
            return
        if dt > 0.004:
            time.sleep(dt - 0.003)


def pick_port(cfg):
    if cfg.dry_run:
        return
    ports = sorted(p.device for p in list_ports.comports())
    if cfg.port:
        if ports and cfg.port.upper() not in [p.upper() for p in ports]:
            print("提示：%s 不在当前串口列表（%s）中"
                  % (cfg.port, ", ".join(ports)))
        return
    if len(ports) == 1:
        cfg.port = ports[0]
        return
    if not ports:
        sys.exit("没有找到串口，请接好 IT-E121/IT-E122 后重试")
    sys.exit("检测到多个串口，请用 --port 指定：%s" % ", ".join(ports))


def parse_args():
    d = Config()        # 命令行默认值全部取自 Config，改 Config 即改默认
    ap = argparse.ArgumentParser(
        description="IT8511+ 电子负载随机噪声发生器（CR 模式，PC 串口控制）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--list-ports", action="store_true", help="列出可用串口后退出")
    ap.add_argument("--port", default=None, help="串口号，如 COM5；不填则用 Config.port")
    ap.add_argument("--baud", type=int, default=d.baud, help="波特率")

    ap.add_argument("--base", type=float, default=d.base_r, help="基载电阻 Ω")
    ap.add_argument("--base-hold", type=float, default=d.base_hold_s,
                    help="基载保持时间 s，<=0 表示不做基载段")
    ap.add_argument("--rmin", type=float, default=d.r_min, help="随机电阻下限 Ω")
    ap.add_argument("--rmax", type=float, default=d.r_max, help="随机电阻上限 Ω")
    ap.add_argument("--dwell", type=float, default=d.dwell_s, help="每个随机值持续时间 s")

    ap.add_argument("--pattern", default=d.pattern,
                    choices=["uniform", "gauss", "choice", "walk"], help="噪声分布")
    ap.add_argument("--sigma", type=float, default=d.sigma, help="gauss 标准差 Ω")
    ap.add_argument("--mean", type=float, default=d.mean,
                    help="gauss 均值 Ω，0 表示取 (rmin+rmax)/2")
    ap.add_argument("--values",
                    default=",".join(str(v) for v in (d.values or [6, 8, 10])),
                    help="choice 候选值，逗号分隔")
    ap.add_argument("--walk-step", type=float, default=d.walk_step,
                    help="walk 单步最大变化 Ω")

    ap.add_argument("--cycles", type=int, default=d.cycles,
                    help="循环次数（基载段+脉冲段记 1 次），0 表示无限")
    ap.add_argument("--seed", type=int, default=d.seed, help="随机种子，便于复现")
    ap.add_argument("--settle", type=float, default=d.settle_s,
                    help="开输入后的稳定等待 s")
    ap.add_argument("--measure-every", type=int, default=d.measure_every,
                    help="每 N 步测一次电压/电流，0 表示不测（时序更准）")
    ap.add_argument("--imax", type=float, default=d.imax, help="电流保护 A，0 关闭")
    ap.add_argument("--pmax", type=float, default=d.pmax, help="功率保护 W，0 关闭")
    ap.add_argument("--vbus", type=float, default=d.vbus,
                    help="被测电源电压 V，仅用于启动前估算最大电流/功率")
    ap.add_argument("--log", default=d.log_path, help="日志 CSV 路径")
    ap.add_argument("--no-log", action="store_true", help="不记录日志")
    ap.add_argument("--dry-run", action="store_true", help="不连硬件，只跑随机序列")
    ap.add_argument("--probe", action="store_true",
                    help="只测通讯：逐条打印原始回复后退出")
    ap.add_argument("--quiet", action="store_true", help="不打印每步信息")
    a = ap.parse_args()

    cfg = Config(
        baud=a.baud,
        base_r=a.base, base_hold_s=a.base_hold,
        r_min=a.rmin, r_max=a.rmax, dwell_s=a.dwell,
        pattern=a.pattern, sigma=a.sigma, mean=a.mean,
        values=[float(x) for x in a.values.split(",") if x.strip()],
        walk_step=a.walk_step,
        cycles=a.cycles, seed=a.seed, settle_s=a.settle,
        measure_every=a.measure_every, imax=a.imax, pmax=a.pmax, vbus=a.vbus,
        log_path=a.log, dry_run=a.dry_run, probe=a.probe, quiet=a.quiet)
    if a.port:
        cfg.port = a.port
    if a.no_log:
        cfg.log_path = ""

    validate(cfg)
    return cfg


def validate(cfg):
    if cfg.r_max <= cfg.r_min:
        sys.exit("--rmax 必须大于 --rmin")
    if cfg.r_min < 0.05:
        sys.exit("--rmin 太小（<0.05Ω），会触发负载过流保护")
    if cfg.dwell_s < MIN_DWELL_S:
        sys.exit("--dwell 不能小于 %.2fs（串口来不及）" % MIN_DWELL_S)
    if cfg.pattern == "choice" and not cfg.values:
        sys.exit("--pattern choice 需要 --values")
    if cfg.dwell_s < 0.1 and cfg.measure_every:
        print("提示：dwell < 0.1s 时测量会明显影响实际周期，建议加 --measure-every 0")


# ----------------------------------------------------------------------
# 主流程
# ----------------------------------------------------------------------
def run(cfg):
    noise = Noise(cfg)

    try:
        load = IT8511(cfg.port, cfg.baud, dry_run=cfg.dry_run)
    except Exception as exc:
        sys.exit("打开串口 %s 失败：%s（负载是否已被厂商上位机占用？）" % (cfg.port, exc))

    log_file = None
    log = None
    if cfg.log_path:
        log_file = open(cfg.log_path, "w", newline="", encoding="utf-8-sig")
        log = csv.writer(log_file)
        log.writerow(["time", "elapsed_s", "phase", "r_cmd_ohm",
                      "v_meas", "i_meas", "p_meas", "r_eff_ohm", "hold_cmd_s"])

    deadline = time.monotonic()
    step_idx = 0
    lag_warned = False
    meas_warned = False
    lag_sum = 0.0
    lag_max = 0.0
    lag_n = 0
    t0 = time.monotonic()
    rc = 0

    def do_step(r_cmd, phase, hold):
        nonlocal deadline, step_idx, lag_warned, meas_warned, lag_sum, lag_max, lag_n

        now = time.monotonic()
        lag = now - deadline
        if lag > 0 and step_idx > 0:        # 第一步不计，避免启动抖动误报
            lag_sum += lag
            lag_n += 1
            if lag > lag_max:
                lag_max = lag
            if lag > max(0.03, 0.3 * hold) and not lag_warned:
                print("警告：单步落后 %.0f ms（hold=%.0f ms），实际脉宽会略长"
                      % (lag * 1000, hold * 1000))
                lag_warned = True
        if lag > 0.005:                 # 重对齐，避免误差累积
            deadline = now

        load.set_res(r_cmd)

        do_meas = (cfg.measure_every > 0 and step_idx % cfg.measure_every == 0)
        v = i = 0.0
        if do_meas:
            sleep_until(deadline + hold - MEAS_BUDGET_S)
            v, i = load.measure_vi()
            sleep_until(deadline + hold)
            if load.bad_meas and not meas_warned:
                print("警告：MEAS 无有效回复，V/I 记为 0（每步还会被 0.4s 超时拖长）")
                meas_warned = True
        else:
            sleep_until(deadline + hold)

        t_end = time.monotonic()
        deadline += hold
        step_idx += 1

        p = v * i
        r_eff = (v / i) if i > 1e-4 else 0.0

        if log is not None:
            log.writerow([time.strftime("%Y-%m-%d %H:%M:%S"),
                          "%.3f" % (t_end - t0), phase, "%.3f" % r_cmd,
                          "%.3f" % v, "%.3f" % i, "%.3f" % p,
                          "%.3f" % r_eff, "%.3f" % hold])
            log_file.flush()

        if not cfg.quiet:
            print("[%5d] %-5s %7.2fΩ  %7.2fV %7.2fA %7.1fW  %5.0fms"
                  % (step_idx, phase, r_cmd, v, i, p, hold * 1000))

        return v, i

    try:
        load.set_mode_res()
        load.set_res(cfg.base_r)
        mode = load.query("FUNC?")
        if not cfg.dry_run:
            if not mode:
                print("错误：负载无回复（FUNC? 超时）。串口能打开不等于能通讯，请检查：")
                print("  1) 通讯线必须是 TTL 电平（IT-E122 / USB-TTL），普通 USB-RS232 线直连不行")
                print("  2) 负载菜单 Shift+System：RS-232=9600_8N1、ADDRESS=0、RUNMODE=NORMAL")
                print("  3) 串口号是否正确：python text.py --list-ports")
                print("  4) 单独诊断：python text.py --probe")
                return 3
            if "RES" not in mode.upper():
                print("警告：FUNC? 返回 %r，未进入 CR/电阻模式" % mode)

        print("基载 %.3fΩ 保持 %.2fs | 随机 %.3f~%.3fΩ (%s) 每步 %.3fs"
              % (cfg.base_r, cfg.base_hold_s, cfg.r_min, cfg.r_max,
                 cfg.pattern, cfg.dwell_s))
        if cfg.vbus > 0:
            print("按 %.1fV 估算：最小电阻处电流 %.2fA、功率 %.1fW"
                  % (cfg.vbus, cfg.vbus / cfg.r_min,
                     cfg.vbus * cfg.vbus / cfg.r_min))

        load.input_on()
        time.sleep(cfg.settle_s)
        print("已开输入，开始输出随机序列，Ctrl+C 停止")

        deadline = time.monotonic()
        t0 = time.monotonic()
        cycle = 0
        while cfg.cycles <= 0 or cycle < cfg.cycles:
            if cfg.base_hold_s > 0:
                do_step(cfg.base_r, "BASE", cfg.base_hold_s)
            do_step(noise.next(), "PULSE", cfg.dwell_s)
            cycle += 1

            if cfg.imax > 0 or cfg.pmax > 0:
                v, i = load.measure_vi()
                if cfg.imax > 0 and i > cfg.imax:
                    print("触发电流保护：%.2fA > %.2fA，停止" % (i, cfg.imax))
                    rc = 2
                    break
                if cfg.pmax > 0 and v * i > cfg.pmax:
                    print("触发功率保护：%.1fW > %.1fW，停止" % (v * i, cfg.pmax))
                    rc = 2
                    break

    except KeyboardInterrupt:
        print("\n手动中断")

    except Exception as exc:
        print("串口/负载异常：%s" % exc)
        rc = 1

    finally:
        try:
            load.set_res(cfg.base_r)
            time.sleep(0.1)
        except Exception:
            pass
        try:
            load.input_off()
        except Exception:
            pass
        load.close()
        if log_file is not None:
            log_file.close()
        if lag_n and not cfg.quiet:
            print("实际周期偏差：平均 %.1f ms，最大 %.1f ms（%d 步）"
                  % (lag_sum / lag_n * 1000, lag_max * 1000, lag_n))
        print("已恢复基载并关闭负载输入")

    return rc


def probe_load(cfg):
    """只测通讯：先按当前参数发几条命令，再扫描波特率/结束符组合"""
    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    names = [p.device.upper() for p in ports]
    if not cfg.port or cfg.port.upper() not in names:
        if cfg.port:
            print("串口 %s 不存在，当前可用：" % cfg.port)
        for p in ports:
            print("  %-6s %s" % (p.device, p.description))
        if not cfg.port:
            sys.exit("没有可用串口，请插好 USB-TTL 模块后重试")
        sys.exit("请用 --port 指定上面的某个串口（USB-TTL 的驱动装好了吗？）")

    try:
        load = IT8511(cfg.port, cfg.baud)
    except Exception as exc:
        sys.exit("打开串口 %s 失败：%s（模块是否被上位机占用？）" % (cfg.port, exc))

    try:
        print("串口 %s 已打开，当前 %d 8N1 / LF，回读超时 0.5s：" % (cfg.port, cfg.baud))
        load.probe()

        print("\n扫描 波特率 / 结束符（只发 FUNC?）：")
        found = False
        for baud in (9600, 4800, 19200, 38400):
            for term, name in (("\n", "LF"), ("\r\n", "CRLF"), ("\r", "CR")):
                load.ser.baudrate = baud
                load.term = term
                time.sleep(0.05)
                r = load.query("FUNC?", timeout=0.3)
                tail = "   <== 有回复" if r else ""
                print("  %5d  %-4s -> %s%s"
                      % (baud, name, repr(r) if r else "<无回复>", tail))
                if r:
                    found = True

        load.term = "\n"
        load.ser.baudrate = cfg.baud
        load.set_mode_res()

        if found:
            print("\n有回复的组合就是真实参数，用 --baud 指定后重跑主程序。")
        else:
            print("\n全部无回复，按顺序排查：")
            print("  1) 短接 DB9 的 2、3 脚再跑本命令：能回显 -> 适配器正常，问题在负载侧；")
            print("     仍无回显 -> 适配器/驱动/端口号问题（拔插看 --list-ports 哪个消失）")
            print("  2) 适配器空闲电平：DB9 3 脚对 5 脚若是 -5~-12V，就是 RS232 线，不能直连 TTL 口")
            print("  3) 直连线需要 TX/RX 交叉（2-3 对调），否则收发都接在同一个方向上")
            print("  4) 负载面板 Shift+System：RS-232=9600_8N1、ADDRESS=0、RUNMODE=NORMAL")
    except Exception as exc:
        print("串口异常：%s（USB 适配器被拔出或被占用？）" % exc)
    finally:
        load.close()
    return 0


def main():
    args = argparse.ArgumentParser(add_help=False)
    args.add_argument("--list-ports", action="store_true")
    known, _ = args.parse_known_args()

    if known.list_ports:
        if list_ports is None:
            sys.exit("缺少 pyserial，请先执行：pip install pyserial")
        ports = sorted(list_ports.comports(), key=lambda p: p.device)
        if not ports:
            print("可用串口：无")
        for p in ports:
            print("  %-6s %s" % (p.device, p.description))
        return 0

    if serial is None:
        sys.exit("缺少 pyserial，请先执行：pip install pyserial")

    cfg = parse_args()
    if cfg.probe:
        if cfg.dry_run:
            sys.exit("--probe 需要真实硬件，不能和 --dry-run 一起用")
        return probe_load(cfg)
    if not cfg.dry_run or cfg.port:
        pick_port(cfg)
    return run(cfg)


if __name__ == "__main__":
    sys.exit(main())
