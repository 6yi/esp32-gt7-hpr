#!/usr/bin/env python3
"""GT7 P1000 Bridge ESP32-S3 一键刷入工具"""

import os
import sys
import time
import glob
import tempfile

# ANSI color codes
class Color:
    RESET = "\033[0m"
    BOLD = "\033[1m"
    RED = "\033[91m"
    GREEN = "\033[92m"
    YELLOW = "\033[93m"
    CYAN = "\033[96m"
    GRAY = "\033[90m"


def get_firmware_path():
    """获取固件文件路径，支持 PyInstaller 打包和直接运行两种模式"""
    # PyInstaller 打包后，资源文件在 sys._MEIPASS 临时目录
    if getattr(sys, '_MEIPASS', None):
        path = os.path.join(sys._MEIPASS, 'merged-binary.bin')
        if os.path.exists(path):
            return path
    # 直接运行时，固件在同目录的 firmware/ 下
    script_dir = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(script_dir, 'firmware', 'merged-binary.bin')
    if os.path.exists(path):
        return path
    # 固件在脚本同级目录
    path = os.path.join(script_dir, 'merged-binary.bin')
    if os.path.exists(path):
        return path
    return None


def find_serial_ports():
    """检测可用的串口设备"""
    try:
        from serial.tools.list_ports import comports
    except ImportError:
        print(f"{Color.RED}错误: 缺少 pyserial 库{Color.RESET}")
        sys.exit(1)

    ports = []
    for port in comports():
        desc = (port.description or '').lower()
        hwid = (port.hwid or '').lower()
        # ESP32-S3 常见的 USB-Serial 芯片
        keywords = ['usb', 'ch340', 'ch341', 'cp210', 'silicon labs',
                     'ftdi', 'esp32', 'esp', 'jtag', 'cdc']
        if any(kw in desc or kw in hwid for kw in keywords):
            ports.append(port)

    # 如果没有匹配到关键词，返回所有串口（非蓝牙）
    if not ports:
        for port in comports():
            desc = (port.description or '').lower()
            if 'bluetooth' not in desc:
                ports.append(port)

    return ports


def select_port(ports):
    """让用户选择串口"""
    if len(ports) == 1:
        print(f"  检测到设备: {Color.CYAN}{ports[0].device}{Color.RESET}"
              f" - {ports[0].description}")
        return ports[0].device

    print(f"\n  检测到 {len(ports)} 个串口设备:")
    for i, port in enumerate(ports, 1):
        print(f"    [{i}] {Color.CYAN}{port.device}{Color.RESET}"
              f" - {port.description}")

    while True:
        try:
            choice = input(f"\n  请选择设备编号 [1-{len(ports)}]: ").strip()
            idx = int(choice)
            if 1 <= idx <= len(ports):
                return ports[idx - 1].device
            print(f"  {Color.RED}无效的选择{Color.RESET}")
        except (ValueError, KeyboardInterrupt):
            print(f"\n\n  {Color.YELLOW}已取消{Color.RESET}")
            sys.exit(0)


def flash_firmware(port, firmware_path):
    """调用 esptool 刷入固件"""
    import esptool

    baud = 460800
    args = [
        '--chip', 'esp32s3',
        '--port', port,
        '--baud', str(baud),
        '--before', 'default_reset',
        '--after', 'hard_reset',
        'write_flash',
        '--flash_mode', 'dio',
        '--flash_freq', '80m',
        '--flash_size', '2MB',
        '0x0', firmware_path,
    ]

    print(f"\n  芯片: ESP32-S3")
    print(f"  串口: {port}")
    print(f"  波特率: {baud}")
    print(f"  固件: {os.path.basename(firmware_path)}"
          f" ({os.path.getsize(firmware_path) / 1024:.0f} KB)")
    print(f"\n  {Color.YELLOW}正在刷入，请勿断开设备...{Color.RESET}\n")

    # esptool.main() 正常退出返回 0，异常退出 sys.exit
    try:
        original_argv = sys.argv
        sys.argv = ['esptool.py'] + args
        esptool.main()
        sys.argv = original_argv
        return True
    except SystemExit as e:
        sys.argv = original_argv
        return e.code == 0
    except Exception as e:
        sys.argv = original_argv
        print(f"\n  {Color.RED}刷入异常: {e}{Color.RESET}")
        return False


def main():
    print(f"""
{Color.BOLD}╔══════════════════════════════════════════════╗
║   GT7 P1000 Bridge  ESP32-S3 固件刷入工具    ║
╚══════════════════════════════════════════════╝{Color.RESET}
""")

    # 检查固件文件
    firmware_path = get_firmware_path()
    if firmware_path is None:
        print(f"  {Color.RED}错误: 找不到固件文件 merged-binary.bin{Color.RESET}")
        input(f"\n  按回车键退出...")
        sys.exit(1)

    # 循环检测串口
    print(f"  {Color.GRAY}正在检测设备...{Color.RESET}")
    while True:
        ports = find_serial_ports()
        if ports:
            break
        try:
            input(f"\r  {Color.YELLOW}未检测到 ESP32 设备，请插入 USB 数据线后按回车{Color.RESET} ")
        except (KeyboardInterrupt, EOFError):
            print(f"\n\n  {Color.YELLOW}已取消{Color.RESET}")
            sys.exit(0)

    # 选择串口
    port = select_port(ports)

    # 开始刷入
    print(f"\n{'─' * 48}")
    success = flash_firmware(port, firmware_path)
    print(f"{'─' * 48}")

    if success:
        print(f"\n  {Color.GREEN}{Color.BOLD}✓ 刷入成功!{Color.RESET}")
        print(f"  {Color.GRAY}设备正在重启...{Color.RESET}\n")
    else:
        print(f"\n  {Color.RED}{Color.BOLD}✗ 刷入失败{Color.RESET}")
        print(f"  {Color.GRAY}请检查：")
        print(f"    1. USB 数据线是否支持数据传输（非纯充电线）")
        print(f"    2. 设备是否正确进入下载模式")
        print(f"    3. 串口是否被其他程序占用{Color.RESET}\n")

    input(f"  按回车键退出...")


if __name__ == '__main__':
    main()
