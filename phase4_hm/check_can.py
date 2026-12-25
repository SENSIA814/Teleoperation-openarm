"""Read-only SocketCAN preflight shared by HM and PICO launchers."""
import json
import subprocess
import sys


def check(links):
    # iproute2 5.15 can emit {} for each interface filtered out by "type can".
    by_name = {link['ifname']: link for link in links if isinstance(link, dict) and link.get('ifname')}
    errors = []
    for name, side in (('can0', '右臂'), ('can1', '左臂')):
        if name not in by_name:
            errors.append(f'未检测到 {name}（{side}）。请检查双通道 USB2CAN 的 USB 连接和驱动。')
            continue
        link = by_name[name]
        can = link.get('linkinfo', {}).get('info_data', {})
        bitrate = can.get('bittiming', {}).get('bitrate')
        dbitrate = can.get('data_bittiming', {}).get('bitrate')
        if (link.get('operstate') == 'UP' and link.get('mtu') == 72
                and 'FD' in can.get('ctrlmode', []) and can.get('state') == 'ERROR-ACTIVE'
                and bitrate == 1000000 and dbitrate == 5000000):
            continue
        errors.append(f"{name}（{side}）未就绪，当前 {link.get('operstate', '未知')}，"
                      f"{can.get('state', '未知')}，速率 {bitrate or '未知'}/{dbitrate or '未知'}。"
                      "需要 CAN-FD 1M/5M、UP、ERROR-ACTIVE。")
        if link.get('operstate') == 'DOWN':
            errors.append(f'sudo ip link set {name} up type can bitrate 1000000 dbitrate 5000000 fd on')
    return errors


if __name__ == '__main__':
    try:
        data = subprocess.check_output(['ip', '-details', '-json', 'link', 'show', 'type', 'can'])
        errors = check(json.loads(data))
    except (OSError, subprocess.CalledProcessError, ValueError, TypeError, AttributeError) as exc:
        sys.exit(f'无法读取 CAN 接口状态，请检查 ip 命令和系统权限。{exc}')
    if errors:
        sys.exit('\n'.join(errors))
    print('CAN-FD 预检通过，右臂 can0，左臂 can1，1M/5M。')
