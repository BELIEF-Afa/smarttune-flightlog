"""ArduPilot 官方参数元数据（apm.pdef.xml）：默认值、量程、单位、说明。

来源：https://firmware.ardupilot.org/<vehicle>/<track>/__METADATA__/apm.pdef.xml
用法：smarttune pmdocs --update 下载缓存；analyze 时自动读取缓存。
"""
import os
import re
import xml.etree.ElementTree as ET

BASE = 'https://firmware.ardupilot.org'


def cache_dir():
    env = os.environ.get('SMARTTUNE_PMDOCS_DIR')
    if env:
        return env
    return os.path.join(os.path.expanduser('~/.config/smarttune'), 'pmdocs')


def cache_path(vehicle='Copter', track='stable'):
    return os.path.join(cache_dir(), f'{vehicle}-{track}.xml')


def url(vehicle='Copter', track='stable'):
    return f'{BASE}/{vehicle}/{track}/__METADATA__/apm.pdef.xml'


def download(vehicle='Copter', track='stable', timeout=600):
    """下载并落到缓存目录，返回路径。失败抛 RuntimeError。"""
    import urllib.request
    dst = cache_path(vehicle, track)
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    tmp = dst + '.part'
    try:
        with urllib.request.urlopen(url(vehicle, track), timeout=timeout) as r, open(tmp, 'wb') as f:
            while True:
                chunk = r.read(1 << 16)
                if not chunk:
                    break
                f.write(chunk)
        with open(tmp, 'rb') as f:
            head = f.read(400).decode('utf-8', 'ignore')
        if '<paramfile>' not in head:
            raise RuntimeError('下载到的不是参数元数据（可能被代理拦截）')
        os.replace(tmp, dst)
    except Exception as e:                                   # noqa: BLE001
        if os.path.exists(tmp):
            os.remove(tmp)
        raise RuntimeError(f'下载失败：{e}') from e
    return dst


def version_of(path):
    """从文件头注释里取生成的固件版本。"""
    try:
        with open(path, 'rb') as f:
            head = f.read(400).decode('utf-8', 'ignore')
        m = re.search(r'git tag (Copter-[0-9.]+)', head)
        return m.group(1) if m else ''
    except OSError:
        return ''


def parse(path):
    """返回 {参数名: {default, rmin, rmax, units, desc}}（参数名去掉 'ArduCopter:' 前缀）。"""
    out = {}
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError):
        return out
    for p in root.iter('param'):
        raw = p.get('name') or ''
        name = raw.split(':')[-1].strip()
        if not name:
            continue
        item = dict(default=None, rmin=None, rmax=None, units='', desc=(p.get('documentation') or '').strip())
        for f in p.findall('field'):
            key = f.get('name') or ''
            val = (f.text or '').strip()
            if key == 'Default':
                item['default'] = _num(val)
            elif key == 'Range':
                parts = val.split()
                if len(parts) >= 2:
                    item['rmin'] = _num(parts[0])
                    item['rmax'] = _num(parts[1])
            elif key == 'Units':
                item['units'] = val
        out[name] = item
    return out


def _num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return None


def load(vehicle='Copter', track='stable'):
    p = cache_path(vehicle, track)
    if not os.path.exists(p):
        return None, ''
    # 下载中断的文件会被解析成半截，宁可不用
    try:
        with open(p, 'rb') as f:
            f.seek(max(0, os.path.getsize(p) - 200))
            tail = f.read().decode('utf-8', 'ignore')
        if '</paramfile>' not in tail:
            return None, ''
    except OSError:
        return None, ''
    return parse(p), version_of(p)


def for_params(names, vehicle='Copter', track='stable'):
    docs, ver = load(vehicle, track)
    if not docs:
        return {}, ''
    return {k: docs[k] for k in names if k in docs}, ver
