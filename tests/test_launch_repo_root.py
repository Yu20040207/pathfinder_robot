"""launch 里的 `_repo_root()` 不许再依赖"符号链接安装"（2026-11-29 现场事故）。

蓝牙部署时误用不带 `--symlink-install` 的 `colcon build`，
`install/fwr_bringup/share/.../launch/*.launch.py` 变成**真实拷贝** →
写死的 `Path(__file__).resolve().parents[4]` 指向 `.../install`（那里没有 `tools/`）→
`python3 ''` 秒崩 → `tf_gate_activate.py` 没跑 → `collision_monitor` 永远 unconfigured →
手机端一直「等待安全链（碰撞监控）就绪」。
"""
from __future__ import annotations

import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LAUNCH = ROOT / 'ros2_ws' / 'src' / 'fwr_bringup' / 'launch'


def _extract_repo_root(launch_file: Path):
    """把 launch 文件里的 `_repo_root()` 抠出来单独执行。"""
    src = launch_file.read_text(encoding='utf-8')
    start = src.index('def _repo_root():')
    rest = src[start:]
    end = rest.index('\ndef ', 1)
    code = rest[:end]
    ns: dict = {}
    exec(compile(code, str(launch_file), 'exec'), ns)   # noqa: S102
    return ns['_repo_root']


def _fake_tree(tmp_path: Path, layout: str) -> Path:
    repo = tmp_path / 'repo'
    (repo / 'tools').mkdir(parents=True)
    (repo / 'ros2_ws').mkdir()
    if layout == 'src':
        target = repo / 'ros2_ws' / 'src' / 'fwr_bringup' / 'launch'
    else:                                     # 拷贝安装（踩过的那种）
        target = repo / 'ros2_ws' / 'install' / 'fwr_bringup' / 'share' / 'fwr_bringup' / 'launch'
    target.mkdir(parents=True)
    shutil.copy(LAUNCH / 'real_navigation.launch.py', target / 'real_navigation.launch.py')
    return target / 'real_navigation.launch.py'


def test_repo_root_works_for_source_layout(tmp_path):
    lf = _fake_tree(tmp_path, 'src')
    fn = _extract_repo_root(lf)
    fn.__globals__['__file__'] = str(lf)
    assert Path(fn()) == tmp_path / 'repo'


def test_repo_root_works_for_copy_install_layout(tmp_path):
    """关键回归：install 是真实拷贝时，也必须找到仓库根（而不是 .../install）。"""
    lf = _fake_tree(tmp_path, 'install')
    fn = _extract_repo_root(lf)
    fn.__globals__['__file__'] = str(lf)
    assert Path(fn()) == tmp_path / 'repo'
    assert (Path(fn()) / 'tools').is_dir()


def test_launch_files_do_not_hardcode_parents_index():
    """不许再拿写死的 `parents[4]` 当仓库根（注释/文档字符串里提历史可以）。

    唯一允许的残留是向上搜索失败时的兜底：`return here.parents[4] if ...`。
    """
    import io
    import tokenize

    for f in LAUNCH.glob('*.launch.py'):
        text = f.read_text(encoding='utf-8')
        in_string = set()
        for tok in tokenize.generate_tokens(io.StringIO(text).readline):
            if tok.type == tokenize.STRING:
                in_string.update(range(tok.start[0], tok.end[0] + 1))
        for i, line in enumerate(text.splitlines(), 1):
            stripped = line.strip()
            if 'parents[4]' not in stripped or i in in_string:
                continue
            if stripped.startswith('#'):
                continue
            assert stripped.startswith('return here.parents[4] if'), \
                f'{f.name}:{i} 又写死了 parents[4]：{stripped}'
