import os

from go2_scoreboard.resources import ResourceSampler
import pytest


def _stat(pid, ticks):
    # Real layout: "pid (comm) state ...", utime is field 14, stime field 15.
    after_name = ['S'] + ['0'] * 19
    after_name[11] = str(ticks)
    return f'{pid} (a name) ' + ' '.join(after_name)


def _process(proc, pid, ticks, rss_kb, command, domain=None):
    root = proc / str(pid)
    root.mkdir(parents=True)
    (root / 'stat').write_text(_stat(pid, ticks))
    (root / 'cmdline').write_bytes(command.encode().replace(b' ', b'\0'))
    (root / 'status').write_text(f'Name:\tx\nVmRSS:\t{rss_kb} kB\n')
    environ = b'HOME=/home/oak\0'
    if domain is not None:
        environ += f'ROS_DOMAIN_ID={domain}\0'.encode()
    (root / 'environ').write_bytes(environ)


def _set_ticks(proc, pid, ticks):
    (proc / str(pid) / 'stat').write_text(_stat(pid, ticks))


def test_missing_proc_returns_safe_zeroes(tmp_path):
    sampler = ResourceSampler(proc_root=str(tmp_path / 'missing-proc'), domain_id='0')
    assert sampler.sample(1.0) == (0.0, 0.0, [])


def test_totals_count_only_processes_in_this_runs_ros_domain(tmp_path):
    proc = tmp_path / 'proc'
    _process(proc, 10, 100, 2048, '/usr/bin/explorer', domain=81)
    _process(proc, 11, 100, 1024, 'ruby gz sim', domain=81)
    _process(proc, 20, 100, 99999, '/usr/bin/explorer', domain=82)
    sampler = ResourceSampler(proc_root=str(proc), domain_id='81')

    sampler.sample(1.0)
    _set_ticks(proc, 10, 150)
    _set_ticks(proc, 11, 125)
    _set_ticks(proc, 20, 999)
    cpu_pct, memory_mb, processes = sampler.sample(1.0)

    assert sorted(row['pid'] for row in processes) == [10, 11]
    assert memory_mb == 3.0
    clock = 100.0
    assert cpu_pct == round((50 + 25) / clock * 100.0, 3)


def test_processes_without_a_domain_count_as_domain_zero(tmp_path):
    proc = tmp_path / 'proc'
    _process(proc, 10, 0, 1024, '/usr/bin/explorer')
    _process(proc, 11, 0, 1024, '/usr/bin/explorer', domain=0)
    _process(proc, 12, 0, 1024, '/usr/bin/explorer', domain=5)
    sampler = ResourceSampler(proc_root=str(proc), domain_id='0')

    _, memory_mb, processes = sampler.sample(1.0)

    assert sorted(row['pid'] for row in processes) == [10, 11]
    assert memory_mb == 2.0


def test_unreadable_processes_are_left_out(tmp_path):
    proc = tmp_path / 'proc'
    _process(proc, 10, 0, 1024, '/usr/bin/explorer', domain=81)
    _process(proc, 11, 0, 4096, '/usr/bin/other', domain=81)
    (proc / '11' / 'environ').unlink()
    sampler = ResourceSampler(proc_root=str(proc), domain_id='81')

    _, memory_mb, processes = sampler.sample(1.0)

    assert [row['pid'] for row in processes] == [10]
    assert memory_mb == 1.0


def test_real_proc_finds_this_test_process():
    if not os.path.isdir('/proc/self'):
        pytest.skip('needs Linux /proc')
    sampler = ResourceSampler()

    _, memory_mb, processes = sampler.sample(1.0)

    assert os.getpid() in [row['pid'] for row in processes]
    assert memory_mb > 0.0


def test_domain_defaults_to_the_samplers_own_environment(tmp_path, monkeypatch):
    proc = tmp_path / 'proc'
    _process(proc, 10, 0, 1024, '/usr/bin/explorer', domain=83)
    monkeypatch.setenv('ROS_DOMAIN_ID', '83')

    _, memory_mb, _ = ResourceSampler(proc_root=str(proc)).sample(1.0)

    assert memory_mb == 1.0
