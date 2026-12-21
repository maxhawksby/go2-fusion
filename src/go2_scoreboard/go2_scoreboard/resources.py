"""Dependency-free resource sampling for the processes of one run.

A run's processes are the ones in the recorder's own ROS domain. Several
simulators share one machine and one login session, so neither the machine
total nor the session's cgroup says what one run used; the ROS domain does.
Inside Oak's container the same rule counts the container's ROS processes.
"""

import os


DEFAULT_ROS_DOMAIN = '0'


def _clock_ticks():
    try:
        return float(os.sysconf(os.sysconf_names['SC_CLK_TCK']))
    except (KeyError, OSError, ValueError):
        return 100.0


def _domain_of(environ):
    for entry in environ.split(b'\0'):
        if entry.startswith(b'ROS_DOMAIN_ID='):
            value = entry.split(b'=', 1)[1].decode(errors='replace').strip()
            return value or DEFAULT_ROS_DOMAIN
    return DEFAULT_ROS_DOMAIN


class ResourceSampler:
    """Sum CPU and resident memory over the processes in one ROS domain."""

    def __init__(self, proc_root='/proc', domain_id=None):
        self.proc_root = proc_root
        if domain_id is None:
            domain_id = os.environ.get('ROS_DOMAIN_ID', '')
        self.domain_id = str(domain_id).strip() or DEFAULT_ROS_DOMAIN
        self.previous_process_ticks = {}

    def sample(self, interval_s):
        """Return (cpu_pct, memory_mb, processes) for this run's processes.

        cpu_pct is the sum over processes, so 100 means one full core.
        """
        interval_s = max(float(interval_s), 1e-6)
        processes = self._processes(interval_s)
        cpu_pct = round(sum(row['process_cpu_pct'] for row in processes), 3)
        memory_mb = round(sum(row['process_memory_mb'] for row in processes), 3)
        return cpu_pct, memory_mb, processes

    def _processes(self, interval_s):
        rows = []
        try:
            entries = os.listdir(self.proc_root)
        except OSError:
            return rows
        active = set()
        for entry in entries:
            if not entry.isdigit():
                continue
            pid = int(entry)
            process = self._process(pid, interval_s)
            if process is not None:
                active.add(pid)
                rows.append(process)
        self.previous_process_ticks = {
            pid: ticks for pid, ticks in self.previous_process_ticks.items() if pid in active
        }
        return sorted(rows, key=lambda row: row['process_memory_mb'], reverse=True)

    def _process(self, pid, interval_s):
        root = os.path.join(self.proc_root, str(pid))
        try:
            with open(os.path.join(root, 'environ'), 'rb') as stream:
                if _domain_of(stream.read()) != self.domain_id:
                    return None
            with open(os.path.join(root, 'stat'), encoding='utf-8') as stream:
                stat = stream.read().rsplit(')', 1)[-1].split()
            ticks = float(stat[11]) + float(stat[12])
            with open(os.path.join(root, 'cmdline'), 'rb') as stream:
                command = stream.read().replace(b'\0', b' ').decode(errors='replace').strip()
            memory_kb = 0.0
            with open(os.path.join(root, 'status'), encoding='utf-8') as stream:
                for line in stream:
                    if line.startswith('VmRSS:'):
                        memory_kb = float(line.split()[1])
                        break
        except (OSError, ValueError, IndexError):
            return None
        previous = self.previous_process_ticks.get(pid)
        self.previous_process_ticks[pid] = ticks
        process_cpu = 0.0 if previous is None else max(
            0.0, (ticks - previous) / _clock_ticks() / interval_s * 100.0
        )
        name = _friendly_name(command) or f'pid-{pid}'
        return {
            'pid': pid,
            'name': name,
            'process_cpu_pct': round(process_cpu, 3),
            'process_memory_mb': round(memory_kb / 1024.0, 3),
        }


def _friendly_name(command):
    if not command:
        return ''
    known = (
        'frontier_explorer', 'slam_toolbox', 'controller_server', 'planner_server',
        'go2_driver_node', 'lidar_to_pointcloud', 'object_detection', 'scoreboard',
        'gzserver', 'ruby', 'python',
    )
    lowered = command.lower()
    for name in known:
        if name in lowered:
            return name
    return os.path.basename(command.split()[0])
