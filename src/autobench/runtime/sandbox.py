"""Linux stage confinement, inherited by generated Python and Blender children.

This is an OS access boundary, not a claim of prompt-injection immunity. The
JobStore directory remains a shared trusted IPC domain; malicious stage code can
alter files within that domain. A broker is required to isolate that integrity
boundary. No fallback executes an unconfined stage.
"""
from __future__ import annotations
import argparse
import ctypes
import errno
import json
import os
from pathlib import Path
import platform
import resource
import runpy
import sys
import tomllib

READ = (1 << 0) | (1 << 2) | (1 << 3)
WRITE = (1 << 1) | sum(1 << b for b in range(4, 15))
# WRITE includes truncate (ABI 3); REFER (ABI 2) prevents rename/link escape.
HANDLED = READ | WRITE


class SandboxUnavailable(RuntimeError):
    pass


def _check(result, operation):
    if result < 0:
        raise SandboxUnavailable(f'{operation}: {os.strerror(ctypes.get_errno())}')
    return result


def landlock_abi():
    if platform.machine() not in {'x86_64', 'aarch64'}:
        raise SandboxUnavailable('Unsupported syscall architecture')
    libc = ctypes.CDLL(None, use_errno=True)
    return _check(libc.syscall(444, 0, 0, 1), 'Landlock ABI probe')


def restrict_filesystem(read_paths, write_paths):
    """Allow only listed resolved trees; existing descriptors must be sanitized."""
    abi = landlock_abi()
    if abi < 3:
        raise SandboxUnavailable('Landlock ABI >= 3 required (including truncate)')
    libc = ctypes.CDLL(None, use_errno=True)
    class Ruleset(ctypes.Structure):
        _fields_ = [('handled_access_fs', ctypes.c_uint64)]
    class Beneath(ctypes.Structure):
        _pack_ = 1
        _fields_ = [('allowed_access', ctypes.c_uint64), ('parent_fd', ctypes.c_int)]
    attrs = Ruleset(HANDLED)
    fd = _check(libc.syscall(444, ctypes.byref(attrs), ctypes.sizeof(attrs), 0), 'Landlock ruleset')
    try:
        permissions = {}
        for paths, access in ((read_paths, READ), (write_paths, HANDLED)):
            for item in paths:
                path = Path(item).resolve(strict=True)
                permissions[path] = permissions.get(path, 0) | access
        for path, access in permissions.items():
            if not path.is_dir():
                access &= (1 << 0) | (1 << 1) | (1 << 2) | (1 << 14)
            parent = os.open(path, os.O_PATH | os.O_CLOEXEC)
            try:
                rule = Beneath(access, parent)
                _check(libc.syscall(445, fd, 1, ctypes.byref(rule), 0), 'Landlock add path')
            finally:
                os.close(parent)
        _check(libc.prctl(38, 1, 0, 0, 0), 'no_new_privs')
        _check(libc.syscall(446, fd, 0), 'Landlock restrict_self')
    finally:
        os.close(fd)
    return abi


def restrict_syscalls():
    """Deny networking and process/kernel escape operations, including children."""
    sec = ctypes.CDLL('libseccomp.so.2', use_errno=True)
    sec.seccomp_init.argtypes = [ctypes.c_uint32]
    sec.seccomp_init.restype = ctypes.c_void_p
    sec.seccomp_syscall_resolve_name.argtypes = [ctypes.c_char_p]
    sec.seccomp_syscall_resolve_name.restype = ctypes.c_int
    sec.seccomp_rule_add.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_int, ctypes.c_uint]
    sec.seccomp_load.argtypes = [ctypes.c_void_p]
    sec.seccomp_release.argtypes = [ctypes.c_void_p]
    ctx = sec.seccomp_init(0x7fff0000)  # SCMP_ACT_ALLOW
    if not ctx:
        raise SandboxUnavailable('seccomp_init failed')
    # sendto is needed by asyncio's anonymous socketpair to wake an event loop
    # after to_thread completes. socket/connect/bind are denied, and the parent
    # passes no network descriptors, so this does not permit external networking.
    blocked = ('socket', 'connect', 'bind', 'listen', 'accept', 'accept4',
               'sendmsg', 'sendmmsg', 'recvmsg', 'recvmmsg', 'ptrace',
               'process_vm_readv', 'process_vm_writev', 'pidfd_open', 'pidfd_getfd',
               'pidfd_send_signal', 'kill', 'tkill', 'tgkill', 'mount', 'umount2',
               'rt_sigqueueinfo', 'rt_tgsigqueueinfo',
               'shmget', 'shmat', 'shmctl', 'shmdt', 'msgget', 'msgctl',
               'msgrcv', 'msgsnd', 'semget', 'semop', 'semctl', 'semtimedop',
               'mq_open', 'mq_unlink', 'mq_timedsend', 'mq_timedreceive', 'mq_notify',
               'pivot_root', 'chroot', 'setns', 'unshare', 'bpf', 'perf_event_open',
               'keyctl', 'add_key', 'request_key', 'open_by_handle_at',
               'name_to_handle_at', 'kexec_load', 'kexec_file_load', 'reboot',
               'init_module', 'finit_module', 'delete_module', 'userfaultfd',
               'chmod', 'fchmod', 'fchmodat', 'fchmodat2', 'chown', 'lchown',
               'fchown', 'fchownat', 'utime', 'utimes', 'utimensat', 'futimesat',
               'setxattr', 'lsetxattr', 'fsetxattr', 'removexattr', 'lremovexattr',
               'fremovexattr', 'mknod', 'mknodat', 'iopl', 'ioperm', 'syslog',
               'fanotify_init', 'open_tree', 'move_mount', 'fsopen', 'fsconfig',
               'fsmount', 'fspick', 'mount_setattr',
               'io_uring_setup', 'io_uring_enter', 'io_uring_register')
    try:
        for name in blocked:
            nr = sec.seccomp_syscall_resolve_name(name.encode())
            if nr >= 0:
                result = sec.seccomp_rule_add(ctx, 0x50000 | errno.EPERM, nr, 0)
                if result:
                    raise SandboxUnavailable(f'seccomp rule {name} failed: {result}')
        class Compare(ctypes.Structure):
            _fields_ = [('arg', ctypes.c_uint), ('op', ctypes.c_int),
                        ('datum_a', ctypes.c_uint64), ('datum_b', ctypes.c_uint64)]
        sec.seccomp_rule_add_array.argtypes = [ctypes.c_void_p, ctypes.c_uint32,
                                              ctypes.c_int, ctypes.c_uint,
                                              ctypes.POINTER(Compare)]
        # Preserve local limits and SQLite locking, but prevent manipulating
        # another process's limits or generating SIGIO through an owned FD.
        for name, argument, operation, value in [('prlimit64', 0, 1, 0),
                ('socketpair', 0, 1, 1), ('sendto', 4, 1, 0),
                ('fcntl', 1, 4, 8), ('fcntl', 1, 4, 10), ('fcntl', 1, 4, 15)]:
            nr=sec.seccomp_syscall_resolve_name(name.encode())
            if nr >= 0:
                comparison=Compare(argument, operation, value, 0)
                result=sec.seccomp_rule_add_array(ctx, 0x50000 | errno.EPERM,
                                                  nr, 1, ctypes.byref(comparison))
                if result:
                    raise SandboxUnavailable(f'seccomp conditional rule {name} failed: {result}')
        result = sec.seccomp_load(ctx)
        if result:
            raise SandboxUnavailable(f'seccomp_load failed: {result}')
    finally:
        sec.seccomp_release(ctx)
    return list(blocked)


def stage_policy(case, workspace, upstream, python, project_root):
    """Trusted supervisor prepares an allowlist; never accept model-supplied paths."""
    case, workspace, upstream, project_root = map(lambda p: Path(p).resolve(),
                                                (case, workspace, upstream, project_root))
    private = case / '.sandbox'
    if private.is_symlink():raise SandboxUnavailable('Sandbox private root cannot be a symlink')
    for name in ('home', 'tmp', 'cache', 'xdg'):
        if (private/name).is_symlink():raise SandboxUnavailable('Sandbox private directory cannot be a symlink')
        (private / name).mkdir(parents=True, exist_ok=True)
    # Fresh spawn interpreters cannot enumerate the upstream root (it also
    # contains .artisan credentials). Expose only approved package entries in
    # a private enumerable directory; symlink targets remain read-only rules.
    imports=private/'imports'
    if imports.is_symlink():raise SandboxUnavailable('Sandbox imports cannot be a symlink')
    imports.mkdir(exist_ok=True)
    for name in ('artisan','pipeline','sdk'):
        target=upstream/name
        link=imports/name
        if link.is_symlink() and link.resolve()!=target.resolve():
            raise SandboxUnavailable('Sandbox import link identity changed')
        if not link.exists():link.symlink_to(target,target_is_directory=True)
    # Read config in trusted supervisor; copy no credentials or provider settings.
    config = tomllib.loads((upstream / '.artisan/config.toml').read_text())
    config = config.get('artisan', config)
    blender = Path(config['blender']).expanduser()
    if not blender.is_absolute():
        blender = upstream / '.artisan' / blender
    blender = blender.resolve(strict=True)
    venv = Path(python).absolute().parent.parent.resolve(strict=True)
    read = [Path(p) for p in ('/usr', '/lib', '/lib64', '/bin', '/sbin',
            '/etc/ld.so.cache', '/etc/fonts', '/etc/localtime', '/etc/ssl/certs',
            '/dev/urandom', '/dev/random', '/dev/zero', '/proc/cpuinfo',
            '/proc/meminfo', '/proc/stat', '/sys/devices/system/cpu') if Path(p).exists()]
    # Do NOT grant upstream itself: .artisan holds credentials and .git may have tokens.
    read += [p for p in upstream.iterdir() if p.name not in {'.artisan', '.git', '.env'} and not p.name.startswith('.')]
    read += [venv, blender.parent, Path(python).resolve(),
             project_root / 'src', project_root / 'scripts', project_root / 'prompts',
             project_root / 'configs/budgets.yaml']
    lock = upstream.parent / '.runtime.lock'
    lock.touch(exist_ok=True)
    write = [case, workspace, lock, Path('/dev/null')]
    env = {'PATH': '/usr/local/bin:/usr/bin:/bin', 'LANG': 'C.UTF-8',
           'HOME': str(private / 'home'), 'TMPDIR': str(private / 'tmp'),
           'XDG_CACHE_HOME': str(private / 'cache'), 'XDG_CONFIG_HOME': str(private / 'xdg'),
           'PYTHONPATH': os.pathsep.join((str(project_root / 'src'),str(imports))), 'PYTHONNOUSERSITE': '1',
           'PYTHONDONTWRITEBYTECODE': '1', 'ARTISAN_CACHE_DIR': str(private / 'cache'),
           'ARTISAN_RENDER_DEVICE': 'cpu', 'ARTISAN_BLENDER_BIN': str(blender),
           'MUJOCO_GL': 'osmesa', 'MPLCONFIGDIR': str(private / 'cache/matplotlib')}
    for key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
        env[key] = '2'
    # Preserve only ownership tags (no credentials) so orphaned native workers
    # remain discoverable after the supervisor/window exits.
    for key in ('AUTOBENCH_RESOURCE_JOB','AUTOBENCH_CLAIM_TOKEN','AUTOBENCH_WORKER','AUTOBENCH_SOURCE','AUTOBENCH_PROJECT_ROOT'):
        if key in os.environ: env[key]=os.environ[key]
    return {'schema_version': 1, 'read_paths': [str(p.resolve()) for p in read],
            'write_paths': [str(p.resolve()) for p in write], 'env': env,
            'upstream': str(upstream), 'cwd': str(case),
            'safe_artisan_config': {'blender': str(blender), 'render_device': 'cpu',
                                    'cache_dir': str(private / 'cache'), 'cpu_threads': 2},
            'limitations': ['Shared JobStore workspace is writable IPC; its integrity is not isolated.',
                           'No process namespace; syscall restrictions limit cross-process access.',
                           'OS/kernel and allowed native dependencies remain trusted.']}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--policy-json', required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    policy = json.loads(args.policy_json)
    if not command:
        parser.error('Python script required')
    # This helper runs under the stage interpreter, so never import/execute an
    # untrusted shell or a second interpreter before restrictions are installed.
    report = {'status': 'blocked', 'boundary': 'landlock+seccomp', 'limitations': policy['limitations']}
    try:
        os.environ.clear()
        os.environ.update(policy['env'])
        os.chdir(policy['cwd'])
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
        # proc/self resolves to this process only; do not allow the /proc tree.
        abi = restrict_filesystem(policy['read_paths'] + ['/proc/self'], policy['write_paths'])
        blocked = restrict_syscalls()
        report.update(status='confined', landlock_abi=abi, blocked_syscalls=blocked)
        args.report.write_text(json.dumps(report, indent=2))
    except Exception as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        args.report.write_text(json.dumps(report, indent=2))
        print(json.dumps(report), file=sys.stderr)
        return 78
    # Redirect original load_config to a fixed credential-free configuration.
    sys.path.insert(0, policy['upstream'])
    # The upstream root is intentionally not enumerable under Landlock. The
    # supervisor created this private directory with approved package links;
    # use it in this interpreter too (changing PYTHONPATH above only affects
    # future child interpreters). This also selects an explicit SDK revision
    # ahead of the installed environment's editable-upstream .pth entry.
    imports = Path(policy['cwd']) / '.sandbox' / 'imports'
    sys.path.insert(0, str(imports))
    import artisan.config
    import shutil
    safe = dict(policy['safe_artisan_config'])
    artisan.config.load_config = lambda _path=None: dict(safe)
    # Landlock ABI 4 does not mediate chmod/chown/utime/xattr, so seccomp denies
    # these globally. Asset copy operations need bytes, not source permissions
    # or timestamps; keep copy2/copy usable without granting metadata mutation.
    shutil.copystat = lambda *args, **kwargs: None
    shutil.copymode = lambda *args, **kwargs: None
    sys.argv = command
    runpy.run_path(command[0], run_name='__main__')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
