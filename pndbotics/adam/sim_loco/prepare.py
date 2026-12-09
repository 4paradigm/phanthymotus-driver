"""Fetch the public Pro model and velocity policy into a user-owned cache."""
import os
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
VENDOR = Path(os.environ.get('ADAM_LOCO_ASSETS', Path.home() / '.cache' / 'pndbotics' / 'adam-pro-loco'))
SOURCES = {
    'model': ('pndbotics/pnd_mujoco', '84873eb3c4afd584d468864ba41527a1c14fb688',
              ['/pnd_robots/adam_pro/']),
    'policy': ('pndbotics/pnd_rl_mjlab', '640b33a2654385cc723b826321b654c0e0af0140',
               ['/deploy/deploy_real/configs/adam_pro_velocity_flat.yaml', '/deploy/models/adam_sp_velocity_flat/']),
}

DRIVER_ROOT = HERE.parents[2]


def fetch(dest, source):
    slug, commit, paths = source
    remote = f'https://github.com/{slug}.git'
    dest.mkdir(parents=True, exist_ok=True)

    def git(*args, **kwargs):
        return subprocess.run(['git', '-C', str(dest), *args], check=True, **kwargs)

    print(f'{dest.name}  {slug}  {commit[:9]}', flush=True)
    if not (dest / '.git').exists():
        if any(dest.iterdir()):
            raise RuntimeError(f'Choose an empty asset cache; {dest} already contains files.')
        git('init', '-q')
        git('remote', 'add', 'origin', remote)
    if git('remote', 'get-url', 'origin', capture_output=True, text=True).stdout.strip() != remote:
        raise RuntimeError(f'Unexpected repository at {dest}')
    git('sparse-checkout', 'set', '--no-cone', '--stdin', input='\n'.join(paths)+'\n', text=True)
    exists = subprocess.run(['git', '-C', str(dest), 'cat-file', '-e', f'{commit}^{{commit}}'],
                            stderr=subprocess.DEVNULL).returncode == 0
    if not exists:
        git('config', 'remote.origin.promisor', 'true')
        git('config', 'remote.origin.partialclonefilter', 'blob:none')
        git('fetch', '--filter=blob:none', '--depth=1', 'origin', commit)
    git('checkout', '--quiet', '--detach', commit)


if __name__ == '__main__':
    for name, source in SOURCES.items():
        fetch(VENDOR / name, source)
    print('READY')
