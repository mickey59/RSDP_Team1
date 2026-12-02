import glob
import os
import re
import subprocess
import sys

SPAWN = {'one_block': ('0.08', '0.0')}
DEFAULT_SPAWN = ('0.0', '1.65')


def find_partition():
    # run_simulation.sh uses a random partition, so read it from the running gz process.
    if os.environ.get('GZ_PARTITION'):
        return os.environ['GZ_PARTITION']
    partitions = set()
    for path in glob.glob('/proc/[0-9]*/environ'):
        try:
            with open(path, 'rb') as f:
                env = f.read().split(b'\0')
            cmdline = open(path.replace('environ', 'cmdline'), 'rb').read()
        except OSError:
            continue
        if b'gz' in cmdline and b'sim' in cmdline:
            for item in env:
                if item.startswith(b'GZ_PARTITION='):
                    partitions.add(item.split(b'=', 1)[1].decode())
    if len(partitions) > 1:
        raise ValueError('Multiple Gazebo partitions found: ' + ', '.join(sorted(partitions))
                         + '. Set GZ_PARTITION to select one.')
    if partitions:
        return partitions.pop()
    return None


def gz_service(world, name, reqtype, req):
    result = subprocess.run(
        ['gz', 'service', '-s', f'/world/{world}/{name}', '--reqtype', reqtype,
         '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', req],
        capture_output=True, text=True)
    return result.returncode == 0 and 'true' in result.stdout


def find_world():
    out = subprocess.run(['gz', 'service', '-l'], capture_output=True, text=True).stdout
    match = re.search(r'/world/([^/\s]+)/control\b', out)
    return match.group(1) if match else None


def main():
    try:
        partition = find_partition()
    except ValueError as error:
        print(error, file=sys.stderr)
        return 1
    if partition:
        os.environ['GZ_PARTITION'] = partition
    world = sys.argv[1] if len(sys.argv) > 1 else find_world()
    if not world:
        print('No running Gazebo world found.', file=sys.stderr)
        return 1

    gz_service(world, 'remove', 'gz.msgs.Entity', 'name: "leo_rover" type: MODEL')
    if not gz_service(world, 'control', 'gz.msgs.WorldControl', 'reset: {all: true}'):
        print('World reset failed.', file=sys.stderr)
        return 1

    x, z = SPAWN.get(world, DEFAULT_SPAWN)
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', world,
                    '-topic', 'robot_description', '-name', 'leo_rover', '-x', x, '-z', z])
    print(f'Reset world "{world}".')
    return 0


if __name__ == '__main__':
    sys.exit(main())
