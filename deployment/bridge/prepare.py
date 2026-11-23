"""Prepare a project-owned bridge build tree; never write to sairol_ws."""
import argparse
import io
from pathlib import Path
import shutil
import subprocess
import tarfile


def main():
    project = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=project.parent / 'sairol_ws/src/humanoid_bridge')
    args = parser.parse_args()
    source = args.source.resolve()
    destination = project / 'outputs/bridge_ws/src/humanoid_bridge'
    revision = subprocess.check_output(['git', '-C', str(source), 'rev-parse', 'HEAD'], text=True).strip()
    archive = subprocess.check_output(['git', '-C', str(source), 'archive', revision])
    destination.mkdir(parents=True, exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(archive)) as contents:
        contents.extractall(destination, filter='data')
    shutil.copy2(Path(__file__).parent / 'overrides/motor_crc_hg.cpp',
                 destination / 'robot_bridge/src/common/motor_crc_hg.cpp')
    (destination.parent.parent / 'source_revision.txt').write_text(revision + '\n')
    print(f'Prepared {destination} from {revision}; CRC override applied.')


if __name__ == '__main__':
    main()
