#!/usr/bin/env python3
"""Source-distribution interfaces: Git filtering, map routing and dry build preview."""
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SourceDistribution(unittest.TestCase):
    def test_explicit_map_and_optional_cache_are_preserved(self):
        with tempfile.TemporaryDirectory(prefix='navigation source with spaces ') as directory:
            tool = Path(directory) / 'tool'
            tool.mkdir()
            wrapper = tool / 'start_narrow_map_navigation.sh'
            shutil.copy2(ROOT / 'tool' / wrapper.name, wrapper)
            capture = tool / 'start_map_navigation.sh'
            capture.write_text('#!/usr/bin/env python3\nimport json,sys\nprint(json.dumps(sys.argv[1:]))\n')
            capture.chmod(0o755)
            for extra in ([], ['map_cache_dir:=/tmp/custom site cache']):
                with self.subTest(extra=extra):
                    result = subprocess.check_output(['bash', str(wrapper),
                        'pcd_file:=/tmp/another site/edited.pcd', *extra], text=True)
                    values = dict(x.split(':=', 1) for x in json.loads(result))
                    self.assertEqual(values['pcd_file'], '/tmp/another site/edited.pcd')
                    if extra:
                        self.assertEqual(values['map_cache_dir'], '/tmp/custom site cache')
                    else:
                        self.assertNotIn('map_cache_dir', values)

    def test_git_ignores_data_and_local_settings_but_keeps_core_headers(self):
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory)
            shutil.copy2(ROOT.parents[1] / '.gitignore', work / '.gitignore')
            subprocess.run(['git', 'init', '-q', str(work)], check=True)
            ignored = ['publish/modules/build/test.o', 'publish/modules/install/test.so', 'publish/modules/PCD/site.pcd',
                       'publish/modules/config/robot_hardware.yaml', 'publish/modules/src/FAST_LIO_ROS2/Log/pos_log.txt']
            kept = ['publish/modules/config/robot_hardware.example.yaml',
                    'publish/modules/src/FastDEM/fastdem/lib/nanoPCL/include/nanopcl/core.hpp',
                    'publish/modules/src/FastDEM/fastdem/lib/nanoPCL/include/nanopcl/core/types.hpp']
            for path in ignored + kept:
                with self.subTest(path=path):
                    code = subprocess.run(['git', 'check-ignore', '--no-index', path],
                                          cwd=work, capture_output=True).returncode
                    self.assertEqual(code, 0 if path in ignored else 1)

    def test_build_preview_needs_no_ros_or_outputs(self):
        with tempfile.TemporaryDirectory(prefix='build preview with spaces ') as directory:
            work = Path(directory)
            (work / 'tool').mkdir()
            script = work / 'tool/build_workspace.sh'
            shutil.copy2(ROOT / 'tool/build_workspace.sh', script)
            result = subprocess.run(['bash', str(script), '--dry-run'],
                                    check=True, capture_output=True, text=True)
            self.assertIn(str(work), result.stdout)
            self.assertIn('MemoryMax=3500M', result.stdout)
            self.assertIn('MemorySwapMax=0', result.stdout)
            self.assertIn('--executor sequential', result.stdout)
            self.assertIn('CMAKE_BUILD_PARALLEL_LEVEL=1', result.stdout)
            self.assertFalse((work / 'build').exists())
            self.assertFalse((work / 'install').exists())


if __name__ == '__main__':
    unittest.main()
