"""Offline installer and release-copy checks using only disposable directories"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'tools/install'), str(ROOT / 'packaging/linux')]
from provenance import installed_content, profile_defaults, profile_hashes
from runner import InstallError, preserve_profiles
import stage


class ProfileInstall(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.prefix = self.root / 'install/unified/fixture'
        self.runner = SimpleNamespace(root=self.root, prefix=self.prefix, state=self.root / '.install',
                                      plan=SimpleNamespace(robot='dm_arm', ros2=False))
        self.runner.state.mkdir()
        for source in profile_defaults(ROOT).values():
            path = self.root / source.relative_to(ROOT)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('write_enabled: false\n')
        self.defaults = profile_defaults(self.root)
        self.assertEqual(len(self.defaults), 9)
        self.assertIn('share/seeed_b601_dm_description/config/ros2_controllers.yaml', self.defaults)
        self.name = next(key for key in self.defaults if key.endswith('-Soft.yaml'))
        self.soft = self.prefix / self.name
        self.local = 'write_enabled: true\nport: private\n'
        self.install_defaults()

    def install_defaults(self):
        for name, source in self.defaults.items():
            path = self.prefix / name
            path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, path)

    def receipt(self):
        return {'native_receipt': {'profile_defaults': profile_hashes(self.defaults),
                                   'installed_sha256': installed_content(self.prefix, self.defaults)}}

    def test_upgrade_keeps_edits_and_refreshes_untouched_defaults(self):
        self.soft.write_text(self.local)
        with preserve_profiles(self.runner):
            self.install_defaults()
        self.assertEqual(self.soft.read_text(), self.local)
        for source in self.defaults.values():
            source.write_text('write_enabled: false\nrevision: 2\n')
        with preserve_profiles(self.runner):
            shutil.rmtree(self.prefix)
            self.install_defaults()
        for name, source in self.defaults.items():
            self.assertEqual((self.prefix / name).read_text(),
                             self.local if name == self.name else source.read_text())
        self.assertFalse(any(self.runner.state.glob('profiles-*/')))

    def test_interrupted_clean_rebuild_restores_configuration(self):
        self.soft.write_text(self.local)
        before = installed_content(self.prefix)
        with self.assertRaises(KeyboardInterrupt):
            with preserve_profiles(self.runner):
                shutil.rmtree(self.prefix)
                raise KeyboardInterrupt
        self.assertEqual(installed_content(self.prefix), before)

    def test_release_never_copies_local_edits_and_checks_other_files(self):
        manifest = self.receipt()
        for name in self.defaults:
            (self.prefix / name).write_text(self.local)
        self.assertEqual(self.receipt(), manifest)
        target = self.root / 'out'
        real_copy = shutil.copy2

        def copy(source, destination):
            self.assertNotIn(self.local, Path(source).read_text())
            return real_copy(source, destination)

        with patch.object(stage.shutil, 'copy2', copy):
            stage.copy_native(self.root, self.prefix, target, manifest)
        self.assertEqual(self.soft.read_text(), self.local)
        for name, source in self.defaults.items():
            self.assertEqual((target / name).read_bytes(), source.read_bytes())
        (self.prefix / 'other').write_text('changed')
        self.assertNotEqual(self.receipt(), manifest)
        with self.assertRaises(SystemExit):
            stage.copy_native(self.root, self.prefix, self.root / 'changed', manifest)

    def test_stale_source_or_extra_config_rejected(self):
        manifest = self.receipt()
        self.soft.with_suffix('.yaml.bak').write_text(self.local)
        with self.assertRaises(SystemExit):
            stage.copy_native(self.root, self.prefix, self.root / 'extra', manifest)
        self.defaults[self.name].write_text('new version')
        with self.assertRaises(SystemExit):
            stage.release_defaults(self.root, self.prefix, manifest)

    def test_reinstalled_local_source_changes_are_not_release_defaults(self):
        def git(*args):
            subprocess.run(['git', *args], cwd=self.root, check=True, capture_output=True)
        git('init', '--quiet')
        git('add', 'src')
        git('-c', 'user.name=Test', '-c', 'user.email=test@example.invalid',
            'commit', '--quiet', '--no-gpg-sign', '-m', '初始配置')
        stage.release_defaults(self.root, self.prefix, self.receipt())
        self.defaults[self.name].write_text(self.local)
        with self.assertRaises(SystemExit):
            stage.release_defaults(self.root, self.prefix, self.receipt())

    def test_reject_links_without_writing_outside(self):
        manifest = self.receipt()
        outside = self.root / 'outside'
        outside.write_text(self.local)
        self.soft.unlink()
        self.soft.symlink_to(outside)
        with self.assertRaises(OSError):
            with preserve_profiles(self.runner):
                self.fail('must refuse before installation')
        with self.assertRaises(OSError):
            stage.release_defaults(self.root, self.prefix, manifest)
        self.soft.unlink()
        folder = self.soft.parent
        folder.rename(self.root / 'escape')
        folder.symlink_to(self.root / 'escape', target_is_directory=True)
        with self.assertRaises(OSError):
            stage.release_defaults(self.root, self.prefix, manifest)
        self.assertEqual(outside.read_text(), self.local)

    def test_legacy_catalogue_upgrades_only_the_unmodified_release(self):
        name = 'share/serial_arm_robot_profiles/config/robot_profiles.yaml'
        source = profile_defaults(ROOT)[name]
        try:
            legacy = subprocess.check_output(['git', 'show', 'v0.6.3:' + str(source.relative_to(ROOT))],
                                             cwd=ROOT, stderr=subprocess.DEVNULL)
        except (FileNotFoundError, subprocess.CalledProcessError):
            self.skipTest('v0.6.3 release tag unavailable')
        self.defaults[name].write_bytes(source.read_bytes())
        target = self.prefix / name
        for data in (legacy, legacy + b'# custom\n'):
            for record in self.runner.state.glob('profile-defaults-*.json'):
                record.unlink()
            target.write_bytes(data)
            with preserve_profiles(self.runner):
                self.install_defaults()
            self.assertEqual(target.read_bytes(), source.read_bytes() if data == legacy else data)
        self.assertIn('Seeed-B601-DM-Soft', source.read_text())

    def ros_links(self):
        for name, source in self.defaults.items():
            target = self.prefix / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.unlink(missing_ok=True)
            target.symlink_to(source)

    def test_ros_install_detaches_all_links_and_preserves_edits_on_reinstall(self):
        self.runner.plan.ros2 = True
        shutil.rmtree(self.prefix)
        with preserve_profiles(self.runner):
            self.ros_links()
        for name, source in self.defaults.items():
            target = self.prefix / name
            self.assertFalse(target.is_symlink())
            self.assertEqual(target.read_bytes(), source.read_bytes())
        self.soft.write_text(self.local)
        with preserve_profiles(self.runner):
            self.ros_links()
        self.assertFalse(self.soft.is_symlink())
        self.assertEqual(self.soft.read_text(), self.local)
        self.assertEqual(self.defaults[self.name].read_text(), 'write_enabled: false\n')

    def test_failed_ros_reinstall_restores_user_file_without_writing_through_link(self):
        self.runner.plan.ros2 = True
        self.ros_links()
        self.soft.unlink()
        self.soft.write_text(self.local)
        with self.assertRaises(KeyboardInterrupt):
            with preserve_profiles(self.runner):
                self.ros_links()
                raise KeyboardInterrupt
        self.assertFalse(self.soft.is_symlink())
        self.assertEqual(self.soft.read_text(), self.local)
        self.assertEqual(self.defaults[self.name].read_text(), 'write_enabled: false\n')

    def test_link_introduced_during_install_retains_backup_and_restores_other_files(self):
        first = next(iter(self.defaults))
        self.soft.write_text(self.local)
        target = self.prefix / first
        target.write_text('original')
        outside = self.root / 'untouched'
        outside.write_text('outside')
        with self.assertRaisesRegex(InstallError, '已保留备份'):
            with preserve_profiles(self.runner):
                self.install_defaults()
                target.unlink()
                target.symlink_to(outside)
        backup, = self.runner.state.glob('profiles-*/')
        self.assertEqual((backup / first).read_text(), 'original')
        self.assertEqual(outside.read_text(), 'outside')
        self.assertEqual(self.soft.read_text(), self.local)


if __name__ == '__main__':
    unittest.main()
