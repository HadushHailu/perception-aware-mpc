import tempfile
from pathlib import Path
import unittest
from perception_mpc.analysis.lossless_episode_archive import pack_verified,verify_archive

class ArchiveTests(unittest.TestCase):
    def test_bytes_preserved_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);source=root/'case';source.mkdir();(source/'binary').write_bytes(bytes(range(256))*100)
            archive=root/'episode.tar.gz';r=pack_verified(source,archive)
            self.assertTrue(verify_archive(archive,r['files']));self.assertTrue((source/'binary').exists())
            with self.assertRaises(FileExistsError):pack_verified(source,archive)
            bad=dict(r['files']);bad['binary']='0'*64
            with self.assertRaises(ValueError):verify_archive(archive,bad)
    def test_reject_symlink_and_nested_archive(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);source=root/'case';source.mkdir();(source/'file').write_text('data')
            with self.assertRaises(ValueError):pack_verified(source,source/'self.tar.gz')
            (source/'link').symlink_to(source/'file')
            with self.assertRaises(ValueError):pack_verified(source,root/'bad.tar.gz')

if __name__=='__main__':unittest.main()
