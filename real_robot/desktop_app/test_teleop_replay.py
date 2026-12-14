import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

import pyarrow as pa
import pyarrow.parquet as parquet

import teleop_replay as replay


class EpisodeTests(unittest.TestCase):
    def test_optional_numeric_channels_include_gaps_and_are_read_from_parquet(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            shard = root / "data/chunk-000/file-000.parquet"
            shard.parent.mkdir(parents=True)
            parquet.write_table(pa.table({
                "timestamp": [0., .1, .2, 0.],
                "episode_index": [7, 7, 7, 8],
                "frame_index": [0, 1, 2, 0],
                "action": [[.1], [.2], [.3], [.9]],
                "observation.state": [[.15], [.21], [.28], [.99]],
                "observation.effort": [0.25, None, .6, 1.],
                "observation.wrench": [[1., 2., 3.], [2., 3., 4.], [3., 4., 5.], [4., 5., 6.]],
                "force_status": ["ok", "ok", "ok", "ok"],
            }), shard)
            info = {"fps": 10, "features": {
                "action": {"names": ["left_elbow_joint.pos"]},
                "observation.state": {"names": ["left_elbow_joint"]},
                "observation.wrench": {"names": ["Fx", "Fy", "Fz"]},
            }}
            episode = {"episode_index": 7, "length": 3, "data_chunk_index": 0, "data_file_index": 0}
            with patch.object(replay, "transcode") as convert:
                result = replay.prepare_episode(root, info, episode, root)
            convert.assert_not_called()
            self.assertEqual(result["cameras"], [])
            self.assertEqual(result["times"], [0., .1, .2])
            self.assertEqual(result["tracks"]["action"]["values"], [[.1], [.2], [.3]])
            self.assertEqual(result["tracks"]["observation.state"]["values"], [[.15], [.21], [.28]])
            self.assertEqual(result["tracks"]["observation.effort"]["values"], [[.25], [None], [.6]])
            self.assertEqual(result["tracks"]["observation.wrench"]["names"], ["Fx", "Fy", "Fz"])
            self.assertNotIn("force_status", result["tracks"])

    def test_three_views_are_ordered_and_preserve_their_own_shard_offsets(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            shard = root / "data/chunk-000/file-000.parquet"
            shard.parent.mkdir(parents=True)
            parquet.write_table(pa.table({"timestamp": [0., .1], "episode_index": [0, 0],
                                          "frame_index": [0, 1], "action": [[0.], [0.]]}), shard)
            info = {"fps": 10, "features": {}}
            episode = {"episode_index": 0, "length": 2, "data_chunk_index": 0, "data_file_index": 0}
            for index, view in enumerate(("right_wrist", "left_wrist", "head_front")):
                source = root / ("videos/" + view) / "chunk-000/file-000.mp4"
                source.parent.mkdir(parents=True)
                source.touch()
                info["features"]["observation.images." + view] = {"dtype": "video"}
                prefix = "video_" + view + "_"
                episode.update({prefix + "chunk_index": 0, prefix + "file_index": 0,
                                prefix + "from_index": index * 2 + 1, prefix + "to_index": index * 2 + 3})
            info["features"]["observation.images.absent"] = {"dtype": "video"}
            episode["videos/observation.images.absent/chunk_index"] = None
            with patch.object(replay, "transcode", side_effect=lambda *args: .2) as transcode:
                result = replay.prepare_episode(root, info, episode, root)
            self.assertEqual([item["name"] for item in result["cameras"]],
                             ["head_front", "left_wrist", "right_wrist"])
            self.assertEqual([call.args[0].start for call in transcode.call_args_list], [.5, .3, .1])
            self.assertEqual([item["file"] for item in result["cameras"]],
                             ["camera-0.mp4", "camera-1.mp4", "camera-2.mp4"])


if __name__ == "__main__":
    unittest.main()
