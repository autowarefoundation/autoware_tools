"""Checks for Lichtblick scene integration with the composite timeline."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import cv2
from generate_bag_video import Bag
from generate_bag_video import CameraSource
from generate_bag_video import FPS
from generate_bag_video import NSEC
from generate_bag_video import Timeline
from generate_bag_video import align_lichtblick
from generate_bag_video import filtered_download_topics
from generate_bag_video import lichtblick_mcap_files
from generate_bag_video import lichtblick_topics
import numpy as np


class TestLichtblickVideo(unittest.TestCase):
    def test_layout_topics_include_custom_panel_inputs(self):
        with tempfile.TemporaryDirectory() as directory:
            layout = Path(directory) / "layout.json"
            layout.write_text(
                json.dumps(
                    {
                        "configById": {
                            "3D!a": {"topics": {"/points": {"visible": True}}},
                            "Custom!b": {"topic": "/autoware/custom"},
                        }
                    }
                )
            )
            self.assertEqual(lichtblick_topics(layout), {"/points", "/autoware/custom"})

    def test_webauto_download_includes_layout_and_converter_topics(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            layout = root / "layout.json"
            layout.write_text('{"configById":{"3D!a":{"topics":{"/points":{}}}}}')
            plot = root / "plot.yaml"
            plot.write_text("metrics: []\n")
            args = SimpleNamespace(
                visualizer="lichtblick",
                lichtblick_layout=layout,
                lichtblick_topic=["/autoware/converter_input"],
                vehicle_model=None,
                trajectory_topic=None,
                mppi_trajectory_topic=None,
                start_before_motion_s=None,
                birdseye=False,
                plot_config=plot,
            )
            topics = filtered_download_topics(
                args, [CameraSource("camera", "Camera", "/image", None)]
            )
            self.assertTrue(
                {"/points", "/autoware/converter_input", "/image", "/tf", "/tf_static"} <= topics
            )

    def test_ros_bag_directory_expands_storage_files_in_metadata_order(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "part_0.mcap").touch()
            (root / "part_1.mcap").touch()
            (root / "metadata.yaml").write_text(
                "rosbag2_bagfile_information:\n"
                "  relative_file_paths:\n"
                "    - part_1.mcap\n"
                "    - part_0.mcap\n"
            )
            bag = Bag(root, 0, NSEC, {})
            self.assertEqual(
                lichtblick_mcap_files([bag]),
                [root / "part_1.mcap", root / "part_0.mcap"],
            )

    def test_alignment_trims_leading_frames_and_repeats_final_frame(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            capture = root / "capture.mp4"
            output = root / "aligned.mp4"
            size = (1440, 1080)
            writer = cv2.VideoWriter(str(capture), cv2.VideoWriter_fourcc(*"mp4v"), FPS, size)
            self.assertTrue(writer.isOpened())
            for level in (20, 70, 120):
                writer.write(np.full((size[1], size[0], 3), level, dtype=np.uint8))
            writer.release()

            timeline = Timeline(NSEC // FPS, 4 * NSEC // FPS)
            align_lichtblick(capture, output, timeline, 0)
            reader = cv2.VideoCapture(str(output))
            values = []
            while True:
                ok, image = reader.read()
                if not ok:
                    break
                values.append(int(image[0, 0, 0]))
            reader.release()
            self.assertEqual(len(values), timeline.count)
            self.assertAlmostEqual(values[0], 70, delta=8)
            self.assertAlmostEqual(values[-1], 120, delta=8)


if __name__ == "__main__":
    unittest.main()
