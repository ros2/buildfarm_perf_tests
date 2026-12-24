# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import re
import unittest

from buildfarm_perf_tests.test_results import PLOT_COLORS
import matplotlib.colors as mcolors
import matplotlib.pyplot as plt
import pandas as pd

plt.switch_backend('agg')

HEX_COLOR_RE = re.compile(r'^#[0-9A-F]{6}$')

MULTI_SERIES_PLOTS = (
    (
        'latency_min (ms)',
        'latency_max (ms)',
        'latency_mean (ms)',
        'latency_p95 (ms)',
        'latency_variance (ms) * 100',
        'maxrss (Mb)',
    ),
    (
        'data_received Mbits/s',
        'data_received Mbits/s (P95)',
    ),
    (
        'received',
        'sent',
        'lost',
    ),
)

SINGLE_SERIES_PLOTS = (
    'cpu_usage (%)',
    'virtual memory (Mb)',
    'physical memory (Mb)',
    'resident anonymous memory (Mb)',
)


class TestPlotColors(unittest.TestCase):

    def tearDown(self):
        plt.close('all')

    def test_all_plotted_columns_have_valid_unique_colors(self):
        for group in MULTI_SERIES_PLOTS:
            colors = [PLOT_COLORS[col] for col in group]
            for color in colors:
                self.assertRegex(color, HEX_COLOR_RE)
            self.assertEqual(len(colors), len(set(colors)))

        for col in SINGLE_SERIES_PLOTS:
            self.assertRegex(PLOT_COLORS[col], HEX_COLOR_RE)

    def test_line_and_secondary_y_plot_colors(self):
        primary_cols = [
            'latency_min (ms)',
            'latency_max (ms)',
            'latency_mean (ms)',
            'latency_p95 (ms)',
            'latency_variance (ms) * 100',
        ]
        secondary_col = 'maxrss (Mb)'
        df = pd.DataFrame({
            'T_experiment': [1, 2],
            **{col: [1.0, 2.0] for col in primary_cols + [secondary_col]},
        })

        ax = df[['T_experiment'] + primary_cols + [secondary_col]].plot(
            x='T_experiment', secondary_y=[secondary_col], color=PLOT_COLORS)

        rendered_primary = [mcolors.to_hex(line.get_color()).upper() for line in ax.get_lines()]
        rendered_secondary = [
            mcolors.to_hex(line.get_color()).upper() for line in ax.right_ax.get_lines()
        ]
        self.assertEqual(rendered_primary, [PLOT_COLORS[col] for col in primary_cols])
        self.assertEqual(rendered_secondary, [PLOT_COLORS[secondary_col]])

    def test_bar_plot_colors(self):
        bar_cols = ['received', 'sent', 'lost']
        df = pd.DataFrame({col: [10, 20] for col in bar_cols})

        ax = df.plot(kind='bar', y=bar_cols, color=PLOT_COLORS)
        rendered = [
            mcolors.to_hex(container.patches[0].get_facecolor()).upper()
            for container in ax.containers
        ]
        self.assertEqual(rendered, [PLOT_COLORS[col] for col in bar_cols])


if __name__ == '__main__':
    unittest.main()
