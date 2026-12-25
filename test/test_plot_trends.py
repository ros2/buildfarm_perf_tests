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

import json
import os
import tempfile
import unittest

from buildfarm_perf_tests.trends import _plot_group_figure
from buildfarm_perf_tests.trends import collect_build_metrics
from buildfarm_perf_tests.trends import render_trend_plots
from buildfarm_perf_tests.trends import RMW_COLORS
from buildfarm_perf_tests.trends import series_style
from buildfarm_perf_tests.trends import update_history
import matplotlib.colors as mcolors
import matplotlib.pyplot as plt
import pandas as pd

plt.switch_backend('agg')


def _write_json(path, payload):
    with open(path, 'w', encoding='utf-8') as json_file:
        json.dump(payload, json_file)


class TestPlotTrends(unittest.TestCase):

    def tearDown(self):
        plt.close('all')

    def test_series_style_known_and_fallback(self):
        color, linestyle, marker = series_style('rmw_fastrtps_cpp_async')
        self.assertEqual(color, RMW_COLORS['rmw_fastrtps_cpp'])
        self.assertEqual(linestyle, '-')
        self.assertEqual(marker, 'o')

        color, linestyle, marker = series_style('rmw_cyclonedds_cpp_sync')
        self.assertEqual(color, RMW_COLORS['rmw_cyclonedds_cpp'])
        self.assertEqual(linestyle, '--')
        self.assertEqual(marker, 'o')

        color, linestyle, marker = series_style('rmw_connext_cpp_async')
        self.assertEqual(color, RMW_COLORS['rmw_connext_cpp'])
        self.assertEqual(linestyle, '-')
        self.assertEqual(marker, 'o')

        color, linestyle, marker = series_style('rmw_zenoh_cpp_async')
        self.assertEqual(color, RMW_COLORS['rmw_zenoh_cpp'])
        self.assertEqual(linestyle, '-')
        self.assertEqual(marker, 'o')

        color, linestyle, marker = series_style('FastRTPS_sync')
        self.assertEqual(color, RMW_COLORS['FastRTPS'])
        self.assertEqual(linestyle, '--')
        self.assertEqual(marker, '^')

        # Unknown RMW maps deterministically to the same color across calls.
        unknown_1 = series_style('rmw_custom_dds_async')
        unknown_2 = series_style('rmw_custom_dds_sync')
        self.assertEqual(unknown_1[0], unknown_2[0])
        self.assertEqual(unknown_1[1], '-')
        self.assertEqual(unknown_2[1], '--')

    def test_update_history_accumulates_deduplicates_and_trims(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            history_csv = os.path.join(tmpdir, 'trend_history.csv')
            row_b1 = [{
                'build_id': '1',
                'suite': 'node_spinning',
                'group': 'all',
                'metric': 'cpu_usage',
                'unit': 'percent',
                'series': 'rmw_fastrtps_cpp_async',
                'value': 1.5,
            }]
            df1 = update_history(None, history_csv, row_b1, max_builds=2)
            self.assertEqual(list(df1['build_id']), ['1'])

            row_b2 = [{**row_b1[0], 'build_id': '2', 'value': 2.0}]
            df2 = update_history(history_csv, history_csv, row_b2, max_builds=2)
            self.assertEqual(list(df2['build_id']), ['1', '2'])

            # Re-running build 2 replaces its previous value instead of duplicating.
            row_b2_dup = [{**row_b1[0], 'build_id': '2', 'value': 2.5}]
            df2_dup = update_history(history_csv, history_csv, row_b2_dup, max_builds=2)
            self.assertEqual(len(df2_dup), 2)
            val_b2 = df2_dup[df2_dup['build_id'] == '2']['value'].iloc[0]
            self.assertAlmostEqual(val_b2, 2.5)

            # Adding build 3 trims build 1 when max_builds=2.
            row_b3 = [{**row_b1[0], 'build_id': '3', 'value': 3.0}]
            df3 = update_history(history_csv, history_csv, row_b3, max_builds=2)
            self.assertEqual(sorted(df3['build_id'].unique()), ['2', '3'])

    def test_collect_and_render_all_suites_without_async_sync_collision(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            results_dir = os.path.join(tmpdir, 'results')
            out_dir = os.path.join(tmpdir, 'trends')
            history_csv = os.path.join(results_dir, 'trend_history.csv')
            os.makedirs(results_dir)

            _write_json(
                os.path.join(
                    results_dir,
                    'performance_test_results_rmw_fastrtps_cpp_async_Array1k.benchmark.json',
                ),
                {
                    'buildfarm_perf_tests.buildfarm_perf_tests.performance': {
                        'rmw_fastrtps_cpp_Array1k': {
                            'parameters': {'runtime': {'value': '5', 'unit': 's'}},
                            'average_single_trip_time': {'dblValue': 0.12, 'unit': 'ms'},
                            'lost_messages': {'intValue': 0},
                        }
                    }
                },
            )
            _write_json(
                os.path.join(
                    results_dir,
                    'performance_test_results_rmw_fastrtps_cpp_sync_Array1k.benchmark.json',
                ),
                {
                    'buildfarm_perf_tests.buildfarm_perf_tests.performance': {
                        'rmw_fastrtps_cpp_Array1k': {
                            'average_single_trip_time': {'dblValue': 0.18, 'unit': 'ms'},
                            'lost_messages': {'intValue': 1},
                        }
                    }
                },
            )
            _write_json(
                os.path.join(
                    results_dir,
                    'performance_test_two_process_results_FastRTPS_sync_Array1k.benchmark.json',
                ),
                {
                    'buildfarm_perf_tests.buildfarm_perf_tests.performance_two_process': {
                        'FastRTPS_Array1k': {
                            'average_single_trip_time': {'dblValue': 0.25, 'unit': 'ms'},
                        }
                    }
                },
            )
            _write_json(
                os.path.join(
                    results_dir,
                    'overhead_node_test_results_rmw_cyclonedds_cpp_sync.benchmark.json',
                ),
                {
                    'buildfarm_perf_tests.buildfarm_perf_tests.spinning': {
                        'rmw_cyclonedds_cpp': {
                            'cpu_usage': {'dblValue': 2.5, 'unit': 'percent'},
                        }
                    }
                },
            )
            _write_json(
                os.path.join(
                    results_dir,
                    'overhead_test_results_rmw_fastrtps_cpp_async_rmw_zenoh_cpp_ROS2_pub'
                    '.benchmark.json',
                ),
                {
                    'buildfarm_perf_tests.buildfarm_perf_tests.pub_sub': {
                        'Publisher-rmw_fastrtps_cpp_Subscriber-rmw_zenoh_cpp': {
                            'average_round_trip_time': {'dblValue': 0.42, 'unit': 'ms'},
                        }
                    }
                },
            )

            rows = collect_build_metrics(results_dir, build_id='1')
            p1_series = {r['series'] for r in rows if r['suite'] == 'performance_1p'}
            self.assertEqual(p1_series, {'rmw_fastrtps_cpp_async', 'rmw_fastrtps_cpp_sync'})

            history_df = update_history(None, history_csv, rows, max_builds=10)
            pngs = render_trend_plots(history_df, out_dir)
            names = {os.path.basename(p) for p in pngs}
            self.assertEqual(names, {
                'trend_node_spinning.png',
                'trend_performance_1p_Array1k.png',
                'trend_performance_2p_Array1k.png',
                'trend_pub_sub_rmw_fastrtps_cpp_async_pub.png',
            })
            for path in pngs:
                self.assertGreater(os.path.getsize(path), 0)

    def test_colors_stay_invariant_when_rmw_is_removed(self):
        rows = []
        for build_id in ('1', '2'):
            for series, val in (
                ('rmw_fastrtps_cpp_async', float(build_id)),
                ('rmw_cyclonedds_cpp_sync', float(build_id) + 1.0),
                ('rmw_zenoh_cpp_async', float(build_id) + 2.0),
            ):
                rows.append({
                    'build_id': build_id,
                    'suite': 'performance_1p',
                    'group': 'Array1k',
                    'metric': 'average_single_trip_time',
                    'unit': 'ms',
                    'series': series,
                    'value': val,
                })
        df_full = pd.DataFrame(rows)
        fig_full = _plot_group_figure('performance_1p', 'Array1k', df_full, ['1', '2'])
        self.assertEqual(len(fig_full.legends), 1)
        self.assertTrue(all(ax.get_legend() is None for ax in fig_full.axes))
        colors_full = {
            line.get_label(): mcolors.to_hex(line.get_color()).upper()
            for line in fig_full.axes[0].get_lines()
        }
        plt.close(fig_full)

        df_reduced = df_full[df_full['series'] != 'rmw_cyclonedds_cpp_sync']
        fig_reduced = _plot_group_figure('performance_1p', 'Array1k', df_reduced, ['1', '2'])
        colors_reduced = {
            line.get_label(): mcolors.to_hex(line.get_color()).upper()
            for line in fig_reduced.axes[0].get_lines()
        }
        plt.close(fig_reduced)

        self.assertEqual(colors_reduced['rmw_fastrtps_cpp_async'],
                         colors_full['rmw_fastrtps_cpp_async'])
        self.assertEqual(colors_reduced['rmw_zenoh_cpp_async'],
                         colors_full['rmw_zenoh_cpp_async'])
        self.assertEqual(colors_reduced['rmw_fastrtps_cpp_async'],
                         RMW_COLORS['rmw_fastrtps_cpp'])
        self.assertEqual(colors_reduced['rmw_zenoh_cpp_async'],
                         RMW_COLORS['rmw_zenoh_cpp'])


if __name__ == '__main__':
    unittest.main()
