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

import argparse
import json
import math
import os
import re
import zlib

import matplotlib.pyplot as plt
import pandas as pd

plt.switch_backend('agg')

# Okabe-Ito + high-contrast accents for consistent RMW colors across trend plots.
RMW_COLORS = {
    'rmw_fastrtps_cpp': '#0072B2',
    'rmw_fastrtps_dynamic_cpp': '#56B4E9',
    'rmw_cyclonedds_cpp': '#009E73',
    'rmw_connext_cpp': '#E69F00',
    'rmw_connextdds': '#E69F00',
    'rmw_zenoh_cpp': '#CC79A7',
    'rmw_opensplice_cpp': '#D55E00',
    'FastRTPS': '#332288',
    'CycloneDDS': '#117733',
}

FALLBACK_RMW_COLORS = (
    '#0072B2',
    '#E69F00',
    '#009E73',
    '#D55E00',
    '#CC79A7',
    '#56B4E9',
    '#332288',
    '#000000',
)

HISTORY_COLUMNS = ['build_id', 'suite', 'group', 'metric', 'unit', 'series', 'value']

_BENCHMARK_PATTERNS = (
    (
        'performance_2p',
        re.compile(
            r'^performance_test_two_process_results_(.+?)_(async|sync)_([^_]+)\.benchmark\.json$'
        ),
    ),
    (
        'performance_1p',
        re.compile(
            r'^performance_test_results_(.+?)_(async|sync)_([^_]+)\.benchmark\.json$'
        ),
    ),
    (
        'node_spinning',
        re.compile(
            r'^overhead_node_test_results_(.+?)_(async|sync)\.benchmark\.json$'
        ),
    ),
    (
        'pub_sub',
        re.compile(
            r'^overhead_test_results_(.+?)_(async|sync)_(.+?)_ROS2_(pub|sub)\.benchmark\.json$'
        ),
    ),
)


def series_style(series_name):
    """Return deterministic (color, linestyle, marker) for a series name."""
    if series_name.endswith('_sync'):
        base_rmw = series_name[:-5]
        linestyle = '--'
    elif series_name.endswith('_async'):
        base_rmw = series_name[:-6]
        linestyle = '-'
    else:
        base_rmw = series_name
        linestyle = '-'

    color = RMW_COLORS.get(base_rmw)
    if color is None:
        idx = zlib.crc32(base_rmw.encode('utf-8')) % len(FALLBACK_RMW_COLORS)
        color = FALLBACK_RMW_COLORS[idx]

    marker = '^' if base_rmw in ('FastRTPS', 'CycloneDDS') else 'o'
    return color, linestyle, marker


def _build_sort_key(build_id):
    text = str(build_id)
    if text.isdigit():
        return (0, int(text))
    return (1, text)


def collect_build_metrics(results_dir, build_id):
    """Collect metric rows from all *.benchmark.json files in results_dir."""
    rows = []
    if not os.path.isdir(results_dir):
        return rows

    build_id_str = str(build_id)
    for filename in sorted(os.listdir(results_dir)):
        if not filename.endswith('.benchmark.json'):
            continue

        matched_suite = None
        match = None
        for suite, pattern in _BENCHMARK_PATTERNS:
            match = pattern.match(filename)
            if match:
                matched_suite = suite
                break
        if matched_suite is None:
            continue

        if matched_suite in ('performance_1p', 'performance_2p'):
            rmw, sync, topic = match.groups()
            group = topic
            series = f'{rmw}_{sync}'
        elif matched_suite == 'node_spinning':
            rmw, sync = match.groups()
            group = 'all'
            series = f'{rmw}_{sync}'
        else:
            pub_rmw, sync, sub_rmw, role = match.groups()
            group = f'{pub_rmw}_{sync}_{role}'
            series = sub_rmw

        filepath = os.path.join(results_dir, filename)
        with open(filepath, 'r', encoding='utf-8') as json_file:
            data = json.load(json_file)

        for group_dict in data.values():
            if not isinstance(group_dict, dict):
                continue
            for test_dict in group_dict.values():
                if not isinstance(test_dict, dict):
                    continue
                for metric, entry in test_dict.items():
                    if metric == 'parameters' or not isinstance(entry, dict):
                        continue
                    if 'dblValue' in entry:
                        value = float(entry['dblValue'])
                    elif 'intValue' in entry:
                        value = float(entry['intValue'])
                    else:
                        continue
                    rows.append({
                        'build_id': build_id_str,
                        'suite': matched_suite,
                        'group': group,
                        'metric': metric,
                        'unit': entry.get('unit', ''),
                        'series': series,
                        'value': value,
                    })

    return rows


def update_history(previous_csv, output_csv, new_rows, max_builds=10):
    """Append new_rows to previous_csv, deduplicate by build_id, trim, and save."""
    if previous_csv and os.path.isfile(previous_csv) and os.path.getsize(previous_csv) > 0:
        history_df = pd.read_csv(
            previous_csv,
            dtype={'build_id': str, 'suite': str, 'group': str, 'metric': str,
                   'unit': str, 'series': str},
        )
        history_df['unit'] = history_df['unit'].fillna('')
    else:
        history_df = pd.DataFrame(columns=HISTORY_COLUMNS)

    if new_rows:
        new_df = pd.DataFrame(new_rows, columns=HISTORY_COLUMNS)
        new_df['build_id'] = new_df['build_id'].astype(str)
        current_build_ids = set(new_df['build_id'].unique())
        if history_df.empty:
            history_df = new_df.copy()
        else:
            history_df = history_df[~history_df['build_id'].astype(str).isin(current_build_ids)]
            history_df = pd.concat([history_df, new_df], ignore_index=True)

    if not history_df.empty:
        ordered_builds = sorted(
            history_df['build_id'].astype(str).unique(),
            key=_build_sort_key,
        )
        if max_builds and max_builds > 0:
            keep_builds = set(ordered_builds[-max_builds:])
            history_df = history_df[history_df['build_id'].astype(str).isin(keep_builds)].copy()

    output_dir = os.path.dirname(os.path.abspath(output_csv))
    os.makedirs(output_dir, exist_ok=True)
    history_df.to_csv(output_csv, index=False)
    return history_df


def _trend_filename(suite, group):
    if suite == 'node_spinning':
        return 'trend_node_spinning.png'
    return f'trend_{suite}_{group}.png'


def _plot_group_figure(suite, group, group_df, builds):
    """Build a matplotlib Figure for a single (suite, group) trend chart."""
    metrics = sorted(group_df['metric'].unique())
    ncols = 2 if len(metrics) > 1 else 1
    nrows = math.ceil(len(metrics) / ncols)
    unique_series = sorted(group_df['series'].unique())
    legend_cols = min(4, max(1, len(unique_series)))
    legend_rows = math.ceil(len(unique_series) / legend_cols) if unique_series else 0
    header_inches = 0.75 + 0.32 * legend_rows
    fig_height = 4 * nrows + header_inches
    fig, axes = plt.subplots(nrows, ncols, figsize=(12, fig_height), squeeze=False)
    build_to_x = {b: i for i, b in enumerate(builds)}
    legend_handles = {}

    for idx, metric in enumerate(metrics):
        ax = axes[idx // ncols][idx % ncols]
        metric_df = group_df[group_df['metric'] == metric]
        units = [u for u in metric_df['unit'].dropna().unique() if str(u)]
        unit = str(units[0]) if units else ''

        for series in sorted(metric_df['series'].unique()):
            series_df = metric_df[metric_df['series'] == series].dropna(subset=['value'])
            if series_df.empty:
                continue
            points = sorted(
                ((build_to_x[str(b)], float(v))
                 for b, v in zip(series_df['build_id'], series_df['value'])
                 if str(b) in build_to_x),
                key=lambda item: item[0],
            )
            if not points:
                continue
            xs = [p[0] for p in points]
            ys = [p[1] for p in points]
            color, linestyle, marker = series_style(series)
            line, = ax.plot(
                xs,
                ys,
                label=series,
                color=color,
                linestyle=linestyle,
                marker=marker,
            )
            legend_handles.setdefault(series, line)

        ax.set_title(metric)
        if unit:
            ax.set_ylabel(unit)
        ax.set_xlabel('Build')
        ax.set_xticks(range(len(builds)))
        ax.set_xticklabels(builds)
        ax.grid(True, linestyle=':', alpha=0.6)

    for idx in range(len(metrics), nrows * ncols):
        axes[idx // ncols][idx % ncols].set_visible(False)

    title = suite if suite == 'node_spinning' else f'{suite} ({group})'
    fig.suptitle(f'Trends: {title}', y=(fig_height - 0.2) / fig_height)
    top_rect = max(0.5, (fig_height - header_inches) / fig_height)
    if legend_handles:
        ordered_labels = sorted(legend_handles)
        fig.legend(
            [legend_handles[lbl] for lbl in ordered_labels],
            ordered_labels,
            loc='upper center',
            bbox_to_anchor=(0.5, (fig_height - 0.55) / fig_height),
            ncol=min(4, len(ordered_labels)),
            fontsize='small',
            frameon=True,
        )
    fig.tight_layout(rect=[0, 0, 1, top_rect])
    return fig


def render_trend_plots(history_df, output_dir):
    """Render one multi-panel trend PNG per (suite, group) into output_dir."""
    generated = []
    if history_df.empty:
        return generated

    os.makedirs(output_dir, exist_ok=True)
    df = history_df.copy()
    df['build_id'] = df['build_id'].astype(str)
    df['unit'] = df['unit'].fillna('')

    for (suite, group), group_df in sorted(df.groupby(['suite', 'group'])):
        builds = sorted(group_df['build_id'].unique(), key=_build_sort_key)
        fig = _plot_group_figure(suite, group, group_df, builds)
        out_path = os.path.join(output_dir, _trend_filename(suite, group))
        fig.savefig(out_path)
        plt.close(fig)
        generated.append(out_path)

    return generated


def _find_previous_history_csv(previous_history_dir):
    if not previous_history_dir:
        return None
    candidates = (
        os.path.join(
            previous_history_dir,
            'ws',
            'test_results',
            'buildfarm_perf_tests',
            'trend_history.csv',
        ),
        os.path.join(previous_history_dir, 'trend_history.csv'),
    )
    for path in candidates:
        if os.path.isfile(path):
            return path
    return None


def main(argv=None):
    """Collect current build benchmark metrics, update history CSV, and render trend PNGs."""
    parser = argparse.ArgumentParser(
        description='Aggregate buildfarm_perf_tests benchmarks and render trend PNGs.'
    )
    parser.add_argument(
        '--results-dir',
        required=True,
        help='Directory containing *.benchmark.json files.',
    )
    parser.add_argument(
        '--previous-history-dir',
        default=os.environ.get('PREVIOUS_ARTIFACTS_DIR', ''),
        help='Directory containing archived trend_history.csv from previous build.',
    )
    parser.add_argument(
        '--history-csv',
        default=None,
        help='Output rolling history CSV path (default: <results-dir>/trend_history.csv).',
    )
    parser.add_argument(
        '--output-dir',
        default=None,
        help='Output directory for trend PNGs (default: <results-dir>/trends).',
    )
    parser.add_argument(
        '--build-id',
        default=os.environ.get('BUILD_NUMBER', '0'),
        help='Build identifier for the current run.',
    )
    parser.add_argument(
        '--max-builds',
        type=int,
        default=10,
        help='Maximum number of builds to retain in trend_history.csv.',
    )
    args = parser.parse_args(argv)

    history_csv = args.history_csv or os.path.join(args.results_dir, 'trend_history.csv')
    output_dir = args.output_dir or os.path.join(args.results_dir, 'trends')
    previous_csv = _find_previous_history_csv(args.previous_history_dir)

    new_rows = collect_build_metrics(args.results_dir, args.build_id)
    history_df = update_history(previous_csv, history_csv, new_rows, max_builds=args.max_builds)
    render_trend_plots(history_df, output_dir)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
