"""Plot the Phase 3 offline summaries without accessing the raw datasets."""

import json
from pathlib import Path

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

RESULTS = Path(__file__).resolve().parent
THRESHOLDS = (8, 16, 24, 32)


def main():
    """Render one threshold-sensitivity figure per experiment."""
    for directory, title in (
        ('experiment-a', 'Experiment A · Underexposed'),
        ('experiment-b', 'Experiment B · Normal illumination'),
    ):
        source = RESULTS / directory / 'threshold-sensitivity'
        summaries = [
            json.loads((source / f'summary-{threshold}dn.json').read_text(encoding='utf-8'))
            for threshold in THRESHOLDS
        ]
        figure = Figure(figsize=(10, 6), layout='constrained')
        FigureCanvasAgg(figure)
        figure.suptitle(title)
        axes = figure.subplots(2, 2, sharex=True)
        for row, metric in enumerate(('brightened', 'colour_shifted')):
            median_key = f'median_{metric}_pixels'
            maximum_key = f'maximum_{metric}_pixels'
            median_axis, maximum_axis = axes[row]
            median_axis.plot(
                THRESHOLDS, [summary['continuous_100hz'][median_key] for summary in summaries],
                color='#8c3c12', marker='o',
            )
            for prefix, label, color, marker in (
                ('zero_', '0 Hz control', '#53565a', 'o'),
                ('triggered_', 'Triggered', '#006b83', 'x'),
            ):
                maxima = [
                    max(group[maximum_key] for name, group in summary.items()
                        if name.startswith(prefix))
                    for summary in summaries
                ]
                maximum_axis.plot(
                    THRESHOLDS, maxima, label=label, color=color, marker=marker,
                    linestyle='--' if prefix == 'triggered_' else '-',
                )
            median_axis.set_ylabel(metric.replace('_', ' ').capitalize() + ' pixels')
            median_axis.set_ylim(bottom=0)
            maximum_axis.set_yscale('symlog', linthresh=1)
            maximum_axis.set_ylim(bottom=-0.2)

        axes[0, 0].set_title('Continuous 100 Hz median')
        axes[0, 1].set_title('Triggered and control maxima')
        axes[0, 1].legend()
        for axis in axes.flat:
            axis.set_xticks(THRESHOLDS)
            axis.grid(alpha=0.25)
        for axis in axes[-1]:
            axis.set_xlabel('Evaluation threshold (DN)')
        figure.savefig(source / 'threshold-sensitivity.png', dpi=150)


if __name__ == '__main__':
    main()
