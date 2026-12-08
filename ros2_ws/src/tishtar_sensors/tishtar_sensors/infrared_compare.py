# Copyright 2026 TISHTAR contributors
# SPDX-License-Identifier: Apache-2.0

"""Re-score and compare a captured Phase 3 dataset without using hardware."""

import argparse
from collections import defaultdict
import json
from math import ceil
from pathlib import Path
from statistics import median

import numpy as np
from PIL import Image, ImageDraw, ImageOps


def read_rgb(dataset: Path, filename: str) -> np.ndarray:
    """Load an image named in the frame metadata as RGB."""
    if Path(filename).name != filename:
        raise ValueError(f'Expected an image basename, got {filename!r}')
    with Image.open(dataset / filename) as image:
        return np.array(image.convert('RGB'))


def group_name(row: dict) -> str:
    """Resolve capture condition and requested guard from frame metadata."""
    condition = row['condition']
    if condition != 'triggered':
        return condition
    guard = row.get('guard_ms')
    if not isinstance(guard, (int, float)) or not np.isfinite(guard) or guard < 0:
        raise ValueError(f'Triggered frame {row["index"]} lacks a valid guard_ms')
    return f'triggered_{guard:g}_ms'


def artifact_scores(rgb: np.ndarray, baseline: np.ndarray, threshold: int) -> dict[str, int]:
    """Measure localized positive and chromatic residuals against the 0 Hz reference."""
    delta = rgb.astype(np.int16) - baseline
    positive = delta.max(axis=2)
    chroma = positive - delta.min(axis=2)
    return {
        'brightened_pixels': int(np.count_nonzero(positive >= threshold)),
        'peak_increase_dn': max(0, int(positive.max())),
        'colour_shifted_pixels': int(np.count_nonzero(chroma >= threshold)),
        'peak_colour_shift_dn': int(chroma.max()),
    }


def compare(
    dataset: Path, rows: list[dict], threshold: int, output: Path | None = None,
) -> dict:
    """Compare saved images to the initial 0 Hz median and summarize by condition."""
    references = [
        row for row in rows
        if row['condition'] == 'zero_before' and row.get('image') and 'error' not in row
    ]
    if not references:
        raise ValueError('Dataset has no successful zero_before reference frames')
    baseline = np.median(
        [read_rgb(dataset, row['image']) for row in references], axis=0,
    ).astype(np.int16)
    output = dataset if output is None else output
    groups = defaultdict(list)
    with (output / 'artifact_metrics.jsonl').open('w') as metrics:
        for row in rows:
            key = group_name(row)
            entry = {
                'index': row['index'], 'image': row.get('image'),
                'response_to_exposure_start_ms': row.get('response_to_exposure_start_ms'),
            }
            if 'error' not in row:
                entry.update(artifact_scores(read_rgb(dataset, row['image']), baseline, threshold))
            else:
                entry['error'] = row['error']
            groups[key].append(entry)
            metrics.write(json.dumps({'group': key, **entry}) + '\n')

    summary = {}
    for key, group in groups.items():
        counts = [entry['brightened_pixels'] for entry in group if 'brightened_pixels' in entry]
        colour_counts = [
            entry['colour_shifted_pixels'] for entry in group if 'colour_shifted_pixels' in entry
        ]
        gaps = [
            entry['response_to_exposure_start_ms'] for entry in group
            if entry['response_to_exposure_start_ms'] is not None
        ]
        summary[key] = {
            'attempts': len(group), 'images': len(counts),
            'median_brightened_pixels': median(counts) if counts else None,
            'maximum_brightened_pixels': max(counts) if counts else None,
            'median_colour_shifted_pixels': median(colour_counts) if colour_counts else None,
            'maximum_colour_shifted_pixels': max(colour_counts) if colour_counts else None,
            'min_response_to_exposure_ms': min(gaps) if gaps else None,
            'max_response_to_exposure_ms': max(gaps) if gaps else None,
        }
    return summary


def write_contact_sheet(dataset: Path, output: Path) -> None:
    """Show the highest scored frame per group with its measured timing gap."""
    selected = {}
    with (output / 'artifact_metrics.jsonl').open() as metrics:
        for line in metrics:
            entry = json.loads(line)
            if 'error' in entry:
                continue
            group = entry['group']
            score = entry['brightened_pixels'] + entry['colour_shifted_pixels']
            if group not in selected or score > selected[group][0]:
                selected[group] = (score, entry)

    width, height = 340, 310
    columns = min(3, len(selected))
    rows = ceil(len(selected) / columns)
    image = Image.new('RGB', (columns * width, rows * height), '#171717')
    draw = ImageDraw.Draw(image)
    for index, (group, (_, entry)) in enumerate(selected.items()):
        x, y = (index % columns) * width, (index // columns) * height
        thumbnail = Image.fromarray(read_rgb(dataset, entry['image']))
        image.paste(ImageOps.contain(thumbnail, (320, 240)), (x + 10, y + 10))
        draw.text((x + 10, y + 254), f'{group} | frame {entry["index"]}', fill='white')
        draw.text(
            (x + 10, y + 270),
            f'bright +{entry["brightened_pixels"]}, colour {entry["colour_shifted_pixels"]}',
            fill='white',
        )
        gap = entry['response_to_exposure_start_ms']
        if gap is not None:
            draw.text((x + 10, y + 286), f'Actual gap {gap:.3f} ms', fill='white')
    image.save(output / 'contact_sheet.png')


def main(argv: list[str] | None = None) -> int:
    """Compare one saved dataset and write analysis to a separate directory."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset', type=Path)
    parser.add_argument('--output', type=Path, required=True, help='New analysis directory')
    parser.add_argument('--threshold', type=int, help='Override the capture threshold')
    args = parser.parse_args(argv)
    try:
        config = json.loads((args.dataset / 'config.json').read_text())
        threshold = config['threshold'] if args.threshold is None else args.threshold
        if not isinstance(threshold, int) or not 1 <= threshold <= 255:
            raise ValueError('Threshold must be an integer between 1 and 255')
        with (args.dataset / 'frames.jsonl').open() as records:
            rows = [json.loads(line) for line in records if line.strip()]
        args.output.mkdir(parents=True, exist_ok=False)
        summary = compare(args.dataset, rows, threshold, args.output)
        write_contact_sheet(args.dataset, args.output)
        (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        (args.output / 'config.json').write_text(json.dumps({
            'source_dataset': str(args.dataset.resolve()), 'threshold': threshold,
        }, indent=2) + '\n')
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.exit(1, f'Offline comparison failed: {exc}\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
