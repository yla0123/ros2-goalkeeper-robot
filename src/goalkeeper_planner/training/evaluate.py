import json
from pathlib import Path

import numpy as np
import torch

from goalkeeper_planner.model import TrajectoryGRU


DATASET_DIR = Path.home() / 'mie1075_ws' / 'dataset'

MODEL_DIR = (Path(__file__).resolve().parents[1] / 'models')

MODEL_NAMES = [
    'gru_100shots_5frames.pt',
    'gru_300shots_5frames.pt',
    'gru_300shots_7frames.pt'
]


def load_test_records():

    with open(DATASET_DIR / 'split.json', 'r') as file:
        split = json.load(file)

    test_ids = set(split['test_ids'])

    with open(DATASET_DIR / 'dataset.jsonl', 'r') as file:
        records = [json.loads(line) for line in file]

    return [record for record in records if record['shot_id'] in test_ids]


def evaluate_model(model_name, records):

    checkpoint = torch.load(
        MODEL_DIR / model_name,
        map_location='cpu',
        weights_only=True
    )

    num_frames = checkpoint['num_frames']

    model = TrajectoryGRU(
        input_size=checkpoint['input_size'],
        hidden_size=checkpoint['hidden_size']
    )

    model.load_state_dict(checkpoint['model_state_dict'])

    model.eval()

    X = []
    Y = []

    for record in records:

        trajectory = np.array(
            record['trajectory'],
            dtype=np.float32
        )

        if len(trajectory) < num_frames:
            continue

        X.append(trajectory[:num_frames, 1:])
        Y.append(record['goal_position'])

    X = torch.tensor(np.array(X), dtype=torch.float32)
    Y = torch.tensor(np.array(Y), dtype=torch.float32)

    # Use the normalization parameters from training
    mean = checkpoint['input_mean']
    std = checkpoint['input_std']

    X = (X - mean) / std

    # Inference
    with torch.inference_mode():
        predictions = model(X)

    # Calculate errors
    errors = predictions - Y

    mae = errors.abs().mean(dim=0)

    rmse = torch.sqrt(
        (errors**2).mean(dim=0)
    )

    distances = torch.linalg.vector_norm(
        errors, dim=1
    )

    print(f'\nModel: {model_name}')
    print(f'Samples: {len(X)}/{len(records)}')
    print(f'Y MAE:  {mae[0]:.4f} m')
    print(f'Z MAE:  {mae[1]:.4f} m')
    print(f'Y RMSE: {rmse[0]:.4f} m')
    print(f'Z RMSE: {rmse[1]:.4f} m')
    print(f'Mean error: {distances.mean():.4f} m')
    print(f'Max error:  {distances.max():.4f} m')


def main():

    test_records = load_test_records()

    print(f'Total test shots: {len(test_records)}')

    for model_name in MODEL_NAMES:
        evaluate_model(model_name, test_records)

    # Compare all models on exactly the same shots
    common_records = [
        record for record in test_records
        if len(record['trajectory']) >= 7
    ]

    print('\n--- Common test subset ---')
    print(f'Samples: {len(common_records)}')

    for model_name in MODEL_NAMES:
        evaluate_model(model_name, common_records)


if __name__ == '__main__':
    main()