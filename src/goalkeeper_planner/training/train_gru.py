import json
import copy

from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

from torch.utils.data import TensorDataset, DataLoader
from goalkeeper_planner.model import TrajectoryGRU


SEED = 123
NUM_FRAMES = 7
BATCH_SIZE = 16
LEARNING_RATE = 0.001
NUM_EPOCHS = 300
PATIENCE = 40

DATASET_DIR = (Path.home() / 'mie1075_ws' / 'dataset')

DATASET_PATH = DATASET_DIR / 'dataset.jsonl'

EXTRA_DATASET_PATH = (DATASET_DIR / 'dataset_extra.jsonl')

SPLIT_PATH = DATASET_DIR / 'split.json'

MODEL_PATH = (Path(__file__).resolve().parents[1] / 'models' / f'gru_300shots_{NUM_FRAMES}frames.pt')

def load_dataset():

    X = []
    Y = []
    shot_ids = []

    with open(DATASET_PATH, 'r') as file:

        for line in file:

            record = json.loads(line)

            trajectory = np.array(record['trajectory'], dtype=np.float32)

            if len(trajectory) < NUM_FRAMES:
                continue

            X.append(trajectory[:NUM_FRAMES, 1:])

            Y.append(record['goal_position'])

            shot_ids.append(record['shot_id'])

    X = np.array(X, dtype=np.float32)
    Y = np.array(Y, dtype=np.float32)

    return X, Y, shot_ids

def split_dataset(X, Y, shot_ids):

    rng = np.random.default_rng(SEED)

    indices = rng.permutation(len(X))

    train_idx = indices[:100]
    val_idx = indices[100:130]
    test_idx = indices[130:]

    # Preserve shot IDs for future PPO evaluation
    split_info = {
        'collection_seed': 42,
        'split_seed': SEED,
        'train_ids': [shot_ids[i] for i in train_idx],
        'validation_ids': [shot_ids[i] for i in val_idx],
        'test_ids': [shot_ids[i] for i in test_idx]
    }

    split_path = DATASET_PATH.parent / 'split.json'

    with open(split_path, 'w') as file:
        json.dump(split_info, file, indent=4)

    return (
        X[train_idx], Y[train_idx],
        X[val_idx], Y[val_idx],
        X[test_idx], Y[test_idx]
    )

def load_records(path):
    with open(path, 'r') as file:
        return [json.loads(line) for line in file if line.strip()]

def make_arrays(records):

    X = []
    Y = []
    frame_counts = []

    for record in records:

        trajectory = np.array(record['trajectory'], dtype=np.float32)

        if len(trajectory) < NUM_FRAMES:
            continue

        X.append(trajectory[:NUM_FRAMES, 1:])
        Y.append(record['goal_position'])
        frame_counts.append(len(trajectory))

    if not X:
        raise ValueError('No eligible samples')

    return (
        np.array(X, dtype=np.float32),
        np.array(Y, dtype=np.float32),
        np.array(frame_counts)
    )

def load_splits():

    # Load original and additional datasets
    original_records = load_records(DATASET_PATH)
    extra_records = load_records(EXTRA_DATASET_PATH)

    # Load the original split
    with open(SPLIT_PATH, 'r') as file:
        split = json.load(file)

    # Build a dictionary using original shot IDs
    original = {
        record['shot_id']: record
        for record in original_records
    }

    if len(original) != len(original_records):
        raise ValueError('Duplicate original shot IDs')

    # Original training set
    train_records = [
        original[i] for i in split['train_ids']
    ]

    # Add 200 new training shots
    if len(extra_records) < 200:
        raise ValueError('Need 200 additional shots')

    train_records += extra_records[:200]

    # Preserve validation and test sets
    val_records = [
        original[i] for i in split['validation_ids']
    ]

    test_records = [
        original[i] for i in split['test_ids']
    ]

    # Convert records into arrays
    X_train, Y_train, _ = make_arrays(train_records)
    X_val, Y_val, val_lengths = make_arrays(val_records)
    X_test, Y_test, _ = make_arrays(test_records)

    print(f'Input frames: {NUM_FRAMES}')

    print(
        f'Training samples: '
        f'{len(X_train)}/{len(train_records)}'
    )

    print(
        f'Validation samples: '
        f'{len(X_val)}/{len(val_records)}'
    )

    print(
        f'Test samples: '
        f'{len(X_test)}/{len(test_records)}'
    )

    return (
        X_train, Y_train,
        X_val, Y_val,
        X_test, Y_test,
        val_lengths
    )

def train(model, train_loader, X_val, Y_val):

    criterion = nn.MSELoss()

    optimizer = torch.optim.Adam(
        model.parameters(),
        lr=LEARNING_RATE
    )

    best_val_loss = float('inf')
    best_state = None
    epochs_without_improvement = 0

    for epoch in range(NUM_EPOCHS):

        model.train()

        total_loss = 0.0

        for inputs, labels in train_loader:

            optimizer.zero_grad()

            predictions = model(inputs)

            loss = criterion(predictions, labels)

            loss.backward()

            optimizer.step()

            total_loss += loss.item() * inputs.size(0)

        train_loss = (
            total_loss / len(train_loader.dataset)
        )

        # Validation
        model.eval()

        with torch.no_grad():

            predictions = model(X_val)

            val_loss = criterion(
                predictions, Y_val
            ).item()

        if val_loss < best_val_loss:

            best_val_loss = val_loss

            best_state = copy.deepcopy(
                model.state_dict()
            )

            epochs_without_improvement = 0

        else:

            epochs_without_improvement += 1

        if (epoch + 1) % 10 == 0:

            print(
                f'Epoch {epoch + 1:3d} | '
                f'Train: {train_loss:.6f} | '
                f'Val: {val_loss:.6f}'
            )

        if epochs_without_improvement >= PATIENCE:

            print(f'Early stopping at epoch {epoch + 1}')

            break

    model.load_state_dict(best_state)

    return model

def evaluate(model, X, Y):

    model.eval()

    with torch.no_grad():

        predictions = model(X)

    errors = predictions - Y

    mae = errors.abs().mean(dim=0)

    rmse = torch.sqrt(
        (errors ** 2).mean(dim=0)
    )

    distance_errors = torch.linalg.vector_norm(
        errors, dim=1
    )

    print('\nEvaluation results:')

    print(f'Y MAE:  {mae[0]:.4f} m')
    print(f'Z MAE:  {mae[1]:.4f} m')

    print(f'Y RMSE: {rmse[0]:.4f} m')
    print(f'Z RMSE: {rmse[1]:.4f} m')

    print(
        f'Mean interception error: '
        f'{distance_errors.mean():.4f} m'
    )

    print(
        f'Max interception error: '
        f'{distance_errors.max():.4f} m'
    )


def main():

    torch.manual_seed(SEED)

    # Load data
    X, Y, shot_ids = load_dataset()

    print(f'Input shape: {X.shape}')
    print(f'Label shape: {Y.shape}')

    # Split data
    (X_train, Y_train, X_val, Y_val, X_test, Y_test, val_lengths) = load_splits()
    print(f'Training input shape: {X_train.shape}')
    print(f'Training label shape: {Y_train.shape}')

    # Normalize inputs
    mean = X_train.mean(axis=(0, 1))
    std = X_train.std(axis=(0, 1)) + 1e-8

    X_train = (X_train - mean) / std
    X_val = (X_val - mean) / std
    X_test = (X_test - mean) / std

    # Convert to PyTorch tensors
    X_train = torch.tensor(X_train, dtype=torch.float32)
    Y_train = torch.tensor(Y_train, dtype=torch.float32)

    X_val = torch.tensor(X_val, dtype=torch.float32)
    Y_val = torch.tensor(Y_val, dtype=torch.float32)

    X_test = torch.tensor(X_test, dtype=torch.float32)
    Y_test = torch.tensor(Y_test, dtype=torch.float32)

    # Create batches
    train_dataset = TensorDataset(X_train, Y_train)

    train_loader = DataLoader(train_dataset, batch_size=BATCH_SIZE, shuffle=True)

    # Initialize model
    model = TrajectoryGRU(input_size=3, hidden_size=32)

    print(model)

    print(
        'Trainable parameters:',
        sum(p.numel() for p in model.parameters()
            if p.requires_grad)
    )

    # Train
    model = train(model, train_loader, X_val, Y_val)

    # Evaluate on validation data
    print('\nValidation dataset:')
    evaluate(model, X_val, Y_val)

    if NUM_FRAMES == 5:

        mask = torch.from_numpy(val_lengths >= 7)
        if mask.any():

            print('\nValidation subset with at least 7 frames:')
            print(f'Samples: {mask.sum().item()}')
            evaluate(model, X_val[mask], Y_val[mask])

    # Save model and normalization parameters
    MODEL_PATH.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    torch.save({
        'model_state_dict': model.state_dict(),
        'input_mean': torch.tensor(mean),
        'input_std': torch.tensor(std),
        'input_size': 3,
        'hidden_size': 32,
        'num_frames': NUM_FRAMES
    }, MODEL_PATH)

    print(f'\nModel saved to: {MODEL_PATH}')


if __name__ == '__main__':
    main()