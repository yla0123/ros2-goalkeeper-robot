import numpy as np
import json
from pathlib import Path


def predict_physics(trajectory, goal_x=10.0, g=9.81):

    t, x, y, z = trajectory.T

    # Make time relative to the first observation
    t = t - t[0]

    # X direction: constant velocity
    vx, x0 = np.polyfit(t, x, 1)

    # Calculate goal crossing time
    goal_t = (goal_x - x0) / vx

    # Y direction: unknown constant acceleration
    ay_half, vy, y0 = np.polyfit(t, y, 2)

    # Z direction: known gravitational acceleration
    vz, z0 = np.polyfit(t, z + 0.5 * g * t**2, 1)

    # Predict goal crossing position
    goal_y = y0 + vy * goal_t + ay_half * goal_t**2

    goal_z = z0 + vz * goal_t - 0.5 * g * goal_t**2

    return np.array([goal_y, goal_z])

def main():

    dataset_dir = Path.home() / 'mie1075_ws' / 'dataset'

    with open(dataset_dir / 'split.json', 'r') as file:
        split = json.load(file)

    validation_ids = set(split['validation_ids'])

    predictions = []
    labels = []

    with open(dataset_dir / 'dataset.jsonl', 'r') as file:

        for line in file:

            record = json.loads(line)

            if record['shot_id'] not in validation_ids:
                continue

            trajectory = np.array(record['trajectory'][:5])

            prediction = predict_physics(trajectory)

            predictions.append(prediction)
            labels.append(record['goal_position'])

    predictions = np.array(predictions)
    labels = np.array(labels)

    errors = predictions - labels

    mae = np.mean(np.abs(errors), axis=0)
    rmse = np.sqrt(np.mean(errors**2, axis=0))

    distance_errors = np.linalg.norm(errors, axis=1)

    print(f'Validation samples: {len(labels)}')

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


if __name__ == '__main__':
    main()