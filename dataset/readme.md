# GRU Training Dataset

This folder contains the datasets used to train and evaluate
the GRU-based ball trajectory prediction model.

## Datasets

- `dataset`: Original dataset collected using random seed 42.
- `dataset_extra`: Additional dataset collected using random
  seed 43 to increase training data diversity.

## Data Collection

- Randomized straight and curved shots were generated using
  the autonomous shooter node in Gazebo.
- Ball trajectories were recorded using the RGB-D camera.
- Ground-truth goal-crossing coordinates were obtained from
  Gazebo with goalkeeper collisions disabled.

## Model Training

- The first 5 or 7 consecutive ball position observations
  were used as model inputs.
- Ground-truth goal-crossing coordinates (y, z) were used
  as training labels.
- The datasets were combined to investigate the effect of
  training dataset size and observation sequence length
  on GRU prediction accuracy.