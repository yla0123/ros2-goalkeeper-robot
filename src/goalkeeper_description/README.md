# Goalkeeper Specifications

## Mechanical Design

| Component | Specification |
|---|---|
| Goal opening (W × H) | 7.32 × 2.44 m |
| Goalkeeper height (upright) | 2.15 m |
| Sliding base (W × D × H) | 0.85 × 0.75 × 0.22 m |
| Upper diamond panel (diagonals) | 1.45 × 0.90 m |
| Lower rectangular panel (W × H) | 0.50 × 1.13 m |
| Panel thickness | 40 mm |
| Rotational joint height | 0.22 m |
| Chassis mass | 18.0 kg |
| Blocking panel mass | 12.0 kg |
| Degrees of freedom | 2 (lateral sliding and panel tilting) |

## Joint and Motion Constraints

| Parameter | Specification |
|---|---|
| Sliding joint type | Prismatic (`slide_joint`) |
| Tilting joint type | Revolute (`tilt_joint`) |
| Sliding joint range | ±3.55 m |
| Total lateral travel | 7.10 m |
| Rotational joint range | ±1.0 rad |
| Maximum lateral velocity | 4.0 m/s |
| Maximum angular velocity | 6.5 rad/s |
| Sliding joint effort limit (URDF) | 1000 N |
| Rotational joint effort limit (URDF) | 1000 N·m |
| Initial lateral position | 0 m |
| Initial tilt angle | 0 rad |

## Camera Specifications

| Parameter | Specification |
|---|---|
| Camera type | RGB-D |
| Image resolution | 320 × 240 pixels |
| Frame rate | 20 Hz |
| Horizontal field of view | 60° (1.047 rad) |
| Near clipping distance | 0.1 m |
| Far clipping distance | 30.0 m |
| Camera mounting height | 1.20 m |
| Forward mounting offset | 0.40 m |
| Depth segmentation threshold | 0.10 m |
| Depth estimation window | 3 × 3 pixels (median) |

## GRU and Motion Controller

The GRU predicts where the ball crosses the goal plane. The motion controller uses that prediction to choose the slide and tilt targets.

| Parameter | Specification |
|---|---|
| Motion planning method | Geometry-based search |
| Tilt angle search resolution | 0.01 rad |
| Number of candidate tilt angles | 201 |
| Nominal blocking margin | 0.10 m |
| Optimization objective | Minimum estimated movement time |
| Joint trajectory command duration | 0.25 s |
| Return-to-neutral timer | 1.5 s |

## Model Files

- Robot model with links, joints, and Gazebo camera settings ([goalkeeper.urdf](urdf/goalkeeper.urdf)).
- Upper diamond panel mesh used for rendering and collision geometry ([diamond_panel.stl](meshes/diamond_panel.stl)).
- Front decal mesh, material, and texture ([OBJ](meshes/keeper-front-decal.obj), [MTL](meshes/keeper-front-decal.mtl), [PNG](meshes/keeper-front-print.png)).
